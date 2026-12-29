#!/usr/bin/env python3
from bisect import bisect_right
from collections import namedtuple
import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, LaserScan
from tf2_ros import TransformBroadcaster

G = 9.80665
ACC_N, GYR_N, BA_W, BG_W = 6e-3, 4e-4, 1e-3, 5e-5  # noise densities: tune to your IMU
MAX_AGE = 0.2           # s, PER-04
SONAR_BELOW = 0.06      # m, ultrasonic mounted this far below the body origin
CHI2 = {1: 10.83, 3: 40.0}                        # 99.9 % gates
P_, V_, TH, BA, BG = (slice(i, i + 3) for i in range(0, 15, 3))
S = namedtuple('S', 't p v R ba bg P am wm')

def skew(a):
    return np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0.0]])

def so3_exp(w):
    th, K = np.linalg.norm(w), skew(w)
    if th < 1e-8:
        return np.eye(3) + K
    return np.eye(3) + np.sin(th)/th*K + (1-np.cos(th))/th**2 * K @ K

def rot_rp(r, p):
    cr, sr, cp, sp = np.cos(r), np.sin(r), np.cos(p), np.sin(p)
    return np.array([[cp, sp*sr, sp*cr], [0, cr, -sr], [-sp, cp*sr, cp*cr]])

def rpy(R):
    return (np.arctan2(R[2, 1], R[2, 2]), np.arcsin(np.clip(-R[2, 0], -1, 1)),
            np.arctan2(R[1, 0], R[0, 0]))

def quat(R):            # x, y, z, w
    K = np.array([
        [R[0, 0]-R[1, 1]-R[2, 2], 0, 0, 0],
        [R[0, 1]+R[1, 0], R[1, 1]-R[0, 0]-R[2, 2], 0, 0],
        [R[0, 2]+R[2, 0], R[1, 2]+R[2, 1], R[2, 2]-R[0, 0]-R[1, 1], 0],
        [R[2, 1]-R[1, 2], R[0, 2]-R[2, 0], R[1, 0]-R[0, 1], np.trace(R)]])
    q = np.linalg.eigh(K)[1][:, -1]
    return q if q[3] >= 0 else -q

class ESKF:
    def __init__(self, t, acc, gyr, z):
        a, w = np.mean(acc, 0), np.mean(gyr, 0)
        R = rot_rp(np.arctan2(a[1], a[2]), np.arctan2(-a[0], np.hypot(a[1], a[2])))
        sd = np.r_[.01, .01, .03, [.01]*3, .012, .012, .005, [.08]*3, [.002]*3]
        self.x = S(t, np.array([0, 0, z]), np.zeros(3), R, np.zeros(3), w,
                   np.diag(sd**2), a, w)
        self.ev, self.ts, self.snap = [None], [t], [self.x]
        self.last_reject_reason = None

    
    def insert(self, t, kind, data):
        """Insert a measurement and replay subsequent events."""

        # Reject measurements older than the retained history
        if t < self.ts[0]:
            self.last_reject_reason = 'stale'
            return False

        # Find where the measurement belongs chronologically
        i = bisect_right(self.ts, t)

        self.ev.insert(i, (kind, data))
        self.ts.insert(i, t)

        # IMPORTANT: restore the state immediately BEFORE this measurement.
        # Do not start from self.snap[-1] (the latest state).
        s = self.snap[i - 1]

        # Discard snapshots after this point; they must be recalculated.
        del self.snap[i:]

        accepted = True

        # Replay the inserted measurement and all subsequent events
        for k in range(i, len(self.ev)):
            s, ok = self.apply(s, self.ts[k], *self.ev[k])
            self.snap.append(s)

            if k == i:
                accepted = ok

        self.x = s

        # Retain enough history for delayed measurements
        n = bisect_right(self.ts, self.ts[-1] - MAX_AGE) - 1

        if n > 0:
            del self.ev[:n]
            del self.ts[:n]
            del self.snap[:n]

        self.last_reject_reason = None if accepted else 'outlier'

        return accepted


    def apply(self, s, t, kind, d):
        if kind == 'imu':
            s = self.predict(s, t, (s.am + d[0])/2, (s.wm + d[1])/2)
            return s._replace(am=d[0], wm=d[1]), True
        s = self.predict(s, t, s.am, s.wm)
        if kind == 'z':
            H = np.zeros((1, 15)); H[0, 2] = 1
            return self.update(s, np.array([d[0] - s.p[2]]), H, np.array([[d[1]]]))
        ro, pi, ya = rpy(s.R)
        H = np.zeros((3, 15)); H[0, 0] = H[1, 1] = 1
        H[2, 7], H[2, 8] = np.sin(ro)/np.cos(pi), np.cos(ro)/np.cos(pi)
        dy = (d[0][2] - ya + np.pi) % (2*np.pi) - np.pi
        r = np.array([d[0][0] - s.p[0], d[0][1] - s.p[1], dy])
        return self.update(s, r, H, d[1])

    def predict(self, s, t, am, wm):
        dt = t - s.t
        if dt <= 0:
            return s
        a, w = am - s.ba, wm - s.bg
        dR = so3_exp(w*dt)
        acc = s.R @ so3_exp(w*dt/2) @ a - np.array([0, 0, G])
        F = np.eye(15)
        F[P_, V_] = np.eye(3)*dt
        F[V_, TH], F[V_, BA] = -s.R @ skew(a)*dt, -s.R*dt
        F[P_, TH], F[P_, BA] = F[V_, TH]*dt/2, F[V_, BA]*dt/2
        F[TH, TH], F[TH, BG] = dR.T, -np.eye(3)*dt
        q = np.repeat([ACC_N**2*dt**3/3, ACC_N**2*dt, GYR_N**2*dt,
                       BA_W**2*dt, BG_W**2*dt], 3)
        return s._replace(t=t, p=s.p + s.v*dt + acc*dt*dt/2, v=s.v + acc*dt,
                          R=s.R @ dR, P=F @ s.P @ F.T + np.diag(q))

    def update(self, s, r, H, Rm):
        C = H @ s.P @ H.T + Rm
        if r @ np.linalg.solve(C, r) > CHI2[len(r)]:
            return s, False
        K = np.linalg.solve(C, H @ s.P).T
        d, A = K @ r, np.eye(15) - K @ H
        P = A @ s.P @ A.T + K @ Rm @ K.T
        U, _, Vt = np.linalg.svd(s.R @ so3_exp(d[TH]))
        return s._replace(p=s.p+d[P_], v=s.v+d[V_], R=U @ Vt, ba=s.ba+d[BA],
                          bg=s.bg+d[BG], P=(P + P.T)/2), True

def sec(st):
    return st.sec + st.nanosec*1e-9

class EkfNode(Node):
    def __init__(self):
        super().__init__('ekf_node')
        qos = QoSProfile(depth=200, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Imu, 'imu', self.on_imu, qos)
        self.create_subscription(LaserScan, 'ultrasonic', self.on_range, qos)
        self.create_subscription(PoseWithCovarianceStamped, 'pose', self.on_pose, qos)
        self.pub = self.create_publisher(Odometry, 'ekf/odom', 10)
        self.tf = TransformBroadcaster(self)
        self.kf, self.buf, self.z0, self.next_pub = None, [], None, 0.0

    def on_imu(self, m):
        t, a, w = sec(m.header.stamp), m.linear_acceleration, m.angular_velocity
        a, w = np.array([a.x, a.y, a.z]), np.array([w.x, w.y, w.z])
        if self.kf is None:                  # hold still for the first second
            self.buf.append((t, a, w))
            if t - self.buf[0][0] >= 1.0 and self.z0 is not None:
                _, A, W = zip(*self.buf)
                self.kf = ESKF(t, A, W, self.z0)
                self.next_pub = t
                self.get_logger().info('EKF initialised')
            return
        self.kf.insert(t, 'imu', (a, w))
        if t >= self.next_pub - 1e-6:        # LOC-01: 50 Hz
            self.next_pub = max(self.next_pub + 0.02, t)
            self.publish(m.header.stamp)

    def on_range(self, m):
        r = np.array(m.ranges)
        r = r[np.isfinite(r)]
        if not len(r):
            return
        c = self.kf.x.R[2, 2] if self.kf else 1.0
        z = (float(np.median(r)) + SONAR_BELOW)*c
        if self.kf:
            self.kf.insert(sec(m.header.stamp), 'z', (z, 0.015**2))
        else:
            self.z0 = z

    def on_pose(self, m):
        if self.kf is None:
            return
        p, q, c = m.pose.pose.position, m.pose.pose.orientation, m.pose.covariance
        yaw = np.arctan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y**2 + q.z**2))
        cov = np.diag([max(c[0], 1e-4), max(c[7], 1e-4), max(c[35], 3e-5)])
        if not self.kf.insert(sec(m.header.stamp), 'pose', (np.array([p.x, p.y, yaw]), cov)):
            self.get_logger().info("outlier or stale")

    def publish(self, stamp):
        s = self.kf.x
        q, vb = quat(s.R), s.R.T @ s.v
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'odom', 'base_link'
        pp, oo, tw = o.pose.pose.position, o.pose.pose.orientation, o.twist.twist.linear
        pp.x, pp.y, pp.z = map(float, s.p)
        oo.x, oo.y, oo.z, oo.w = map(float, q)
        tw.x, tw.y, tw.z = map(float, vb)
        i = np.r_[0:3, 6:9]
        o.pose.covariance = [float(v) for v in s.P[np.ix_(i, i)].ravel()]
        self.pub.publish(o)
        t = TransformStamped()
        t.header, t.child_frame_id = o.header, 'base_link'
        tr = t.transform.translation
        tr.x, tr.y, tr.z = pp.x, pp.y, pp.z
        t.transform.rotation = oo
        self.tf.sendTransform(t)

if __name__ == '__main__':
    rclpy.init()
    try:
        rclpy.spin(EkfNode())
    except KeyboardInterrupt:
        pass
