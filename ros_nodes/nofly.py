#!/usr/bin/env python3
import sys
import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node

class Fly(Node):
    def __init__(self):
        super().__init__('fly')
        self.fake = '--fake-pose' in sys.argv
        self.cmd = self.create_publisher(Twist, 'uav/cmd_vel', 10)
        self.pose = self.create_publisher(PoseWithCovarianceStamped, 'pose', 10)
        self.create_subscription(Odometry, 'ground_truth', self.cb, 10)
        self.t0, self.n, self.vx, self.stage, self.hold = None, 0, 0.0, 'wait', 0.0

    def cb(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec*1e-9
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = np.arctan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y**2 + q.z**2))
        self.t0 = t if self.t0 is None else self.t0
        self.n += 1
        if self.fake and self.n % 10 == 0:
            o = PoseWithCovarianceStamped()
            o.header.stamp, o.header.frame_id = m.header.stamp, 'map'
            o.pose.pose.position.x = p.x + np.random.normal(0, .01)
            o.pose.pose.position.y = p.y + np.random.normal(0, .01)
            y = yaw + np.random.normal(0, .005)
            o.pose.pose.orientation.z = float(np.sin(y/2))
            o.pose.pose.orientation.w = float(np.cos(y/2))
            c = np.zeros(36); c[0] = c[7] = 1e-4; c[35] = 3e-5
            o.pose.covariance = c.tolist()
            self.pose.publish(o)
        if self.stage == 'wait':             # EKF initialises while the UAV is still
            if t - self.t0 > 4:
                self.stage = 'climb'
            return
        if self.stage == 'climb' and p.z > .95:
            self.stage = 'go'
        if self.stage == 'go' and p.x > 8.3:
            self.stage, self.hold = 'hover', t
        if self.stage == 'hover' and t - self.hold > 4:
            self.stage = 'land'
        want = .7 if self.stage == 'go' else 0.0
        self.vx += float(np.clip(want - self.vx, -.005, .005))
        u = Twist()
        u.linear.x = self.vx
        u.linear.y = float(np.clip(-1.0*p.y, -.3, .3))
        u.linear.z = -.2 if self.stage == 'land' else float(np.clip(1.0 - p.z, -.3, .3))
        u.angular.z = float(np.clip(-yaw, -.5, .5))
        self.cmd.publish(u)
        if self.stage == 'land' and p.z < .23:
            self.get_logger().info('Landed: stop the bag recording')
            raise SystemExit

if __name__ == '__main__':
    rclpy.init()
    try:
        rclpy.spin(Fly())
    except (KeyboardInterrupt, SystemExit):
        pass
