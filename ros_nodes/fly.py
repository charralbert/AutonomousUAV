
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
        self.pose = self.create_publisher(
            PoseWithCovarianceStamped, 'pose', 10
        )

        self.create_subscription(
            Odometry, 'ground_truth', self.cb, 10
        )

        # Tunnel world coordinates
        self.tunnel_start_x = 1.25
        self.tunnel_end_x = 7.25
        self.target_x = 8.25
        self.target_z = 1.0

        # Flight settings
        self.forward_speed = 0.35
        self.stage = 'stabilize'

        self.t0 = None
        self.stage_t0 = None
        self.last_t = None
        self.n = 0
        self.vx = 0.0

        self.get_logger().info(
            f'Flight controller ready. '
            f'Tunnel: {self.tunnel_start_x:.2f} to '
            f'{self.tunnel_end_x:.2f} m. '
            f'Target: {self.target_x:.2f} m.'
        )

    def cb(self, m):

        t = (
            m.header.stamp.sec
            + m.header.stamp.nanosec * 1e-9
        )

        p = m.pose.pose.position
        q = m.pose.pose.orientation

        yaw = np.arctan2(
            2 * (q.w*q.z + q.x*q.y),
            1 - 2 * (q.y**2 + q.z**2)
        )

        if self.t0 is None:
            self.t0 = t
            self.stage_t0 = t
            self.last_t = t

        dt = max(0.001, min(t - self.last_t, 0.05))
        self.last_t = t

        self.n += 1

        # Publish fake pose measurements for EKF testing
        if self.fake and self.n % 10 == 0:

            o = PoseWithCovarianceStamped()
            o.header.stamp = m.header.stamp
            o.header.frame_id = 'map'

            o.pose.pose.position.x = (
                p.x + np.random.normal(0, 0.01)
            )
            o.pose.pose.position.y = (
                p.y + np.random.normal(0, 0.01)
            )

            y = yaw + np.random.normal(0, 0.005)

            o.pose.pose.orientation.z = float(np.sin(y / 2))
            o.pose.pose.orientation.w = float(np.cos(y / 2))

            c = np.zeros(36)
            c[0] = 1e-4
            c[7] = 1e-4
            c[35] = 3e-5

            o.pose.covariance = c.tolist()
            self.pose.publish(o)

        # Flight state machine
        if self.stage == 'stabilize':

            if t - self.stage_t0 >= 2.0:
                self.stage = 'climb'
                self.stage_t0 = t
                self.get_logger().info('Starting climb')

        elif self.stage == 'climb':

            if p.z >= self.target_z:
                self.stage = 'go'
                self.stage_t0 = t
                self.get_logger().info(
                    f'Climb complete at z={p.z:.2f}. '
                    f'Flying toward x={self.target_x:.2f}'
                )

        elif self.stage == 'go':

            if p.x >= self.target_x:
                self.stage = 'hover'
                self.stage_t0 = t
                self.get_logger().info(
                    f'Tunnel cleared. Reached x={p.x:.2f}'
                )

            elif t - self.stage_t0 > 35.0:
                self.stage = 'land'
                self.stage_t0 = t
                self.get_logger().warning(
                    f'Target not reached. Current x={p.x:.2f}. '
                    'Landing due to timeout.'
                )

        elif self.stage == 'hover':

            if t - self.stage_t0 >= 3.0:
                self.stage = 'land'
                self.stage_t0 = t
                self.get_logger().info('Starting landing')

        elif self.stage == 'land':

            if p.z < 0.23:
                self.get_logger().info('Landed successfully')
                raise SystemExit

        # Desired world-frame velocity
        world_vx = 0.0
        world_vy = 0.0

        if self.stage == 'go':
            world_vx = self.forward_speed

            # Correct lateral drift toward tunnel centre
            world_vy = float(
                np.clip(-0.5 * p.y, -0.15, 0.15)
            )

        # Convert world velocity to body-frame velocity
        body_vx = (
            np.cos(yaw) * world_vx
            + np.sin(yaw) * world_vy
        )

        body_vy = (
            -np.sin(yaw) * world_vx
            + np.cos(yaw) * world_vy
        )

        # Smooth acceleration
        max_change = 0.3 * dt

        self.vx += float(
            np.clip(body_vx - self.vx, -max_change, max_change)
        )

        # Build velocity command
        u = Twist()

        u.linear.x = self.vx
        u.linear.y = body_vy

        if self.stage == 'climb':
            u.linear.z = 0.25

        elif self.stage == 'land':
            u.linear.x = 0.0
            u.linear.y = 0.0
            u.linear.z = -0.2
            self.vx = 0.0

        else:
            u.linear.z = float(
                np.clip(1.0 - p.z, -0.15, 0.15)
            )

        u.angular.z = float(
            np.clip(-0.8 * yaw, -0.4, 0.4)
        )

        self.cmd.publish(u)

        # Position diagnostic once per second
        if self.n % 100 == 0:
            self.get_logger().info(
                f'Stage={self.stage} | '
                f'x={p.x:.2f} | y={p.y:.2f} | z={p.z:.2f} | '
                f'target={self.target_x:.2f}'
            )


def main():

    rclpy.init()
    node = Fly()

    try:
        rclpy.spin(node)

    except (KeyboardInterrupt, SystemExit):
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
