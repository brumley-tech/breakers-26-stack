#!/usr/bin/env python3

import math
import sys
import termios
import tty
import select

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class VisualDrive(Node):

    def __init__(self):
        super().__init__('visual_drive')

        self.joint_pub = self.create_publisher(
            JointState,
            '/joint_states',
            10
        )

        self.tf_broadcaster = TransformBroadcaster(self)

        self.timer = self.create_timer(0.02, self.update)

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        self.wheel_angle = {
            'lf_wheel_spin': 0.0,
            'rf_wheel_spin': 0.0,
            'lr_wheel_spin': 0.0,
            'rr_wheel_spin': 0.0,
        }

        self.linear_speed = 0.0
        self.angular_speed = 0.0

        self.wheel_radius = 0.075
        self.track_width = 0.50

        self.old_settings = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())

        print()
        print("========================================")
        print(" RViz VISUAL ROBOT DRIVE")
        print("========================================")
        print(" W = forward")
        print(" S = reverse")
        print(" A = turn left")
        print(" D = turn right")
        print(" SPACE = stop")
        print(" Q = quit")
        print("========================================")
        print()

    def read_key(self):
        ready, _, _ = select.select([sys.stdin], [], [], 0)
        if ready:
            return sys.stdin.read(1)
        return None

    def update(self):

        key = self.read_key()

        if key == 'w':
            self.linear_speed = 0.30
            self.angular_speed = 0.0

        elif key == 's':
            self.linear_speed = -0.30
            self.angular_speed = 0.0

        elif key == 'a':
            self.linear_speed = 0.0
            self.angular_speed = 0.8

        elif key == 'd':
            self.linear_speed = 0.0
            self.angular_speed = -0.8

        elif key == ' ':
            self.linear_speed = 0.0
            self.angular_speed = 0.0

        elif key == 'q':
            self.restore_terminal()
            rclpy.shutdown()
            return

        dt = 0.02

        # Integrate robot pose.
        self.x += (
            self.linear_speed
            * math.cos(self.yaw)
            * dt
        )

        self.y += (
            self.linear_speed
            * math.sin(self.yaw)
            * dt
        )

        self.yaw += self.angular_speed * dt

        # Differential-style visual wheel speeds.
        left_speed = (
            self.linear_speed
            - self.angular_speed * self.track_width / 2.0
        )

        right_speed = (
            self.linear_speed
            + self.angular_speed * self.track_width / 2.0
        )

        left_omega = left_speed / self.wheel_radius
        right_omega = right_speed / self.wheel_radius

        for name in ('lf_wheel_spin', 'lr_wheel_spin'):
            self.wheel_angle[name] += left_omega * dt

        for name in ('rf_wheel_spin', 'rr_wheel_spin'):
            self.wheel_angle[name] += right_omega * dt

        # Publish wheel positions.
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()

        msg.name = [
            'lf_wheel_spin',
            'rf_wheel_spin',
            'lr_wheel_spin',
            'rr_wheel_spin',
        ]

        msg.position = [
            self.wheel_angle['lf_wheel_spin'],
            self.wheel_angle['rf_wheel_spin'],
            self.wheel_angle['lr_wheel_spin'],
            self.wheel_angle['rr_wheel_spin'],
        ]

        self.joint_pub.publish(msg)

        # Publish odom -> base_footprint.
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'

        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0

        t.transform.rotation.z = math.sin(self.yaw / 2.0)
        t.transform.rotation.w = math.cos(self.yaw / 2.0)

        self.tf_broadcaster.sendTransform(t)

    def restore_terminal(self):
        termios.tcsetattr(
            sys.stdin,
            termios.TCSADRAIN,
            self.old_settings
        )


def main():
    rclpy.init()
    node = VisualDrive()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.restore_terminal()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
