#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import sys, termios, tty, select, math

def get_key(settings):
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], 0.05)
    if rlist:
        key = sys.stdin.read(1)
    else:
        key = ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


class PiperTeleopJoint(Node):
    def __init__(self):
        super().__init__('piper_teleop_joint')
        self.pub = self.create_publisher(JointState, '/joint_states', 10)
        self.timer = self.create_timer(0.05, self.update_cmd)

        # valores iniciales de las juntas (rad)
        self.joints = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.step = 0.05  # incremento por tecla (rad)
        self.gripper_effort = 1.0
        self.get_logger().info("Teleop Piper (joint-based) iniciado.")
        self.get_logger().info("Usa Q/A, W/S, E/D, R/F, T/G, Y/H, U/J para joints 1–7, ESC para salir.")

    def update_cmd(self):
        settings = termios.tcgetattr(sys.stdin)
        key = get_key(settings)

        if key == '\x1b':  # ESC
            self.get_logger().info("Cerrando teleoperador.")
            raise KeyboardInterrupt

        # joint 1
        if key == 'q': self.joints[0] += self.step
        if key == 'a': self.joints[0] -= self.step
        # joint 2
        if key == 'w': self.joints[1] += self.step
        if key == 's': self.joints[1] -= self.step
        # joint 3
        if key == 'e': self.joints[2] += self.step
        if key == 'd': self.joints[2] -= self.step
        # joint 4
        if key == 'r': self.joints[3] += self.step
        if key == 'f': self.joints[3] -= self.step
        # joint 5
        if key == 't': self.joints[4] += self.step
        if key == 'g': self.joints[4] -= self.step
        # joint 6
        if key == 'y': self.joints[5] += self.step
        if key == 'h': self.joints[5] -= self.step
        # gripper
        if key == 'u': self.joints[6] = min(self.joints[6] + 0.005, 0.04)
        if key == 'j': self.joints[6] = max(self.joints[6] - 0.005, 0.0)

        msg = JointState()
        msg.name = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6', 'gripper']
        msg.position = self.joints
        msg.velocity = [0.0]*6 + [10.0]
        msg.effort = [0.0]*6 + [self.gripper_effort]
        self.pub.publish(msg)

        self.get_logger().info(
            f"Joints: [{', '.join(f'{v:.2f}' for v in self.joints)}]"
        )


def main(args=None):
    rclpy.init(args=args)
    node = PiperTeleopJoint()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
