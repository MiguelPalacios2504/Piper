
#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from piper_msgs.msg import PosCmd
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

class PiperTeleop(Node):
    def __init__(self):
        super().__init__('piper_teleop_cartesian')

        self.pub = self.create_publisher(PosCmd, '/pos_cmd', 10)
        self.timer = self.create_timer(0.05, self.update_cmd)

        self.x, self.y, self.z = 0.25, 0.0, 0.15
        self.roll, self.pitch, self.yaw = 0.0, 0.0, 0.0
        self.gripper = 0.0

        self.step_lin = 0.01
        self.step_ang = 0.05
        self.step_grip = 0.05

        self.get_logger().info("Piper Teleoperation Node started.")
        self.get_logger().info("Use WASD (XY), R/F (Z), IJKL (orientation), O/P (gripper). ESC to quit.")

    def update_cmd(self):
        settings = termios.tcgetattr(sys.stdin)
        key = get_key(settings)
        msg = PosCmd()

        if key == 'w': self.x += self.step_lin
        elif key == 's': self.x -= self.step_lin
        elif key == 'a': self.y += self.step_lin
        elif key == 'd': self.y -= self.step_lin
        elif key == 'r': self.z += self.step_lin
        elif key == 'f': self.z -= self.step_lin
        elif key == 'i': self.pitch += self.step_ang
        elif key == 'k': self.pitch -= self.step_ang
        elif key == 'j': self.yaw += self.step_ang
        elif key == 'l': self.yaw -= self.step_ang
        elif key == 'u': self.roll += self.step_ang
        elif key == 'o': self.roll -= self.step_ang
        elif key == 'p': self.gripper = min(1.0, self.gripper + self.step_grip)
        elif key == 'm': self.gripper = max(0.0, self.gripper - self.step_grip)
        elif key == '\x1b':  # ESC
            self.get_logger().info("Exiting teleoperation.")
            rclpy.shutdown()
            return

        msg.x, msg.y, msg.z = self.x, self.y, self.z
        msg.roll, msg.pitch, msg.yaw = self.roll, self.pitch, self.yaw
        msg.gripper = self.gripper
        msg.mode1, msg.mode2 = 0, 0

        self.pub.publish(msg)
        self.get_logger().info(f"Pose: x={self.x:.3f} y={self.y:.3f} z={self.z:.3f} "
                               f"rpy=({self.roll:.2f},{self.pitch:.2f},{self.yaw:.2f}) grip={self.gripper:.2f}")

def main(args=None):
    rclpy.init(args=args)
    node = PiperTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
