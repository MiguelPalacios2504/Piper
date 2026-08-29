#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
import pygame
import os, time

class GamepadPublisher(Node):
    def __init__(self):
        super().__init__('gamepad_publisher')

        # --- Publisher ROS2 ---
        self.pub = self.create_publisher(Joy, '/joy', 10)

        # --- Inicializar pygame ---
        pygame.init()
        pygame.joystick.init()

        if pygame.joystick.get_count() == 0:
            self.get_logger().error("❌ No se detectó ningún gamepad.")
            exit()

        self.joy = pygame.joystick.Joystick(0)
        self.joy.init()
        self.get_logger().info(f"✅ Gamepad detectado: {self.joy.get_name()}")
        self.get_logger().info(f"Ejes={self.joy.get_numaxes()}  Botones={self.joy.get_numbuttons()}  Hats={self.joy.get_numhats()}")

        # Timer a 50 Hz
        self.timer = self.create_timer(0.02, self.loop)

    def loop(self):
        pygame.event.pump()

        # Leer todos los ejes, botones y hats
        axes = [float(self.joy.get_axis(i)) for i in range(self.joy.get_numaxes())]
        buttons = [int(self.joy.get_button(i)) for i in range(self.joy.get_numbuttons())]
        hats = []
        for i in range(self.joy.get_numhats()):
            hat = self.joy.get_hat(i)
            # convertir cada valor del hat en float
            hats.extend([float(hat[0]), float(hat[1])])

        # Crear mensaje Joy estándar
        msg = Joy()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.axes = axes + hats
        msg.buttons = buttons
        self.pub.publish(msg)

        # Mostrar en consola (para depurar)
        os.system("clear")
        print("🎮 GAMEPAD ESTADO\n")
        for i, a in enumerate(axes):
            print(f"Axis {i:>2}: {a:+.3f}")
        for i, b in enumerate(buttons):
            print(f"Button {i:>2}: {'●' if b else '○'}")
        for i, h in enumerate(range(0, len(hats), 2)):
            print(f"Hat {i}: ({hats[h]:+.0f}, {hats[h+1]:+.0f})")


def main(args=None):
    rclpy.init(args=args)
    node = GamepadPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
