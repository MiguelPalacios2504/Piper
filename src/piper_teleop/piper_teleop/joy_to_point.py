#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
import pygame
import os
import math

class JoyToPoint(Node):
    def __init__(self):
        super().__init__('joy_to_point')

        # --- Publicador ROS2 ---
        self.pub = self.create_publisher(Point, 'joy_delta', 10)

        # --- Inicializar pygame ---
        pygame.init()
        pygame.joystick.init()
        if pygame.joystick.get_count() == 0:
            self.get_logger().error("❌ No se detectó ningún gamepad.")
            exit()
        self.joy = pygame.joystick.Joystick(0)
        self.joy.init()
        self.get_logger().info(f"✅ Gamepad detectado: {self.joy.get_name()}")

        # --- Parámetros ---
        self.step = 0.005  # tamaño mínimo de paso: 5 mm
        self.scale = 1.0   # multiplicador para sensibilidad
        self.timer = self.create_timer(0.02, self.loop)  # 50 Hz

    def quantize(self, value):
        """Redondea el valor al múltiplo más cercano de self.step"""
        return round(value / self.step) * self.step

    def loop(self):
        pygame.event.pump()

        # Leer ejes del joystick
        lx = self.joy.get_axis(1)   # eje izquierdo Y (X del robot)
        rz = self.joy.get_axis(3)   # eje derecho Y (Z del robot)

        # Leer hat para el eje Y (cruceta)
        hat_x, hat_y = self.joy.get_hat(0)

        # Escalar valores (en metros)
        dx_raw = lx * self.step * self.scale
        dy_raw = hat_y * self.step * self.scale
        dz_raw = -rz * self.step * self.scale

        # Redondear a múltiplos de 5 mm
        dx = self.quantize(dx_raw)
        dy = self.quantize(dy_raw)
        dz = self.quantize(dz_raw)

        # Publicar solo si hay cambio
        if abs(dx) > 1e-5 or abs(dy) > 1e-5 or abs(dz) > 1e-5:
            msg = Point()
            msg.x, msg.y, msg.z = dx, dy, dz
            self.pub.publish(msg)

            os.system("clear")
            print(f"Δx={dx:+.3f} m  Δy={dy:+.3f} m  Δz={dz:+.3f} m")

def main(args=None):
    rclpy.init(args=args)
    node = JoyToPoint()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
