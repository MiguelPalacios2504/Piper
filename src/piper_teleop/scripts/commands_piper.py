#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import pygame
import time, os

pygame.init()
pygame.joystick.init()

if pygame.joystick.get_count() == 0:
    print("❌ No se detectó ningún gamepad.")
    exit()

joystick = pygame.joystick.Joystick(0)
joystick.init()

print(f"✅ Gamepad detectado: {joystick.get_name()}")
print(f"Ejes: {joystick.get_numaxes()}, Botones: {joystick.get_numbuttons()}, Hats: {joystick.get_numhats()}")

time.sleep(1)

try:
    while True:
        pygame.event.pump()  # Actualiza eventos
        os.system("clear")   # Limpia la pantalla

        print("🎮 ESTADO DEL GAMEPAD\n")
        print("Ejes:")
        for i in range(joystick.get_numaxes()):
            print(f"  Axis {i}: {joystick.get_axis(i):>7.3f}")

        print("\nBotones:")
        for i in range(joystick.get_numbuttons()):
            val = joystick.get_button(i)
            print(f"  Button {i}: {'●' if val else '○'}")

        print("\nHats (D-Pad):")
        for i in range(joystick.get_numhats()):
            print(f"  Hat {i}: {joystick.get_hat(i)}")

        time.sleep(0.1)

except KeyboardInterrupt:
    print("\n👋 Finalizando lectura.")
