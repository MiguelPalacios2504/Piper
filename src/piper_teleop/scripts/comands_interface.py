#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import time
import pyspacemouse

def safe_value(v):
    """Convierte cualquier valor a float si es posible"""
    try:
        return float(v)
    except Exception:
        return 0.0

if __name__ == "__main__":
    if not pyspacemouse.open():
        print("❌ No se pudo abrir el SpaceMouse. ¿Está conectado?")
        exit(1)

    print("✅ SpaceMouse conectado. Mueve o presiona botones...\n(Ctrl+C para salir)")

    try:
        while True:
            state = pyspacemouse.read()
            if state is not None:
                # Algunos modelos devuelven atributos como objetos o tuplas
                x = safe_value(getattr(state, 'x', 0))
                y = safe_value(getattr(state, 'y', 0))
                z = safe_value(getattr(state, 'z', 0))
                roll = safe_value(getattr(state, 'roll', getattr(state, 'rx', 0)))
                pitch = safe_value(getattr(state, 'pitch', getattr(state, 'ry', 0)))
                yaw = safe_value(getattr(state, 'yaw', getattr(state, 'rz', 0)))
                buttons = getattr(state, 'buttons', 0)

                print(f"Trans: x={x:>6.1f}, y={y:>6.1f}, z={z:>6.1f} | "
                      f"Rot: roll={roll:>6.1f}, pitch={pitch:>6.1f}, yaw={yaw:>6.1f} | "
                      f"Buttons: {buttons}")

            time.sleep(0.05)

    except KeyboardInterrupt:
        print("\nCerrando...")
    finally:
        pyspacemouse.close()
