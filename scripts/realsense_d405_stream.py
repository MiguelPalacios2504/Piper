#!/usr/bin/env python3
"""Basic RealSense D405 color + depth stream viewer."""

import argparse
import sys

import cv2
import numpy as np


def parse_args():
    parser = argparse.ArgumentParser(description='RealSense D405 basic stream viewer')
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    parser.add_argument('--fps', type=int, default=30)
    parser.add_argument('--serial', default='', help='Camera serial (optional)')
    return parser.parse_args()


def main():
    args = parse_args()

    try:
        import pyrealsense2 as rs
    except ImportError:
        print('Install pyrealsense2: pip3 install pyrealsense2', file=sys.stderr)
        return 1

    ctx = rs.context()
    devices = ctx.query_devices()
    if len(devices) == 0:
        print('No RealSense camera found.', file=sys.stderr)
        return 1

    dev = devices[0]
    name = dev.get_info(rs.camera_info.name)
    serial = dev.get_info(rs.camera_info.serial_number)
    print(f'Camera: {name}  serial={serial}  USB={dev.get_info(rs.camera_info.usb_type_descriptor)}')

    if args.serial and serial != args.serial:
        print(f'Expected serial {args.serial}, found {serial}', file=sys.stderr)
        return 1

    pipeline = rs.pipeline()
    config = rs.config()
    if args.serial:
        config.enable_device(args.serial)
    config.enable_stream(
        rs.stream.color, args.width, args.height, rs.format.bgr8, args.fps)
    config.enable_stream(
        rs.stream.depth, args.width, args.height, rs.format.z16, args.fps)

    profile = pipeline.start(config)
    depth_sensor = profile.get_device().first_depth_sensor()
    depth_scale = depth_sensor.get_depth_scale()
    print(f'Streaming {args.width}x{args.height} @ {args.fps} Hz  depth_scale={depth_scale:.6f} m/unit')
    print('Press q or ESC to quit.')

    align = rs.align(rs.stream.color)
    depth_min_m = 0.1
    depth_max_m = 1.5

    try:
        while True:
            frames = pipeline.wait_for_frames()
            frames = align.process(frames)
            color_frame = frames.get_color_frame()
            depth_frame = frames.get_depth_frame()
            if not color_frame or not depth_frame:
                continue

            color = np.asanyarray(color_frame.get_data())
            depth = np.asanyarray(depth_frame.get_data()).astype(np.float32) * depth_scale

            clipped = np.clip(depth, depth_min_m, depth_max_m)
            norm = ((clipped - depth_min_m) / (depth_max_m - depth_min_m) * 255.0).astype(np.uint8)
            depth_color = cv2.applyColorMap(norm, cv2.COLORMAP_JET)
            invalid = depth <= 0
            depth_color[invalid] = 0

            center_y, center_x = depth.shape[0] // 2, depth.shape[1] // 2
            center_dist = depth[center_y, center_x]

            cv2.putText(
                color, f'D405 {serial}', (10, 24),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            cv2.putText(
                depth_color, f'center: {center_dist:.3f} m', (10, 24),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

            view = np.hstack((color, depth_color))
            cv2.imshow('RealSense D405 (color | depth)', view)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                break
    finally:
        pipeline.stop()
        cv2.destroyAllWindows()

    return 0


if __name__ == '__main__':
    raise SystemExit(main())
