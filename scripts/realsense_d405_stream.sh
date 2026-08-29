#!/usr/bin/env bash
# Lanza el visor basico de la Intel RealSense D405 del robot.
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
python3 "$SCRIPT_DIR/realsense_d405_stream.py" "$@"
