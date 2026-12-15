#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT_DIR="${1:-${SCRIPT_DIR}/sample_run}"

echo "Recording /camera/image_raw, /scan, /clock, and /tf to: ${OUT_DIR}"
echo "Press Ctrl+C to stop recording."

ros2 bag record \
  -o "${OUT_DIR}" \
  /camera/image_raw \
  /scan \
  /clock \
  /tf
