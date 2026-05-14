#!/bin/bash
set -euo pipefail
echo "=== AQUABOT Setup ==="
apt-get update -qq
apt-get install -y -qq libopenblas0 libopenblas-dev libatlas3-base libwebp7 libwebpdemux2 libwebpmux3 libavcodec59 libavformat59 libswscale6 libgtk-3-0 2>&1 | tail -5
pip install --break-system-packages -q numpy opencv-python-headless scipy rplidar bluerobotics-ping
python3 -c "import numpy, cv2, scipy, rplidar, brping; print('All dependencies OK')"
