#!/bin/bash
set -euo pipefail
DIR="$(cd "$(dirname "$0")/.." && pwd)"
LOG="/shortcuts/userdata/usv/runtime_logs"
TS=$(date +%Y%m%d_%H%M%S)
mkdir -p "$LOG"
pkill -f fusion_engine.py 2>/dev/null || true
pkill -f nav_controller.py 2>/dev/null || true
sleep 2
echo "Starting fusion engine (8765)..."
nohup python3 "$DIR/src/fusion_engine.py" > "$LOG/fusion_${TS}.log" 2>&1 &
sleep 5
echo "Starting nav controller (8770)..."
nohup python3 "$DIR/src/nav_controller.py" > "$LOG/nav_${TS}.log" 2>&1 &
sleep 5
echo "Dashboards ready."
