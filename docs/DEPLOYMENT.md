# Deployment Guide

## Prerequisites

- Raspberry Pi 4 (4 GB) running BlueOS 1.4.x
- Pixhawk 4 connected via USB, running ArduRover 4.5.7
- All sensors physically connected (camera on CSI, LiDAR and sonar on USB, GPS via Pixhawk)
- Airtel SIM in SIM7600X HAT (optional, for remote operation)

## First-Time Setup

```bash
# 1. SSH or open BlueOS terminal
# 2. Clone or copy the repository to /shortcuts/userdata/usv/aquabot/
# 3. Install dependencies
cd /shortcuts/userdata/usv/aquabot
bash scripts/setup.sh

# 4. Configure Pixhawk parameters
#    Open BlueOS UI → Vehicle Setup → Parameters
#    Set all values from config/vehicle_params.yaml
#    CRITICAL: ATC_SPEED_FF = 1.0 (default is 0, motors won't drive forward)
#    Click Write/Save, then Restart Autopilot

# 5. Edit pool boundary if needed
nano config/pool_boundary.json
```

## Launch

```bash
bash scripts/launch.sh
```

Opens two dashboards:
- `http://<pi-ip>:8765/` — Sensor fusion (camera, LiDAR, sonar, GPS)
- `http://<pi-ip>:8770/` — Navigation (map, motors, manual control)

## Field Checklist

1. Power up boat, verify dashboards load
2. Outdoors: compass calibration via QGC (rotate 360° on 3 axes)
3. Outdoors: accelerometer calibration via QGC (6 orientations)
4. Wait for GPS 3D fix (dashboard shows sats > 8)
5. Bench test (props OFF): MANUAL → arrow keys → both motors respond
6. Install propellers, lower boat with tether
7. MANUAL test in water
8. Switch to AUTO for survey
9. Monitor dashboards, STOP if needed

## Emergency Stop

```bash
bash scripts/stop.sh
```
Or press SPACEBAR in the nav dashboard, or click the red EMERGENCY STOP button.

## After Survey

CSV files: `/shortcuts/userdata/usv/logs/`
MP4 files: `/shortcuts/userdata/usv/recordings/`

## Troubleshooting

| Symptom | Cause | Fix |
|---------|-------|-----|
| `import numpy` fails | Missing libopenblas | `apt-get install -y libopenblas0` |
| `import cv2` fails | Missing libwebp/libcblas | `apt-get install -y libwebp7 libatlas3-base` |
| Camera "device busy" | Another process holds /dev/video0 | Kill old processes: `pkill -f fusion_engine` |
| LiDAR not detected | Wrong USB port or powered off | Check `ls /dev/ttyUSB*`, try unplugging/replugging |
| Motors don't move | Not armed, or ATC_SPEED_FF=0 | Check arm status, verify parameter |
| Port 8765 in use | Old process still running | `pkill -f fusion_engine` then restart |
