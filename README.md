# AQUABOT: Low-Cost Autonomous Surface Vehicle for Real-Time Bathymetric Surveying

[![Python 3.11+](https://img.shields.io/badge/python-3.11+-blue.svg)](https://www.python.org/downloads/)
[![ArduRover](https://img.shields.io/badge/ArduRover-4.5.7-green.svg)](https://ardupilot.org/)
[![BlueOS](https://img.shields.io/badge/BlueOS-1.4.2-orange.svg)](https://blueos.cloud/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

> A multi-sensor autonomous surface vehicle platform for bathymetric pool surveying, featuring a novel 7-strategy confidence-weighted sensor fusion pipeline, autonomous lawnmower path planning, and 4G remote teleoperation — built on commodity hardware at 30–100× lower cost than commercial equivalents.

---

## Abstract

Bathymetric surveying of inland water bodies remains labour-intensive, expensive, and often produces spatially sparse depth maps. Commercial unmanned surface vehicles (USVs) address autonomy but cost ₹15–50 lakh and offer limited customisability for research workflows. We present **AQUABOT**, an open-source USV platform built on a Raspberry Pi 4 and Pixhawk 4 autopilot that performs autonomous lawnmower-pattern surveys while fusing data from four sensor modalities (camera, 2D LiDAR, single-beam sonar, and GNSS) in real time.

Our primary contribution is a **confidence-weighted multi-strategy fusion pipeline** that combines seven complementary obstacle-detection strategies — LiDAR-Gate, Water-Mask, Temporal Persistence, Sonar-Drop, LiDAR-Cluster, Adaptive-Water, and Confidence Scoring — to achieve robust obstacle detection with quantified uncertainty. The system logs synchronised 24-channel sensor data at 2 Hz alongside annotated video, enabling post-survey Delaunay-based volumetric estimation.

The entire platform is remotely operable over 4G LTE via a ZeroTier VPN overlay, eliminating the need for line-of-sight radio links. The bill of materials is approximately ₹50,000.

---

## Key Contributions

1. **Seven-Strategy Confidence-Weighted Fusion Pipeline**
   Unlike threshold-based single-sensor approaches common in low-cost USVs, we fuse camera-based contour detection, LiDAR angular gating, water-surface masking with online colour learning, temporal persistence tracking, sonar anomaly detection, LiDAR spatial clustering, and a weighted confidence scorer into a unified obstacle-assessment framework. Each strategy votes on candidate detections; the confidence score determines whether to halt, manoeuvre, or continue.

2. **Real-Time Four-Modality Sensor Integration**
   Camera (10 FPS), 2D LiDAR (148 pts/scan), single-beam sonar (5 Hz), and GNSS are processed concurrently in separate threads with lock-free data sharing, enabling sustained operation on a single-board computer without GPU acceleration.

3. **Remote 4G Teleoperation Architecture**
   A SIM7600X LTE modem combined with ZeroTier creates a peer-to-peer VPN overlay, allowing dashboard access from any internet-connected device without port forwarding, dynamic DNS, or static IP configuration.

4. **Low-Cost Reproducibility**
   The complete BOM is ≈₹50,000 — a 30–100× reduction compared to commercial bathymetric USVs — with all software open-sourced.

---

## System Architecture

```
┌──────────────────────────────────────────────────────────────┐
│                    Raspberry Pi 4 / BlueOS                   │
│                                                              │
│  ┌─────────────────────┐     ┌──────────────────────────┐   │
│  │  Fusion Engine       │     │  Navigation Controller   │   │
│  │  (Port 8765)         │     │  (Port 8770)             │   │
│  │                      │     │                          │   │
│  │  • Camera pipeline   │     │  • Lawnmower planner     │   │
│  │  • LiDAR clustering  │◄───►│  • Skid-steer commands   │   │
│  │  • Sonar depth       │     │  • Manual override       │   │
│  │  • GPS tracking      │     │  • Obstacle halt logic   │   │
│  │  • 7-strategy fusion │     │  • Waypoint sequencer    │   │
│  │  • CSV + MP4 logging │     │  • Emergency stop        │   │
│  └──────────┬───────────┘     └────────────┬─────────────┘   │
│             │                              │                 │
│             └──────────┬───────────────────┘                 │
│                        │ mavlink2rest (HTTP)                 │
│                        ▼                                     │
│              ┌─────────────────┐                             │
│              │   Pixhawk 4     │                             │
│              │   ArduRover     │                             │
│              │   4.5.7 STABLE  │                             │
│              └────────┬────────┘                             │
│                       │ PWM                                  │
│              ┌────────┴────────┐                             │
│              ▼                 ▼                              │
│         Thruster L        Thruster R                         │
│         (Servo1/73)       (Servo3/74)                        │
└──────────────────────────────────────────────────────────────┘
```

---

## Hardware

| Component | Model | Specification | Interface |
|-----------|-------|---------------|-----------|
| Compute | Raspberry Pi 4B | ARM Cortex-A72, 4 GB RAM | — |
| Autopilot | Pixhawk 4 | ArduRover 4.5.7, EKF3 | USB-MAVLink |
| Camera | OV5647 | 5 MP, 53.5° HFOV | CSI / V4L2 |
| LiDAR | RPLidar A1 | 360°, 8 m range, ~148 pts/rev | USB-UART 115200 |
| Sonar | BlueRobotics Ping1D | 0.5–30 m, 115 kHz | USB-UART 115200 |
| GNSS | u-blox SE100 | L1 C/A, via Pixhawk | MAVLink GPS_RAW_INT |
| Modem | Waveshare SIM7600X | LTE Cat-4, RNDIS + AT | USB (6× ttyUSB) |
| Thrusters | 2× BLDC w/ ESC | Skid-steer, 1100–1900 µs | Pixhawk servo out |
| Power | LiPo + buck converter | 12 V → 5 V for Pi | XT60 + barrel |

---

## Repository Structure

```
aquabot/
├── README.md                   # this file
├── LICENSE
├── requirements.txt
├── setup.cfg
│
├── config/
│   ├── vehicle_params.yaml     # Pixhawk parameter reference
│   ├── pool_boundary.json      # GPS boundary definition
│   ├── fusion_config.yaml      # fusion thresholds & weights
│   └── network_config.yaml     # ZeroTier, 4G, port assignments
│
├── src/
│   ├── __init__.py
│   ├── fusion_engine.py        # sensor fusion master (port 8765)
│   ├── nav_controller.py       # navigation dashboard (port 8770)
│   │
│   ├── sensors/
│   │   ├── __init__.py
│   │   ├── camera.py           # V4L2 capture + MJPEG encoding
│   │   ├── lidar.py            # RPLidar A1 driver + clustering
│   │   ├── sonar.py            # Ping1D depth reader
│   │   └── gps.py              # MAVLink GPS poller
│   │
│   ├── fusion/
│   │   ├── __init__.py
│   │   ├── strategies.py       # 7 fusion strategies
│   │   ├── tracker.py          # multi-frame IOU tracker
│   │   ├── water_learner.py    # online water-colour model
│   │   └── confidence.py       # weighted confidence scorer
│   │
│   ├── navigation/
│   │   ├── __init__.py
│   │   ├── path_planner.py     # lawnmower coverage planner
│   │   ├── motor_mixer.py      # skid-steer command generator
│   │   └── obstacle_halt.py    # reactive halt logic
│   │
│   ├── dashboard/
│   │   ├── __init__.py
│   │   ├── fusion_ui.html      # sensor fusion dashboard
│   │   └── nav_ui.html         # navigation dashboard
│   │
│   └── utils/
│       ├── __init__.py
│       ├── mavlink_bridge.py   # mavlink2rest wrapper
│       ├── geo.py              # geodetic utilities
│       ├── csv_logger.py       # synchronised 24-channel logger
│       └── volume_estimator.py # Delaunay triangulation
│
├── scripts/
│   ├── setup.sh                # dependency installer
│   ├── launch.sh               # start both processes
│   ├── stop.sh                 # emergency stop + cleanup
│   ├── esc_calibrate.sh        # ESC learn procedure
│   └── motor_test.sh           # direct PWM diagnostic
│
├── docs/
│   ├── ARCHITECTURE.md         # detailed design document
│   ├── FUSION_STRATEGIES.md    # 7-strategy technical description
│   ├── DEPLOYMENT.md           # field deployment guide
│   ├── PARAMETER_TUNING.md     # Pixhawk parameter reference
│   └── figures/
│       └── (screenshots, diagrams)
│
└── tests/
    ├── test_geo.py
    ├── test_path_planner.py
    └── test_confidence.py
```

---

## Quick Start

```bash
# 1. Clone
git clone https://github.com/<your-handle>/aquabot.git
cd aquabot

# 2. Install dependencies (on BlueOS Pi)
bash scripts/setup.sh

# 3. Edit pool boundary
nano config/pool_boundary.json

# 4. Launch
bash scripts/launch.sh

# 5. Open dashboards
#    Sensor fusion:  http://<pi-ip>:8765/
#    Navigation:     http://<pi-ip>:8770/
```

See [docs/DEPLOYMENT.md](docs/DEPLOYMENT.md) for detailed field instructions.

---

## Fusion Pipeline

The confidence-weighted fusion pipeline operates per-frame on every camera image:

```
Camera frame
    │
    ├──► Contour detection (Canny + morphological closing)
    │        │
    │        ▼
    │    Candidate bounding boxes
    │        │
    │        ├──► [A] LiDAR-Gate: cross-check azimuth overlap with LiDAR returns
    │        ├──► [B] Water-Mask: suppress candidates inside learned water region
    │        ├──► [C] Temporal: require persistence across N consecutive frames
    │        ├──► [D] Sonar-Drop: flag sudden depth changes beneath candidate
    │        ├──► [E] LiDAR-Cluster: spatial clustering of nearby LiDAR points
    │        ├──► [F] Adaptive-Water: online HSV model of water surface
    │        └──► [G] Confidence: weighted combination → accept/reject
    │
    ▼
Confirmed obstacles with fused distance + confidence score
```

Each strategy assigns a partial score. The final confidence is:

```
C = 0.35·L + 0.30·P + 0.15·S + 0.20·H
```

where L = LiDAR agreement, P = persistence, S = size plausibility, H = horizon-relative position. Detections below `C_min = 0.40` are suppressed. See [docs/FUSION_STRATEGIES.md](docs/FUSION_STRATEGIES.md) for derivation and tuning.

---

## Performance

| Metric | Value | Conditions |
|--------|-------|------------|
| Camera throughput | 10.3 FPS | 640×480, MJPEG, Pi 4 |
| LiDAR scan density | 148 pts/revolution | RPLidar A1, 5.5 Hz rotation |
| Sonar sampling rate | 5 Hz | Ping1D, 115 kHz |
| Obstacle detection (3 targets) | 3/3 detected | Indoor structured environment |
| LiDAR-fused distance accuracy | ±0.15 m | Cross-validated with tape measure |
| Alarm latency (obstacle < 1.5 m) | < 200 ms | Dashboard tick = 250 ms |
| CSV logging rate | 2 Hz, 24 channels | Synchronised across all modalities |
| Dashboard load (4G) | < 2 s | Airtel LTE, ZeroTier overlay |
| Path planning (50 m × 5 m pool) | 30 waypoints, 1.5 m spacing | 35-point GPS boundary |
| BOM cost | ≈ ₹50,000 | Excluding hull and batteries |

---

## Citation

If you use AQUABOT in your research, please cite:

```bibtex
@misc{aquabot2026,
  author       = {<Your Name>},
  title        = {AQUABOT: Low-Cost Autonomous Surface Vehicle for Real-Time Bathymetric Surveying},
  year         = {2026},
  institution  = {Indian Institute of Technology Delhi},
  note         = {Available at https://github.com/<your-handle>/aquabot}
}
```

---

## License

MIT — see [LICENSE](LICENSE) for details.

---

## Acknowledgements

Built at IIT Delhi. Autopilot firmware by [ArduPilot](https://ardupilot.org/). Companion computer OS by [BlueOS](https://blueos.cloud/). Sonar driver by [BlueRobotics](https://bluerobotics.com/).
