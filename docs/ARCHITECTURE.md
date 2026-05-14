# System Architecture

## Process Model

AQUABOT runs as two independent Python processes on the Raspberry Pi 4:

### Fusion Engine (Port 8765)

Responsible for all sensor acquisition, fusion, and logging:
- Camera capture thread (10 FPS, 640×480)
- LiDAR scan thread (auto-reconnect on error)
- Sonar depth thread (5 Hz sampling)
- GPS poller thread (2 Hz via MAVLink REST)
- CSV logging thread (2 Hz, 24 channels)
- HTTP server thread (dashboard + MJPEG stream + JSON state API)

### Navigation Controller (Port 8770)

Responsible for autonomous and manual vehicle control:
- Control loop thread (5 Hz waypoint sequencing)
- HTTP server thread (dashboard + JSON API)
- Communicates with Pixhawk via mavlink2rest for RC override and servo readback

### Why Two Processes?

**Fault isolation.** If the camera driver crashes (common with V4L2 buffer issues on long-running surveys), the navigation controller continues operating. The operator retains motor control and emergency stop capability even when the sensor pipeline is down.

**Resource isolation.** OpenCV and numpy are memory-intensive. Running them in a separate process prevents memory pressure from interfering with the time-critical control loop.

## Communication

Both processes communicate with the Pixhawk via the `mavlink2rest` HTTP bridge (provided by BlueOS at `http://localhost/mavlink2rest/v1/mavlink`). This bridge serialises MAVLink messages as JSON, enabling control from standard HTTP clients without binary protocol handling.

## Threading Model

Each process uses daemon threads for sensor I/O with the GIL released during sleep/IO waits. Shared state is protected by `threading.Lock`. The HTTP server runs in a `ThreadingMixIn` configuration to handle concurrent dashboard and API requests.

## Network Stack

```
Laptop browser
    │
    ├── Ethernet (192.168.2.2)     ← development
    ├── 4G LTE (SIM7600X)          ← field deployment
    │     └── ZeroTier VPN overlay (10.196.250.168)
    │
    └── HTTP to Pi ports 8765, 8770
            │
            └── Python HTTP servers
                    │
                    └── mavlink2rest (localhost:80)
                            │
                            └── Pixhawk USB-MAVLink
```
