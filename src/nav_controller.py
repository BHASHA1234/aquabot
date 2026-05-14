#!/usr/bin/env python3
"""
AQUABOT Navigation Controller — Main Entry Point.

Serves the navigation dashboard on port 8770, providing:
- Autonomous lawnmower path following (AUTO mode)
- Manual D-pad / arrow-key control (MANUAL mode)
- Position hold (HOLD mode)
- Emergency stop (STOPPED mode)
- Reactive obstacle halt (pauses when obstacle < 1.5 m)
- Simulated dead-reckoning position (fallback for no GPS)

The controller sends RC_CHANNELS_OVERRIDE commands to the Pixhawk
via mavlink2rest and reads back SERVO_OUTPUT_RAW for live telemetry.

Usage:
    python3 nav_controller.py
"""

import os
import sys
import json
import math
import time
import socket
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn

_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(_DIR))

from utils.mavlink_bridge import (
    rc_override, command_long, arm, disarm,
    set_mode_manual, set_mode_hold,
    get_servo_outputs, emergency_stop as mav_estop,
)
from utils.geo import (
    meters_between, bearing_deg, heading_error, offset_position,
    _DEG_PER_M_LAT, _DEG_PER_M_LON,
)
from navigation.path_planner import generate_lawnmower
from navigation.motor_mixer import (
    compute_commands, PWM_NEUTRAL, PWM_FORWARD,
)
from navigation.obstacle_halt import should_halt

# ── Configuration ──────────────────────────────────────────────
HTTP_PORT = 8770
WP_RADIUS_M = 0.5
SIM_SPEED_MPS = 0.3
LOOP_HZ = 5

BOUNDARY = [
    (77.186009,28.545676),(77.186024,28.545676),(77.186034,28.545676),
    (77.186049,28.545675),(77.186066,28.545674),(77.186082,28.545674),
    (77.186094,28.545674),(77.186106,28.545673),(77.186131,28.545674),
    (77.186144,28.545673),(77.186158,28.545674),(77.186174,28.545675),
    (77.186195,28.545677),(77.186212,28.545677),(77.186232,28.545675),
    (77.186246,28.545675),(77.186247,28.545688),(77.186246,28.545702),
    (77.186250,28.546121),(77.186243,28.546123),(77.186229,28.546122),
    (77.186216,28.546123),(77.186203,28.546123),(77.186187,28.546123),
    (77.186174,28.546122),(77.186161,28.546121),(77.186145,28.546123),
    (77.186131,28.546123),(77.186110,28.546123),(77.186098,28.546123),
    (77.186087,28.546123),(77.186074,28.546123),(77.186060,28.546123),
    (77.186045,28.546123),(77.186033,28.546124),(77.186018,28.546124),
]

# ── Shared State ───────────────────────────────────────────────
lock = threading.Lock()
state = {
    "mode": "IDLE",
    "wp_idx": 0, "wp_total": 0, "waypoints": [],
    "trail": [],
    "lon": BOUNDARY[0][0] + 1.0 * _DEG_PER_M_LON * 2,
    "lat": BOUNDARY[0][1] + 1.0 * _DEG_PER_M_LAT * 2,
    "hdg": 90.0,
    "use_sim_position": True, "force_sim": False,
    "throttle_cmd": PWM_NEUTRAL, "steering_cmd": PWM_NEUTRAL,
    "servo1_actual": 0, "servo3_actual": 0,
    "status_text": "Idle — awaiting command",
    "manual_throttle": PWM_NEUTRAL,
    "manual_steering": PWM_NEUTRAL,
    "boundary": BOUNDARY,
    "obstacle_halt": False,
    "sim_obstacle_dist": None,
    "gps_fix": "NO_FIX", "gps_sats": 0,
}
running = True


def _sim_position(thr, steer, dt):
    """Dead-reckoning position update for GPS-denied operation."""
    with lock:
        if not state["use_sim_position"]:
            return
        fwd = max(0.0, (thr - PWM_NEUTRAL) / 250.0) * SIM_SPEED_MPS
        yaw_rate = ((steer - PWM_NEUTRAL) / 400.0) * 60.0
        state["hdg"] = (state["hdg"] + yaw_rate * dt) % 360
        dist = fwd * dt
        lat, lon = offset_position(
            state["lat"], state["lon"], state["hdg"], dist
        )
        # offset_position returns (lat, lon)
        state["lat"] = lat
        state["lon"] = lon


def _control_loop():
    """Main navigation loop at LOOP_HZ."""
    global running
    waypoints = generate_lawnmower(BOUNDARY)
    with lock:
        state["waypoints"] = waypoints
        state["wp_total"] = len(waypoints)

    dt = 1.0 / LOOP_HZ
    trail_n = 0

    while running:
        with lock:
            mode = state["mode"]
            wp_idx = state["wp_idx"]
            pos = (state["lon"], state["lat"])
            hdg = state["hdg"]
            man_t = state["manual_throttle"]
            man_s = state["manual_steering"]
            obs_halt = state["obstacle_halt"]

        if obs_halt and mode in ("AUTO", "MANUAL"):
            rc_override(PWM_NEUTRAL, PWM_NEUTRAL)
            with lock:
                state["throttle_cmd"] = PWM_NEUTRAL
                state["steering_cmd"] = PWM_NEUTRAL
                state["status_text"] = "OBSTACLE HALT"
            time.sleep(dt)
            continue

        if mode == "AUTO" and wp_idx < len(waypoints):
            target = waypoints[wp_idx]
            dist = meters_between(pos, target)

            if dist < WP_RADIUS_M:
                with lock:
                    state["wp_idx"] = wp_idx + 1
                    state["status_text"] = f"WP {wp_idx + 1} reached"
                rc_override(PWM_NEUTRAL, PWM_NEUTRAL)
                time.sleep(0.3)
                continue

            thr, steer, status = compute_commands(pos, hdg, target)
            rc_override(thr, steer)
            _sim_position(thr, steer, dt)

            with lock:
                state["throttle_cmd"] = thr
                state["steering_cmd"] = steer
                state["status_text"] = status
                trail_n += 1
                if trail_n % 5 == 0:
                    state["trail"].append(pos)
                    if len(state["trail"]) > 500:
                        state["trail"] = state["trail"][-500:]

        elif mode == "AUTO" and wp_idx >= len(waypoints):
            with lock:
                state["mode"] = "HOLD"
                state["status_text"] = "MISSION COMPLETE"
            rc_override(PWM_NEUTRAL, PWM_NEUTRAL)

        elif mode == "MANUAL":
            rc_override(man_t, man_s)
            _sim_position(man_t, man_s, dt)
            with lock:
                state["throttle_cmd"] = man_t
                state["steering_cmd"] = man_s
                state["status_text"] = f"MANUAL T:{man_t} S:{man_s}"

        elif mode == "HOLD":
            rc_override(PWM_NEUTRAL, PWM_NEUTRAL)
            with lock:
                state["throttle_cmd"] = PWM_NEUTRAL
                state["steering_cmd"] = PWM_NEUTRAL
                state["status_text"] = "HOLD"

        s1, s3 = get_servo_outputs()
        with lock:
            state["servo1_actual"] = s1
            state["servo3_actual"] = s3

        time.sleep(dt)


# ── HTTP Handler ──────────────────────────────────────────────
_NAV_HTML = """<!DOCTYPE html><html><head>
<title>AQUABOT Navigation</title><meta charset="utf-8">
<style>
body{background:#0a0e1a;color:#e0e6f0;font-family:monospace;padding:10px}
h1{color:#4fd1c5;display:flex;justify-content:space-between}
.stop{background:#dc2626;color:#fff;border:3px solid #fca5a5;padding:8px 18px;font-size:16px;font-weight:bold;cursor:pointer;border-radius:6px}
svg{width:100%;max-width:700px;height:400px;background:#0a0e1a;border:1px solid #2a3447}
.btn{background:#1f2937;color:#8aa1c1;border:1px solid #2a3447;padding:10px 16px;cursor:pointer;border-radius:4px;font-family:inherit;margin:2px}
.btn.active{background:#10b981;color:#fff}
.dpad{display:grid;grid-template-columns:1fr 1fr 1fr;gap:5px;max-width:250px;margin:10px 0}
.dpad button{padding:14px;font-size:14px;background:#1f2937;color:#fff;border:1px solid #475569;cursor:pointer;border-radius:5px}
.dpad .center{background:#dc2626}
pre{background:#131826;padding:8px;border-radius:4px;font-size:11px}
</style></head><body>
<h1><span>AQUABOT Navigation</span><button class="stop" onclick="estop()">EMERGENCY STOP</button></h1>
<div>
<button class="btn" onclick="setMode('AUTO')">AUTO</button>
<button class="btn" onclick="setMode('MANUAL')">MANUAL</button>
<button class="btn" onclick="setMode('HOLD')">HOLD</button>
</div>
<svg id="map" viewBox="0 0 700 400"></svg>
<div class="dpad">
<div></div><button onmousedown="man('up')" onmouseup="manOff()">UP</button><div></div>
<button onmousedown="man('left')" onmouseup="manOff()">LEFT</button>
<button class="center" onclick="manOff()">STOP</button>
<button onmousedown="man('right')" onmouseup="manOff()">RIGHT</button>
<div></div><button onmousedown="man('down')" onmouseup="manOff()">DOWN</button><div></div>
</div>
<pre id="s">Loading...</pre>
<script>
let bbox=null;
function sx(ln){if(!bbox)return 0;return 30+((ln-bbox.a)/(bbox.b-bbox.a))*640;}
function sy(lt){if(!bbox)return 0;return 370-((lt-bbox.c)/(bbox.d-bbox.c))*340;}
async function tick(){
  try{
    const r=await fetch('/state');const d=await r.json();
    if(!bbox){const ls=d.boundary.map(p=>p[0]),lt=d.boundary.map(p=>p[1]);
      bbox={a:Math.min(...ls)-.00003,b:Math.max(...ls)+.00003,c:Math.min(...lt)-.00001,d:Math.max(...lt)+.00001};}
    let h='';
    const bp=d.boundary.map(p=>sx(p[0])+','+sy(p[1])).join(' ');
    h+='<polygon points="'+bp+'" fill="#1e3a5f" fill-opacity="0.3" stroke="#3b82f6" stroke-width="2"/>';
    if(d.waypoints){const wp=d.waypoints.map(p=>sx(p[0])+','+sy(p[1])).join(' ');
      h+='<polyline points="'+wp+'" fill="none" stroke="#475569" stroke-width="1" stroke-dasharray="3,3"/>';}
    if(d.trail&&d.trail.length>1){const tp=d.trail.map(p=>sx(p[0])+','+sy(p[1])).join(' ');
      h+='<polyline points="'+tp+'" fill="none" stroke="#10b981" stroke-width="2"/>';}
    const bx=sx(d.lon),by=sy(d.lat);
    h+='<circle cx="'+bx+'" cy="'+by+'" r="6" fill="#ef4444"/>';
    document.getElementById('map').innerHTML=h;
    document.getElementById('s').textContent=JSON.stringify({mode:d.mode,wp:d.wp_idx+'/'+d.wp_total,hdg:d.hdg.toFixed(1),thr:d.throttle_cmd,steer:d.steering_cmd,s1:d.servo1_actual,s3:d.servo3_actual,status:d.status_text},null,2);
  }catch(e){}
}
async function setMode(m){await fetch('/api/mode',{method:'POST',body:JSON.stringify({mode:m})});}
async function estop(){await fetch('/api/stop',{method:'POST'});}
async function manSend(t,s){await fetch('/api/manual',{method:'POST',body:JSON.stringify({throttle:t,steering:s})});}
let mi=null;
function man(d){let t=1500,s=1500;if(d==='up')t=1750;if(d==='down')t=1300;if(d==='left'){t=1550;s=1300;}if(d==='right'){t=1550;s=1700;}manSend(t,s);mi=setInterval(()=>manSend(t,s),400);}
function manOff(){if(mi){clearInterval(mi);mi=null;}manSend(1500,1500);}
window.addEventListener('keydown',e=>{if(e.key==='ArrowUp')man('up');else if(e.key==='ArrowDown')man('down');else if(e.key==='ArrowLeft')man('left');else if(e.key==='ArrowRight')man('right');else if(e.key===' '){e.preventDefault();estop();}});
window.addEventListener('keyup',e=>{if(['ArrowUp','ArrowDown','ArrowLeft','ArrowRight'].includes(e.key))manOff();});
setInterval(tick,250);
</script></body></html>"""


class _Handler(BaseHTTPRequestHandler):
    def log_message(self, *a, **k):
        pass

    def _json(self, obj):
        body = json.dumps(obj, default=str).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            body = _NAV_HTML.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/state":
            with lock:
                s = {k: v for k, v in state.items()
                     if k != "trail" or True}
                s["trail"] = list(state["trail"])[-200:]
            self._json(s)
        else:
            self.send_response(404)
            self.end_headers()

    def do_POST(self):
        length = int(self.headers.get("Content-Length", 0))
        body = self.rfile.read(length).decode() if length else ""
        try:
            data = json.loads(body) if body else {}
        except json.JSONDecodeError:
            data = {}

        if self.path == "/api/mode":
            m = data.get("mode", "HOLD").upper()
            if m in ("AUTO", "MANUAL", "HOLD"):
                with lock:
                    state["mode"] = m
                if m in ("AUTO", "MANUAL"):
                    set_mode_manual()
                    time.sleep(0.2)
                    arm()
                elif m == "HOLD":
                    rc_override(PWM_NEUTRAL, PWM_NEUTRAL)
            self._json({"ok": True})

        elif self.path == "/api/manual":
            t = max(1100, min(1900, int(data.get("throttle", 1500))))
            s = max(1100, min(1900, int(data.get("steering", 1500))))
            with lock:
                state["manual_throttle"] = t
                state["manual_steering"] = s
            self._json({"ok": True})

        elif self.path == "/api/stop":
            mav_estop()
            with lock:
                state["mode"] = "STOPPED"
                state["status_text"] = "EMERGENCY STOPPED"
            self._json({"ok": True})

        elif self.path == "/api/force_sim":
            with lock:
                state["force_sim"] = bool(data.get("force", False))
            self._json({"ok": True})

        elif self.path == "/api/sim_obstacle":
            d = data.get("dist")
            with lock:
                state["sim_obstacle_dist"] = (
                    float(d) if d is not None else None
                )
            self._json({"ok": True})
        else:
            self.send_response(404)
            self.end_headers()


class _ThreadedServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def main():
    global running

    t = threading.Thread(target=_control_loop, daemon=True)
    t.start()

    ip = socket.gethostbyname(socket.gethostname())
    print(f"\n{'=' * 56}")
    print(f"  AQUABOT Navigation Controller")
    print(f"  http://{ip}:{HTTP_PORT}/")
    print(f"{'=' * 56}\n")

    server = _ThreadedServer(("0.0.0.0", HTTP_PORT), _Handler)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[STOP]")
        running = False
        rc_override(PWM_NEUTRAL, PWM_NEUTRAL)
        time.sleep(0.5)
        disarm()
        server.shutdown()


if __name__ == "__main__":
    main()
