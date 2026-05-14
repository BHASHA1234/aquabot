"""
MAVLink communication layer via the mavlink2rest HTTP bridge.

BlueOS exposes a REST interface to the Pixhawk autopilot at
``http://localhost/mavlink2rest/v1/mavlink``. This module wraps
the common patterns: parameter read/write, RC override, arming,
mode changes, and servo telemetry readback.

All calls are non-blocking with a 2-second timeout. Failures
return False or default values rather than raising, so the
control loop never stalls on a transient HTTP error.
"""

import json
import urllib.request
from typing import Optional

_ENDPOINT = "http://localhost/mavlink2rest/v1/mavlink"
_HEADER = {"system_id": 255, "component_id": 240, "sequence": 0}
_TIMEOUT = 2


def _post(payload: dict) -> bool:
    """Post a MAVLink message via REST. Returns True on success."""
    try:
        req = urllib.request.Request(
            _ENDPOINT,
            data=json.dumps(payload).encode(),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        urllib.request.urlopen(req, timeout=_TIMEOUT).read()
        return True
    except Exception:
        return False


def command_long(command_type: str,
                 p1=0, p2=0, p3=0, p4=0,
                 p5=0, p6=0, p7=0) -> bool:
    """Send a COMMAND_LONG to the autopilot."""
    return _post({
        "header": _HEADER,
        "message": {
            "type": "COMMAND_LONG",
            "target_system": 1,
            "target_component": 1,
            "command": {"type": command_type},
            "confirmation": 0,
            "param1": p1, "param2": p2, "param3": p3, "param4": p4,
            "param5": p5, "param6": p6, "param7": p7,
        },
    })


def rc_override(throttle: int = 1500,
                steering: int = 1500) -> bool:
    """
    Send RC_CHANNELS_OVERRIDE.

    For a skid-steer boat with PILOT_STEER_TYPE=1:
      - chan1 = steering (1100 full-left … 1900 full-right)
      - chan3 = throttle (1100 full-reverse … 1900 full-forward)
    """
    return _post({
        "header": _HEADER,
        "message": {
            "type": "RC_CHANNELS_OVERRIDE",
            "target_system": 1,
            "target_component": 1,
            "chan1_raw": steering,
            "chan2_raw": 1500,
            "chan3_raw": throttle,
            "chan4_raw": 1500,
            "chan5_raw": 0, "chan6_raw": 0,
            "chan7_raw": 0, "chan8_raw": 0,
        },
    })


def arm(force: bool = False) -> bool:
    """Arm the vehicle. Use force=True to bypass pre-arm checks."""
    p2 = 21196 if force else 0
    return command_long("MAV_CMD_COMPONENT_ARM_DISARM", p1=1, p2=p2)


def disarm(force: bool = False) -> bool:
    """Disarm the vehicle."""
    p2 = 21196 if force else 0
    return command_long("MAV_CMD_COMPONENT_ARM_DISARM", p1=0, p2=p2)


def set_mode_manual() -> bool:
    return command_long("MAV_CMD_DO_SET_MODE", p1=1, p2=0)


def set_mode_hold() -> bool:
    return command_long("MAV_CMD_DO_SET_MODE", p1=1, p2=4)


def get_servo_outputs() -> tuple:
    """
    Read current servo PWM outputs.
    Returns (servo1_raw, servo3_raw) or (0, 0) on failure.
    """
    url = (f"{_ENDPOINT}/vehicles/1/components/1"
           f"/messages/SERVO_OUTPUT_RAW")
    try:
        with urllib.request.urlopen(url, timeout=_TIMEOUT) as resp:
            data = json.loads(resp.read())
        msg = data["message"]
        return msg["servo1_raw"], msg["servo3_raw"]
    except Exception:
        return 0, 0


def get_gps_raw() -> Optional[dict]:
    """
    Read GPS_RAW_INT from the autopilot.
    Returns the message dict or None on failure.
    """
    url = (f"{_ENDPOINT}/vehicles/1/components/1"
           f"/messages/GPS_RAW_INT")
    try:
        with urllib.request.urlopen(url, timeout=_TIMEOUT) as resp:
            data = json.loads(resp.read())
        return data.get("message")
    except Exception:
        return None


def emergency_stop() -> None:
    """Switch to HOLD mode and force-disarm."""
    set_mode_hold()
    disarm(force=True)
