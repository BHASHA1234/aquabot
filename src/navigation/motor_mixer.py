"""
Skid-steer motor command generator.

Computes throttle and steering PWM values based on the heading
error between the vehicle's current orientation and the bearing
to the target waypoint. Three regimes:

  1. |error| > TURN_THRESHOLD  → Pivot in place (one motor fwd,
     one reverse). Used at waypoint turns to minimise overshoot.

  2. SLIGHT_CORRECT < |error| < TURN_THRESHOLD  → Both motors
     forward with differential steering. Proportional to error.

  3. |error| < SLIGHT_CORRECT  → Pure forward, equal PWM on both.
     Produces a straight-line trajectory between waypoints.

This module only computes the PWM pair. The actual dispatch to
the autopilot is handled by mavlink_bridge.rc_override().
"""

from ..utils.geo import meters_between, bearing_deg, heading_error

PWM_NEUTRAL = 1500
PWM_FORWARD = 1750
TURN_THRESHOLD_DEG = 18
SLIGHT_CORRECT_DEG = 8


def compute_commands(current_pos: tuple,
                     current_hdg: float,
                     target_wp: tuple) -> tuple:
    """
    Determine throttle and steering PWM for a skid-steer boat.

    Parameters
    ----------
    current_pos : (lon, lat)
    current_hdg : float (degrees, 0 = north)
    target_wp : (lon, lat)

    Returns
    -------
    (throttle_pwm, steering_pwm, status_string)
    """
    dist = meters_between(current_pos, target_wp)
    target_brg = bearing_deg(current_pos, target_wp)
    err = heading_error(current_hdg, target_brg)

    if abs(err) > TURN_THRESHOLD_DEG:
        # Regime 1: pivot in place
        if err > 0:
            return (PWM_NEUTRAL + 50, 1750,
                    f"PIVOT-R err={err:.0f}deg")
        else:
            return (PWM_NEUTRAL + 50, 1250,
                    f"PIVOT-L err={err:.0f}deg")

    if abs(err) > SLIGHT_CORRECT_DEG:
        # Regime 2: differential correction
        steer = max(1300, min(1700, PWM_NEUTRAL + int(err * 8)))
        return PWM_FORWARD, steer, f"CORRECT err={err:.0f}deg"

    # Regime 3: straight-line forward
    return PWM_FORWARD, PWM_NEUTRAL, f"FORWARD dist={dist:.1f}m"
