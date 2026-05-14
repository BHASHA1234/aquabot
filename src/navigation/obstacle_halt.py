"""
Reactive obstacle halt logic.

When the nearest confirmed obstacle falls within HALT_DISTANCE_M,
the navigation controller immediately zeros throttle and steering
and holds position until the obstacle clears.

This is a hard safety layer that overrides both AUTO and MANUAL
modes. The operator must clear the halt via the dashboard before
the vehicle will resume.
"""

HALT_DISTANCE_M = 1.5


def should_halt(obstacle_dist: float = None,
                sim_obstacle_dist: float = None) -> bool:
    """
    Determine whether the vehicle should emergency-halt.

    Checks both real (sensor-derived) and simulated (test-injected)
    obstacle distances. Returns True if either is within threshold.
    """
    effective = obstacle_dist

    if sim_obstacle_dist is not None:
        if effective is None or sim_obstacle_dist < effective:
            effective = sim_obstacle_dist

    if effective is not None and effective < HALT_DISTANCE_M:
        return True

    return False
