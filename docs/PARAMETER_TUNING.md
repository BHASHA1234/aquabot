# Pixhawk Parameter Tuning Guide

## Critical Parameter: ATC_SPEED_FF

The single most important parameter for AQUABOT motor operation.

**Default value:** 0.0 (ArduRover factory default)
**Required value:** 1.0

With `ATC_SPEED_FF = 0`, the autopilot does not translate forward-throttle
commands into motor output via the feed-forward path. It relies entirely
on the PI controller with GPS speed feedback. Without GPS lock (e.g.,
indoors, or before acquiring satellites), motors receive no forward drive.

**Symptom:** One motor stuck at neutral (1500 µs) while the other responds
correctly to throttle commands.

**Fix:** Set `ATC_SPEED_FF = 1.0` via QGroundControl or BlueOS Parameters UI,
write parameters, restart autopilot.

## ESC Calibration

If both servos output identical PWM but motors behave differently,
the ESCs have mismatched calibration. Procedure:

1. Disconnect ESC battery (physical)
2. Send max throttle continuously: `chan3 = 1900`
3. Connect ESC battery — ESCs beep, learning max
4. Send neutral: `chan3 = 1500` — ESCs beep, learning min
5. Both ESCs now interpret identical PWM identically

Script: `scripts/motor_test.sh`

## Full Parameter List

See `config/vehicle_params.yaml` for all parameters with descriptions.
