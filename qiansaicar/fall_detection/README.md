# ArUco Fall Detection Extension

This module is intentionally separate from the main robot runner. Tune it alone first, then connect the alert signal to the robot mission logic after the thresholds are stable.

Run:

```bash
python3 fall_detector.py --config config.json
```

Optional live preview:

```bash
python3 fall_detector.py --config config.json --show
```

Recommended tuning flow:

1. Attach one configured ArUco marker ID to the person's back.
2. Start the detector and watch the printed `tilt`, `height`, and `y_down` values.
3. Record normal standing/walking values.
4. Record simulated fall values.
5. Adjust `low_height_threshold_m` and `tilt_threshold_deg`.

Detection rule:

```text
tilt angle >= tilt_threshold_deg
and marker is at low physical height
and condition lasts for fall_hold_seconds
=> FALL_ALERT
```

Coordinate note:

OpenCV camera coordinates are roughly `x` right, `y` down, `z` forward. If `camera_height_m` is set, the detector estimates:

```text
marker_height_from_floor = camera_height_m - tvec_y_down_m
```

If the printed height is clearly wrong because the camera is tilted, either tune `camera_height_m` and `low_height_threshold_m`, or set `camera_height_m` to `null` and use `low_camera_y_threshold_m` directly.
