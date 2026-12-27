V4.3 - Road-specific density-stability refresh

Updated main script:
  camera_difference_quadrants_adaptive.py

New behaviour:
  - Each road has an independent occupancy-stability timer.
  - If a road's occupancy changes by less than 0.75 percentage points for 30s,
    the system starts a background refresh for that road only.
  - The other three ROI reference files are not reconstructed or replaced.
  - The full-frame master illumination reference is not updated during a
    road-specific refresh.
  - The old reference for the target road remains active during sampling and
    reconstruction. It is replaced only after coverage/MAD validation passes.
  - Foreground pixels that differ from the previous background are excluded,
    so a stationary vehicle is less likely to be incorporated into the model.
  - Each road has a 5-minute cooldown to avoid repeatedly rebuilding an
    unchanged reference every 30 seconds. Failed refreshes also respect this
    cooldown; the global refresh scheduler remains available as another retry.

Configuration constants near the top of the script:
  ROAD_DENSITY_STABLE_SECONDS = 30.0
  ROAD_DENSITY_CHANGE_EPSILON_PP = 0.75
  ROAD_STABILITY_REFRESH_COOLDOWN_SECONDS = 300.0

The epsilon is in occupancy percentage points. For example, a change from
12.0% to 12.6% is considered stable; a change to 12.8% resets the timer.

Run:
  cd ~/traffic/traffic
  python3 -m py_compile camera_difference_quadrants_adaptive.py
  python3 camera_difference_quadrants_adaptive.py

The road-specific refresh is automatic. Existing B/manual, scheduled full
refresh, and master illumination emergency refresh behaviours remain.

Tested in this environment:
  - Python compilation
  - One-road refresh updates only approach_2 in a synthetic test
  - Other three references remained unchanged
  - Master reference remained unchanged for road-only refresh
  - 30-second stability trigger and per-road cooldown
  - Existing full four-road + master-reference commit test
  - Existing master illumination sentinel tests

Hardware FPS and real-camera visual quality still need to be confirmed on the
Raspberry Pi. This remains a prototype occupancy estimator, not a certified
traffic controller.
