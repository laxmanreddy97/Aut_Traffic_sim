V5.3.15 — CAMERA MOTION DEADBAND + MANUAL ROI GEOMETRY PRESERVATION

What changed
------------
The V5.3.14 runtime could respond to extremely small movements: defaults were
1.5 px median ROI displacement OR 3.5 px maximum displacement, confirmed over
2 detections. It also ran automatic_refit_corridors() for every ordinary accepted
camera movement, even when the strict homography transformation had passed.
That could replace manually placed quadrilaterals with newly fitted polygons and
start a full four-road fresh reference bake.

V5.3.15 changes
---------------
1. Camera-motion deadband defaults:
   - median ROI movement: 6.0 px
   - maximum ROI movement: 12.0 px
   - consistent detections: 3 (about 3 seconds at the default 1-second interval)
   All are configurable through environment variables:
   CAMERA_REGISTRATION_MIN_ROI_SHIFT_PX
   CAMERA_REGISTRATION_MIN_MAX_SHIFT_PX
   CAMERA_REGISTRATION_STABLE_CHECKS

2. Small perturbations below both displacement thresholds are ignored. They do
   not change camera_config.json, archive reference banks, or trigger a bake.

3. If the homography passes strict geometry validation, the four corridor
   polygons are transformed directly. The manually authored shape is preserved;
   automatic image-based ROI fitting is NOT run for this ordinary movement.

4. Image-based ROI regeneration remains available only when:
   - the operator explicitly presses G, or
   - the homography is high-confidence but its transformed ROI geometry fails
     strict validation and the clipped-guide fallback is accepted.

5. M manual vertex editing and S save/bake behaviour are retained. A significant
   accepted camera movement still needs a fresh reference bake because the camera
   coordinates have changed.

Files
-----
camera_difference_quadrants_adaptive_v5_3_15_camera_motion_manual_roi_preservation.py
auto_roi_geometry.py
test_camera_motion_policy_v5_3_15.py

Install
-------
Keep all three Python files beside densitycontrol.py and esp32_sender.py in the
V5 project directory. Back up your existing script first.

Compile and test:
  python3 -m py_compile camera_difference_quadrants_adaptive_v5_3_15_camera_motion_manual_roi_preservation.py auto_roi_geometry.py test_camera_motion_policy_v5_3_15.py
  python3 test_camera_motion_policy_v5_3_15.py

Run:
  AUTO_REFRESH_ENABLED=0 ROAD_BAKE_WORKERS=4 python3 camera_difference_quadrants_adaptive_v5_3_15_camera_motion_manual_roi_preservation.py

Tuning
------
The defaults are intentionally less sensitive than V5.3.14. If a genuine small
camera move is not detected, lower the median threshold gradually (e.g. 5.0 px),
not all thresholds at once. To disable automatic movement recovery temporarily:
  CAMERA_REGISTRATION_ENABLED=0

Important
---------
This does not mean no ROI changes ever occur. A significant, well-supported
camera movement still transforms the manually defined corridor corners and
rebuilds all road references. Use G for deliberate image-based geometry
regeneration; use M for precise manual vertex placement. Small vibration or
sub-pixel/low-pixel perturbations are deliberately ignored.
