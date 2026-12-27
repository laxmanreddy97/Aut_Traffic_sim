V5.3.8.1 — TOLERANT CAMERA MOVEMENT / ROI RECOVERY
==================================================

Baseline
--------
Built from the working V5.3.8 camera-movement script. It preserves the
parallel fresh-median baking, manual B-key baking, density/lighting triggers,
reference-bank behaviour, ROI migration flow, and ESP32 integration.

Why this update
---------------
The first camera-registration profile rejected movement too easily. V5.3.8.1
widens the matching and geometry acceptance windows while retaining repeated
RANSAC estimates and polygon validation.

Changes
-------
- ORB feature count: 1400 -> 2200.
- Minimum good matches: 24 -> 16.
- Minimum RANSAC inliers: 18 -> 12.
- Minimum inlier ratio: 0.35 -> 0.25.
- RANSAC reprojection threshold: 3.0 -> 4.0 pixels.
- Maximum median reprojection error: 2.5 -> 3.5 pixels.
- Movement sensitivity: median ROI shift 3.0 -> 1.5 pixels; max vertex shift
  6.0 -> 3.5 pixels.
- Consistency tolerance: 2.5 -> 4.0 pixels.
- Consistent detections: 3 -> 2.
- Frame margin: 12 -> 35 pixels. Polygons are clipped to the frame after
  transform; the visible clipped area must remain at least 30% of the projected
  area and at least 100 pixels.
- Acceptable projected polygon area ratio widened from [0.55, 1.80] to
  [0.35, 2.20].
- CLAHE local-contrast normalization is applied before ORB detection and
  description to reduce sensitivity to moderate lighting changes.
- Rejection messages now identify the failed confidence gate, and startup logs
  print the active registration profile.

Default thresholds
------------------
CAMERA_REGISTRATION_FEATURES=2200
CAMERA_REGISTRATION_MIN_MATCHES=16
CAMERA_REGISTRATION_MIN_INLIERS=12
CAMERA_REGISTRATION_MIN_INLIER_RATIO=0.25
CAMERA_REGISTRATION_RANSAC_REPROJECTION_PX=4.0
CAMERA_REGISTRATION_MAX_MEDIAN_REPROJECTION_PX=3.5
CAMERA_REGISTRATION_MIN_ROI_SHIFT_PX=1.5
CAMERA_REGISTRATION_MIN_MAX_SHIFT_PX=3.5
CAMERA_REGISTRATION_CONSISTENCY_PX=4.0
CAMERA_REGISTRATION_STABLE_CHECKS=2
CAMERA_REGISTRATION_FRAME_MARGIN_PX=35
CAMERA_REGISTRATION_MIN_AREA_RATIO=0.35
CAMERA_REGISTRATION_MAX_AREA_RATIO=2.20
CAMERA_REGISTRATION_MATCH_RATIO=0.82
CAMERA_REGISTRATION_CLAHE_ENABLED=1

Installation
------------
1. Stop the previous traffic script.
2. Copy camera_difference_quadrants_adaptive_v5_3_8_1_camera_movement_tolerant.py
   into the same directory as densitycontrol.py and esp32_sender.py.
3. Keep output_difference/camera_config.json, camera_registration.npz and the
   existing road_references folder. Do not delete them for this upgrade.
4. Compile:

   python3 -m py_compile camera_difference_quadrants_adaptive_v5_3_8_1_camera_movement_tolerant.py

5. Run:

   AUTO_REFRESH_ENABLED=0 ROAD_BAKE_WORKERS=4 \
   python3 camera_difference_quadrants_adaptive_v5_3_8_1_camera_movement_tolerant.py

Diagnostics
-----------
At startup, the script prints the active thresholds in [CAMERA] Recovery profile.
Every five seconds, [CAMERA-MON] prints keypoints, good matches, RANSAC inliers,
inlier ratio, reprojection error and estimated ROI movement.

Common rejection statuses:
- LOW ANCHOR FEATURES: the saved baseline has too little texture for ORB.
- LOW CURRENT FEATURES: current image has too few detectable keypoints.
- LOW MATCHES: ORB descriptors are not finding enough reliable correspondences.
- LOW CONFIDENCE: RANSAC inlier count/ratio or reprojection error did not pass.
- REJECTED: <road> ...: a transformed road polygon failed geometry or frame checks.

Optional tuning (only change one setting at a time)
---------------------------------------------------
If logs show LOW MATCHES, try:
  CAMERA_REGISTRATION_MATCH_RATIO=0.85
  CAMERA_REGISTRATION_MIN_MATCHES=12

If logs show LOW CONFIDENCE due to inlier count/ratio, try:
  CAMERA_REGISTRATION_MIN_INLIERS=9
  CAMERA_REGISTRATION_MIN_INLIER_RATIO=0.20

If a valid view movement is found but a polygon is rejected for frame bounds:
  CAMERA_REGISTRATION_FRAME_MARGIN_PX=50

Do not use very low confidence thresholds for normal unattended operation.
Keep the repeated-consistency check enabled. If the scene contains moving objects,
markers or fixed textured landmarks around the intersection will improve reliability.

Validation performed
--------------------
- Python syntax compilation passed.
- Existing synthetic camera registration regression test passed.
- Synthetic brightness-only change was not classified as camera movement.
- Moderate translation + rotation + perspective transform was accepted, and all
  four transformed polygons passed geometry validation.

These are offline tests, not a substitute for testing on the physical Raspberry
Pi camera. Homography is appropriate when the scene is mostly planar. Large
translations with parallax or lost overlap with the registration anchor can
still be rejected intentionally.
