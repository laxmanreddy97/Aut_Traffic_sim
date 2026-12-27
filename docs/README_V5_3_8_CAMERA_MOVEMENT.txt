V5.3.8 — CAMERA MOVEMENT DETECTION AND ROI RECOVERY
==================================================

Baseline
--------
This build is based on the working V5.3.7.1 parallel-baking script. It preserves
parallel fresh-median baking, density and lighting triggers, reference-bank logic,
manual B-key baking, and ESP32 signal control.

What is new
-----------
1. A persistent full-frame registration anchor is stored at:
   output_difference/camera_registration.npz

2. ORB feature descriptors are computed from the anchor frame. Every
   CAMERA_REGISTRATION_INTERVAL_SECONDS, the current frame is matched to the
   anchor using Hamming distance and a ratio test.

3. A RANSAC homography estimates the mapping from anchor-image coordinates to
   current-image coordinates. The estimate is accepted only when it has enough
   matches/inliers, a sufficient inlier ratio, low median reprojection error,
   plausible transformed polygon sizes, and a consistent movement estimate over
   multiple checks.

4. When camera movement is confirmed:
   - The program requests ALL_RED from the ESP32.
   - It transforms the four existing road polygons into the current frame.
   - It validates all four transformed polygons.
   - It saves the updated road polygons to camera_config.json.
   - The previous camera_config.json is backed up as camera_config.json.bak.
   - Old-coordinate references are cleared from live memory and archived under
     output_difference/camera_movement_reference_backups/<timestamp>/. They are
     NOT warped or blended into the new ROI coordinate system.
   - The live road_references directory is cleared so an interrupted re-bake
     cannot accidentally reload old-coordinate references.
   - A new master-sentinel mask and current-view baseline are created.
   - The program starts a single parallel fresh-median re-bake for all four roads.
   - Traffic processing resumes after the four new references have been written,
     verified, and installed in the live reference dictionary.

5. The registration anchor is then updated to the new view and transformed ROIs,
   so later small movements are estimated relative to the latest accepted view.

Installation
------------
1. Stop the running traffic script.
2. Copy camera_difference_quadrants_adaptive_v5_3_8_camera_movement.py into the
   same directory as densitycontrol.py and esp32_sender.py.
3. Keep the existing output_difference/camera_config.json and road_references
   folder. Do not delete the current references for this upgrade.
4. Compile:

   python3 -m py_compile camera_difference_quadrants_adaptive_v5_3_8_camera_movement.py

5. Run:

   AUTO_REFRESH_ENABLED=0 ROAD_BAKE_WORKERS=4 \
   python3 camera_difference_quadrants_adaptive_v5_3_8_camera_movement.py

   AUTO_REFRESH_ENABLED=0 disables periodic full refreshes only. Camera movement
   detection remains enabled.

First startup
-------------
If output_difference/camera_registration.npz does not exist, the script captures
an anchor from the current camera view and current camera_config.json polygons.
Keep the camera stationary during this initial anchor creation.

On subsequent runs, the saved anchor is loaded only if its stored polygons match
camera_config.json. If you manually recalibrate the polygons with the calibration
utility, the mismatch causes the script to create a new anchor from the current
camera view. This avoids transforming manually edited ROIs from an obsolete base.

Detection settings
------------------
Defaults are intentionally conservative:
- Check interval: 1.0 second
- ORB features: 1400
- Minimum good matches: 24
- Minimum RANSAC inliers: 18
- Minimum inlier ratio: 0.35
- Maximum median reprojection error: 2.5 px
- Minimum median ROI vertex displacement: 3 px
- Minimum maximum vertex displacement: 6 px
- Consistent detections required: 3

Optional environment overrides:

CAMERA_REGISTRATION_ENABLED=0                 # disable movement detection
CAMERA_REGISTRATION_INTERVAL_SECONDS=2.0      # lower CPU load
CAMERA_REGISTRATION_FEATURES=1800             # more features in textured scenes
CAMERA_REGISTRATION_MIN_ROI_SHIFT_PX=2.5      # detect smaller movements
CAMERA_REGISTRATION_STABLE_CHECKS=3

Limitations and safety
----------------------
- ORB needs stable visual texture in the camera view. If the terminal reports
  LOW ANCHOR FEATURES, LOW MATCHES, or LOW CONFIDENCE, the program refuses to
  change the ROIs. In that case, use more textured fixed landmarks or add four
  ArUco markers around the intersection as a later, more reliable fallback.
- A single homography is appropriate when most of the scene is approximately
  planar, as expected for a miniature intersection board. Large camera
  translations with strong parallax, severe occlusion, or a view that no longer
  overlaps the anchor cannot be safely recovered by this method.
- A camera movement triggers a complete four-road fresh-median re-bake because
  the old reference crops belong to the previous image coordinates. During
  recalibration and baking the program holds the signals at ALL_RED and does not
  process traffic using misaligned ROIs.
- Moving vehicles should be expected during normal operation. RANSAC rejects
  inconsistent feature matches, but the first implementation should be tested
  with small deliberate camera shifts before relying on larger repositioning.

Expected log messages
---------------------
Initial anchor:
  [CAMERA] Created initial registration anchor: .../camera_registration.npz
  [CAMERA] Registration anchor ready: ... ORB features.

While stable:
  [CAMERA-MON] status=LOCKED | keypoints=... matches=... inliers=...

Movement candidate:
  [CAMERA-MON] movement candidate | roi_shift=... | inliers=... | consistent=1/3

Accepted and recalibrated:
  [CAMERA] CONFIRMED VIEW MOVEMENT: ...
  [CAMERA] Updated four ROIs and camera_config.json.
  [CAMERA] PARALLEL RELEARN STARTED for all four roads ...
  [BG] ACTIVE reference bank installed: approach_1 ...
  ... approach_2, approach_3, approach_4 ...

Offline test
------------
Run:

  python3 test_camera_movement_registration.py

The test uses a synthetic textured image and a known perspective transform. It
checks that an unchanged view is ignored, a moved view is detected after three
consistent estimates, all four polygons transform into valid geometry, and the
new config/anchor persist and reload. It does not replace validation on the
actual Raspberry Pi camera.
