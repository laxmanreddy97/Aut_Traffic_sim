V5.3.12 — AUTO ROI REGENERATION WHEN HOMOGRAPHY CORNERS ARE REJECTED
===================================================================

Purpose
-------
This update closes a gap in V5.3.11. Previously, ORB/RANSAC could estimate a
high-confidence camera movement, but the runtime would discard it if one of the
transformed road polygons extended outside the frame or failed geometric
validation. The system then kept the old ROI coordinates and did not call the
automatic road-geometry fitter.

V5.3.12 adds a guarded fallback:

1. ORB + RANSAC must first pass all normal confidence gates: enough matches and
   inliers, required inlier ratio, low median reprojection error, and feature
   support across multiple road corridors.
2. If the homography is reliable but strict transformed-ROI validation fails,
   the tracker clips the transformed corridors to the visible frame solely to
   create approximate search guides.
3. The clipped guides must remain within a configurable overshoot limit and
   retain sufficient visible area.
4. The recovery estimate must be consistent over the configured number of
   checks (default: 2).
5. Traffic outputs are requested ALL_RED.
6. Seven current camera frames are median-combined. The image-based road fitter
   regenerates all four road corridors from current road pixels; the clipped
   guide polygons are never saved as final ROI geometry.
7. All four regenerated corridors and inbound lanes must validate. If any arm
   fails, the new config is not applied and the runtime remains ALL_RED.
8. On success, camera_config.json is backed up, the new geometry is saved, old
   coordinate-dependent reference banks are archived, the registration anchor
   is reset, and all four road references are freshly baked in parallel.

Important safety boundary
-------------------------
This fallback is used only when image registration itself is high-confidence
but the projected ROI geometry is rejected. If ORB matching, RANSAC, road
support, or reprojection checks are weak, there is no trustworthy spatial guide
for the road segmenter. In that case the system deliberately does NOT invent a
new camera_config.json. Use the guided five-click auto_roi_geometry.py utility
or add ArUco anchors if the camera has moved so far that registration is
unreliable.

Files
-----
camera_difference_quadrants_adaptive_v5_3_12_auto_roi_reject_recovery.py
    Replace the V5.3.11 main script with this version.

auto_roi_geometry.py
    Updated helper. Keep this file beside the main script. The helper still
    contains the initial five-click geometry generator and accepts relaxed
    guide-only checks for rejected-homography recovery.

test_v5_3_12_auto_roi_reject_recovery.py
    Offline test for clipping guides and image-based refitting.

test_v5_3_12_tracker_fallback_integration.py
    Offline integration test for the tracker emitting a recovery event after
    repeated high-confidence geometry rejection.

test_auto_roi_geometry.py
    Existing synthetic initial-generation and runtime-refit tests.

Installation
------------
1. Stop the running V5 traffic script.
2. Copy the V5.3.12 main script and updated auto_roi_geometry.py into the same
   V5 project directory. Keep densitycontrol.py and esp32_sender.py unchanged.
3. Keep your existing output_difference/camera_config.json and current backups.
4. Compile and run the offline tests:

   python3 -m py_compile camera_difference_quadrants_adaptive_v5_3_12_auto_roi_reject_recovery.py auto_roi_geometry.py
   python3 test_v5_3_12_auto_roi_reject_recovery.py
   python3 test_v5_3_12_tracker_fallback_integration.py
   python3 test_auto_roi_geometry.py

5. Start the main script:

   AUTO_REFRESH_ENABLED=0 ROAD_BAKE_WORKERS=4 python3 camera_difference_quadrants_adaptive_v5_3_12_auto_roi_reject_recovery.py

   AUTO_REFRESH_ENABLED=0 disables scheduled periodic refreshes only. Camera
   movement recovery and its rejected-geometry auto-ROI fallback remain enabled.

Tuning
------
CAMERA_AUTO_ROI_ON_GEOMETRY_REJECT=1       Enable fallback (default).
CAMERA_AUTO_ROI_MAX_GUIDE_OVERSHOOT_PX=120 Maximum projected corner overshoot
                                           allowed for guide construction.
CAMERA_AUTO_ROI_MIN_GUIDE_AREA_PX=700      Minimum visible guide area.

Example:
   CAMERA_AUTO_ROI_MAX_GUIDE_OVERSHOOT_PX=160 AUTO_REFRESH_ENABLED=0 ROAD_BAKE_WORKERS=4 python3 camera_difference_quadrants_adaptive_v5_3_12_auto_roi_reject_recovery.py

Do not increase the overshoot threshold aggressively. Extremely large camera
movements should use guided recalibration instead of extrapolating old ROIs.

Expected log sequence
--------------------
[CAMERA-MON] strict ROI transform rejected; AUTO-ROI recovery candidate ...
[CAMERA] Geometry-reject fallback confirmed ...
[CAMERA] Starting automatic image-based ROI regeneration ...
[AUTO-ROI] approach_1: corridor regenerated from current road pixels ...
...
[SAVE] Previous camera_config.json backed up ...
[CAMERA] PARALLEL RELEARN STARTED for all four roads ...
[BG] ACTIVE reference bank installed ...

Validation performed here
-------------------------
- Python syntax compilation passed.
- Synthetic strict-transform rejection produced clipped guide polygons.
- Over-large overshoot was refused.
- Image-based refitting regenerated all four synthetic corridors from current
  image pixels.
- Tracker integration test produced the auto-ROI fallback event after two
  consistent high-confidence estimates.
- Existing initial geometry and camera-shift refit tests passed.

Hardware validation on the Raspberry Pi camera remains necessary.
