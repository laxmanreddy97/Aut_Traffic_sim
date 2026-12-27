V5.3.9 — ROAD-PLANE CAMERA REGISTRATION + INBOUND-LANE ROIs
==========================================================

This build is based on the working V5.3.8.1 camera-movement/parallel-baking script.
It keeps the fresh-median reference baking and parallel worker pipeline.

WHAT CHANGED
------------

1) More reliable camera movement registration

- ORB anchor features are now detected only inside the four FULL ROAD CORRIDORS
  from camera_config.json, rather than across the entire image.
- A central exclusion circle (default radius 42 px at 640x480) removes the
  junction's raised wires/breadboard from homography feature extraction.
- The RANSAC inliers must be supported by at least two different road corridors,
  with at least three inliers per supported road. This helps prevent a transform
  dominated by a single road or a raised object.
- The tracker still uses the full corridor polygons for the perspective
  transform. It does not use the narrower traffic lane masks to estimate camera
  movement.

This is still a planar homography method. It is appropriate for the flat road
surface of the miniature intersection. Large camera moves that introduce strong
parallax from raised objects may still require physical ArUco markers on the road
plane for reliable registration.

2) Occupancy now uses only the inbound half of each road

- camera_config.json -> roads remains the FULL road corridor polygon for each
  approach. Calibrate those polygons around the whole road using four corners.
- At runtime, V5.3.9 derives an inbound lane polygon from each corridor.
- The default traffic convention is LEFT-HAND TRAFFIC: "left" means the driver's
  left when travelling from the outside end of the road toward the central
  junction. This is the default for India.
- The lane divider is moved 3% into the selected inbound half by default. This
  leaves a narrow safety gap at the centre divider so the outbound half is not
  included in occupancy.
- On the preview, the full corridor is outlined in grey; the inbound occupancy
  lane is highlighted in cyan. Only the cyan region contributes to density.
- The same lane-side rule is re-applied after each camera movement. The script
  transforms full corridors first, then derives the inbound lane masks again.

The current automatic lane-split implementation expects a convex four-corner
road corridor. If your camera_config polygons have many points or are not convex,
the script will stop with a clear validation error rather than guess the split.
Redraw that road as four outer road-edge corners if needed.

3) Reference banks are tied to the exact ROI mask

- Each newly saved road NPZ now includes roi_mask_hash.
- At startup, a reference bank with no mask hash, or with a different hash, is
  rejected and rebuilt. This prevents a bank from the old full-road ROI or the
  wrong inbound half from being silently reused.
- Existing old-coordinate banks are not used to blend into the new lane reference.
- Missing/incompatible ROI references bootstrap automatically, even if
  AUTO_REFRESH_ENABLED=0. That setting disables periodic maintenance refreshes,
  not required initial ROI learning.

CONFIGURATION
-------------

The default is left-hand traffic on all four approaches. You can override each
approach in output_difference/camera_config.json by adding or editing:

{
  "traffic_lane_roi": {
    "enabled": true,
    "divider_gap_fraction": 0.03,
    "inbound_side_by_road": {
      "approach_1": "left",
      "approach_2": "left",
      "approach_3": "left",
      "approach_4": "left"
    },
    "side_reference": "left/right from the perspective of a driver travelling toward the central junction"
  }
}

Change an individual approach from "left" to "right" if the highlighted cyan
ROI appears on the outbound half for that approach. The side is relative to the
vehicle travelling toward the junction, not the left/right of the displayed
screen.

To temporarily use full corridor ROIs for comparison, set:

    INBOUND_LANE_ROI_ENABLED=0

An explicit INBOUND_LANE_ROI_ENABLED environment variable overrides the saved
"enabled" setting in camera_config.json.

INSTALLATION / TEST
-------------------

1. Stop the previous camera script.
2. Copy camera_difference_quadrants_adaptive_v5_3_9_directional_roi_recovery.py
   into the existing traffic project directory. Keep densitycontrol.py and
   esp32_sender.py in that project as before.
3. Run the syntax check:

    python3 -m py_compile camera_difference_quadrants_adaptive_v5_3_9_directional_roi_recovery.py

4. Start the test run:

    AUTO_REFRESH_ENABLED=0 ROAD_BAKE_WORKERS=4 python3 camera_difference_quadrants_adaptive_v5_3_9_directional_roi_recovery.py

The first start may reject the previous full-road reference banks because they
were baked using a different ROI mask. It will bootstrap the four inbound ROI
banks using the current camera view. Keep the miniature roads clear during this
first bake, especially if objects can remain stationary across most samples.

5. Inspect the camera preview:
- Grey outline = complete road corridor used for camera registration.
- Cyan outline/fill = inbound half-lane used for occupancy.
- Verify that cyan is on the side where vehicles move TOWARD the junction.
- If an approach is wrong, edit its left/right value in traffic_lane_roi and
  restart. Its ROI mask hash will force that road reference to be rebuilt.

6. Test camera movement with a small rotation/translation. The terminal should
   report road-plane inlier counts, for example:

    [CAMERA-MON] ... road_inliers={'approach_1': ..., ...}

Only a successful camera registration should update camera_config.json and
re-bake all four lane references. If feature support is weak or the homography is
not consistent, the old ROIs are retained.

VALIDATION PERFORMED
--------------------

Offline tests passed for:
- unchanged view does not trigger recalibration;
- brightness-only change does not trigger camera movement;
- moderate translation/rotation/perspective transform is accepted;
- homography inliers are restricted to road-corridor anchor features and are
  distributed across multiple approaches;
- four inbound lane polygons are derived, convex, and approximately half the
  area of the full road corridor;
- per-road left/right overrides select opposite halves;
- old reference banks without roi_mask_hash are rejected;
- a different lane mask cannot reuse a prior bank even when the crop dimensions
  happen to match;
- Python compilation succeeds.

The physical camera still needs to be tested. The most important visual check is
that the cyan inbound lane ROI stays on the correct road half after camera
recovery. If the ORB registration still warps, the next reliability step should
be four ArUco markers placed on the flat road/table plane around the intersection.
