V5.3.10 Directional ROI Calibration Wizard
===========================================

Purpose
-------
This utility edits or creates output_difference/camera_config.json for the
V5.3.9/V5.3.10 directional-ROI traffic runtime. It stores FULL-ROAD corridor
quadrilaterals under `roads` and inbound driver-side choices under
`traffic_lane_roi`.

Important distinction
---------------------
`FORCE_INITIAL_BAKE=1` in the traffic runtime only rebuilds background-reference
banks for the ROI geometry already loaded from camera_config.json. It does not
detect, redraw, or reset road polygons.

The camera movement tracker only transforms existing polygons when its ORB +
RANSAC homography passes all geometry checks. A rejected transform leaves the
previous polygons unchanged. In the user's screenshot, the diagnostic said
`approach_2 would move outside the camera frame`, so that transform was not
accepted and the existing ROI configuration remained active.

How to use
----------
1. Stop the traffic runtime completely.
2. Put this calibration script in the SAME V5 directory as the main camera
   script. Both use a script-relative `output_difference` directory.
3. Run:

   python3 -m py_compile calibrate_roads_directional_v5_3_10.py
   python3 calibrate_roads_directional_v5_3_10.py

4. The camera preview opens and shows existing full-road corridors plus cyan
   inbound-lane polygons where all four corridors are valid.
5. To redraw only one incorrect approach:
   - Press 1, 2, 3, or 4 to select it.
   - Press E.
   - Click the four OUTER edges of the complete two-way road corridor in
     clockwise or counter-clockwise order.
   - Press Enter to accept the four corners.
6. To redraw ALL four roads without deleting the JSON:
   - Press C. This clears all four corridors in memory only. The disk JSON is
     untouched until S is pressed.
   - For approaches 1 to 4, select the approach, press E, click its four outer
     road-edge corners, and press Enter.
7. For each road, press L or R to select the driver's left/right inbound half.
   The meaning is from a driver's perspective travelling toward the junction.
   Adjust the divider gap with [ and ].
8. Wait until all four corridors are present and the cyan lane polygons appear.
   Check that the cyan region covers inbound traffic and excludes outbound
   traffic. Press S to save.
9. The tool writes the new config atomically and creates
   output_difference/camera_config.json.bak if a config already existed.
10. Exit the calibration tool, then run the traffic runtime. If the ROI masks
    changed, the runtime should reject incompatible banks and automatically
    fresh-bake the references.

Controls
--------
1..4        Select approach
N           Next approach
L / R       Set driver's left/right inbound side
[ / ]       Decrease/increase lane divider gap
E           Draw/redraw selected full-road corridor
C           Clear all corridors in memory (does not delete disk JSON)
Left click  Add corner while editing
Right click / U  Undo last temporary corner
Enter       Accept exactly four valid corners
Esc         Cancel current edit
S           Save config (makes .bak when overwriting)
Q           Quit without saving

If camera_config.json is absent
-------------------------------
The calibration tool opens in blank mode. Draw all four corridors and save.
The traffic runtime itself still requires a valid camera_config.json; it cannot
infer road locations from a reference-baking command alone. Automatic road
segmentation/discovery is a separate feature and is not implemented by this
calibration wizard.

After calibration: fresh initial reference bake
------------------------------------------------
Only after saving valid new road corridors, run (from the same V5 folder):

   FORCE_INITIAL_BAKE=1 AUTO_REFRESH_ENABLED=0 ROAD_BAKE_WORKERS=4 \
   python3 camera_difference_quadrants_adaptive_v5_3_10_initial_auto_baking.py

This backs up old road-reference banks and captures fresh references for the
newly configured inbound ROIs. It does not alter camera_config.json.

Offline checks
--------------
The script was syntax-compiled. A local test verified blank-config startup,
validation of four corridors, directional lane derivation, saving, and backup
creation. Picamera2/window interaction and the real camera view still need
validation on the Raspberry Pi.
