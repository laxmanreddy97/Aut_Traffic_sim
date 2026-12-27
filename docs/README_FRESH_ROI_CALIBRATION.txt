FRESH FOUR-ROAD ROI CALIBRATION
================================

Files
-----
calibrate_roads_fresh.py
    Standalone live-camera calibration utility. It NEVER loads, migrates, or
    reuses an existing camera_config.json. It always starts with four empty
    road corridors and default left-hand inbound lane settings.

test_calibrator_v5_3_10.py
    Offline test for geometry validation, inbound lane derivation, fresh JSON
    creation, and backing up/replacing an existing (even malformed) config
    without reading it.

Setup
-----
Install/use the same Python environment as the Pi traffic application, with
OpenCV, NumPy, and Picamera2 available.

Put both Python files in your V5 project folder, beside the main traffic script.
By default, the config is written to:
    <script folder>/output_difference/camera_config.json

To explicitly select a destination:
    python3 calibrate_roads_fresh.py --output-dir /home/traffic/traffic/V5/output_difference

Or:
    python3 calibrate_roads_fresh.py --config /home/traffic/traffic/V5/output_difference/camera_config.json

Controls
--------
1..4       Select approach
N          Next approach
E          Draw/redraw selected full-road corridor
Left click Add one of four OUTER road-edge corners
Right click / U undo a temporary corner
Enter      Accept the four-corner polygon
L / R      Choose driver's left/right inbound half
[ / ]      Decrease/increase divider safety gap
C          Clear all polygons in memory
S          Save a brand-new camera_config.json
Q / Esc    Quit without saving

Draw four points around the OUTER boundary of each entire two-way road corridor,
in boundary order (clockwise or counter-clockwise). The cyan overlay is the
selected inbound half-lane used for occupancy. Left/right is from the viewpoint
of a driver travelling toward the central junction.

The utility starts from a blank configuration every launch. If a file already
exists at the target, it is NOT read. On S, that file is copied byte-for-byte to
camera_config.json.bak and then replaced atomically with the fresh config.

After calibration
-----------------
1. Inspect all four cyan inbound regions carefully.
2. Save with S.
3. Run the V5.3.10 traffic script. It will detect missing/incompatible
   background-reference banks and automatically perform the initial fresh-median
   reference bake. This calibration utility saves ROI geometry; it does not
   itself create background-reference NPZ files.

Offline validation
------------------
Run:
    python3 -m py_compile calibrate_roads_fresh.py test_calibrator_v5_3_10.py
    python3 test_calibrator_v5_3_10.py

The test uses synthetic polygons and does not load the user's migrated ROI JSON.
