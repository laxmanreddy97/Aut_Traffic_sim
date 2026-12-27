V5.3.11 — GUIDED AUTOMATIC ROI GEOMETRY + LIVE CAMERA-MOVEMENT RE-FIT
=====================================================================

Files
-----
auto_roi_geometry.py
    Shared geometry module and standalone fresh-calibration wizard. It does
    not read or migrate an existing camera_config.json.

camera_difference_quadrants_adaptive_v5_3_11_auto_roi_regeneration.py
    V5.3.10 main traffic script with automatic road-pixel ROI regeneration
    after a confirmed camera movement. It imports auto_roi_geometry.py from
    the same directory.

test_auto_roi_geometry.py
    Offline synthetic tests for initial geometry generation, lane derivation,
    JSON replacement/backup, old-bank archiving, and runtime-style re-fitting.

auto_roi_geometry_synthetic_preview.png
    Synthetic four-arm algorithm preview; not a live-camera result.

Other project files
-------------------
Keep your existing densitycontrol.py and esp32_sender.py in the same V5 folder.
They are not duplicated in this package.

PART A — FRESH INITIAL ROI GEOMETRY
-----------------------------------
The utility starts from a blank geometry and does NOT read previous ROI JSON.
It asks for five points, not sixteen polygon corners:

  1. approximate centre of the four-way junction
  2. one clear asphalt seed point on approach_1
  3. one clear asphalt seed point on approach_2
  4. one clear asphalt seed point on approach_3
  5. one clear asphalt seed point on approach_4

The program uses a robust Lab colour model around each seed, restricted to a
wedge extending outward from the junction. It selects the road-coloured
component, measures lateral boundaries in longitudinal bins, fits robust edge
lines, and creates a convex full-road quadrilateral. It then derives the inbound
half-lane masks for the preview and config.

The `G` action captures seven frames and takes their temporal median before
segmentation. This helps suppress moving traffic and frame noise.

Utility controls
----------------
J       Arm a click to set the junction centre
1..4    Select approach and arm one click to set its asphalt seed
G       Generate all four corridor polygons
L / R   Select driver's left/right inbound half for selected road
[ / ]   Decrease/increase divider safety gap
M       Toggle the selected road's segmentation component overlay
X       Clear generated polygons (retain points and regenerate)
S       Save a fresh camera_config.json
Q/ESC   Exit without saving pending work

The coloured outlines are full road corridors. Cyan polygons are the inbound
half-lanes used for occupancy. The inbound side is driver's left/right while
travelling from the outer road end toward the central junction.

PART B — SAVE + AUTOMATIC INITIAL REFERENCE BAKE
------------------------------------------------
When S is pressed:
- A fresh camera_config.json is written atomically.
- Any prior config is copied to camera_config.json.backup_<timestamp>.
- Existing approach_*.npz banks are backed up and removed from the live
  road_references directory.
- Existing master_reference.npz and camera_registration.npz are also backed
  up and removed from the live directory.

Backups are retained under:

  output_difference/auto_roi_previous_state/<timestamp>/

This deliberately makes the main script see four missing/incompatible ROI
banks. Its initial-bootstrap path then takes one shared camera sample window
and builds the new inbound ROI references using parallel fresh-median workers.

PART C — LIVE CAMERA MOVEMENT RECOVERY
--------------------------------------
When the ORB/RANSAC camera movement tracker confirms a viewpoint change:
1. The main script requests ALL_RED.
2. It waits for any current reference batch to finish.
3. It takes seven camera frames and uses a temporal median.
4. The homography-transformed road corridors are used as rough location guides.
5. For each road, automatic_refit_corridors estimates the junction centre,
   tries several seed positions along the transformed corridor, segments the
   current road surface, and refits the two road boundaries.
6. Each generated corridor is checked for convexity, road-width/area bounds,
   and overlap with the transformed guide corridor.
7. All four must pass. If one fails, the main script does NOT apply a partial
   ROI update; it remains ALL_RED and reports the failed road.
8. On success, it writes camera_config.json, archives old-coordinate banks,
   rebuilds lane geometry, resets the master/registration anchors and performs
   a parallel fresh-median bake for all four roads.

INSTALLATION
------------
Copy all three Python files into:

  /home/traffic/traffic/V5/

Keep densitycontrol.py and esp32_sender.py there as before.

Run offline tests:

  python3 -m py_compile auto_roi_geometry.py \
      camera_difference_quadrants_adaptive_v5_3_11_auto_roi_regeneration.py \
      test_auto_roi_geometry.py
  python3 test_auto_roi_geometry.py

Run fresh initial geometry setup:

  python3 auto_roi_geometry.py \
      --output-dir /home/traffic/traffic/V5/output_difference

After inspecting all four coloured corridors and cyan inbound lanes, press S,
then Q to exit the utility.

Run the main traffic system:

  AUTO_REFRESH_ENABLED=0 ROAD_BAKE_WORKERS=4 \
      python3 camera_difference_quadrants_adaptive_v5_3_11_auto_roi_regeneration.py

AUTO_REFRESH_ENABLED=0 disables periodic maintenance refresh only. The
mandatory initial bootstrap and camera-movement re-fit/rebake remain enabled.

TUNING
------
If segmentation is fragmented by road-surface lighting/texture, try a slightly
larger threshold:

  python3 auto_roi_geometry.py --output-dir /home/traffic/traffic/V5/output_difference \
      --lab-distance 3.5 --wedge-angle 27

If surrounding areas of similar colour are included, reduce --lab-distance or
--wedge-angle in small steps. The preview must be inspected before saving.

LIMITATIONS / SAFETY
--------------------
- Initial setup is guided automatic geometry generation, not zero-click. It
  requires the junction centre and one clear road-surface seed per approach.
- The algorithm assumes road surface appearance is sufficiently distinguishable
  from the surroundings within each directional wedge.
- Seeds should avoid white lane markings, vehicles, wires, strong shadow edges,
  and non-road objects. The seven-frame median helps with moving objects but
  cannot guarantee removal of stationary obstructions.
- Runtime camera movement recovery uses the transformed ROIs only as guides;
  current-image segmentation must independently refit all four corridors.
- If any road cannot be confidently refitted, the system stays ALL_RED rather
  than using a partial or obviously distorted ROI update.
- Validation so far is synthetic/offline. Physical Raspberry Pi camera testing
  is required to tune Lab distance, wedge width, and overlap/area gates.
