V5.3.14 — MANUAL VERTEX ROI EDITOR + AUTOMATIC REFERENCE BAKING
==============================================================

This version corrects the meaning of "manual ROI baking": the operator places
vertices of the full-road ROI polygons directly on the live camera preview.
After all four corridors and inbound sides are validated, the system saves the
new camera_config.json and automatically fresh-bakes all four reference banks
in parallel.

IMPORTANT ROI MODEL
-------------------
The operator clicks FOUR vertices for each FULL ROAD CORRIDOR (one convex
quadrilateral per approach). The traffic-density ROI is then derived from that
corridor using the configured driver's-left/right inbound side and divider gap.
The full corridor remains the camera-registration geometry; the derived inbound
half-lane is used for occupancy. This preserves the V5.3.9+ two-layer ROI model.

HOTKEYS (click/focus the OpenCV camera preview first)
-----------------------------------------------------
M        Enter manual vertex ROI editor. Drafts are copied from current config.
1..4     Select approach_1..approach_4 (when not halfway through a point sequence).
E        Begin/redraw the selected road. Previous draft for that road is replaced.
LEFT     Add a vertex at the clicked image coordinate.
RIGHT    Undo the most recently clicked vertex (while drawing).
U        Undo the most recently clicked vertex (while drawing).
ENTER    Accept the four vertices for the selected road after convexity/area checks.
L / R    Set the selected approach's inbound half to driver's left or right.
[ / ]    Decrease/increase the divider safety gap by 0.005.
C        Clear all four draft corridors in memory. You must redraw all four.
S        Validate all four drafts, save config + backup, update live geometry,
         archive old ROI-dependent references, and start the parallel fresh bake.
Q/ESC   Cancel manual editing without saving any draft changes.

B        Existing function: reference-only fresh bake using current ROIs.
G        Existing function: automatic image-based ROI regeneration using current
         polygons as search guides, followed by reference baking.

MANUAL WORKFLOW
---------------
1. Stop using the preview for anything else and click the camera window to focus it.
2. Press M. Traffic outputs are requested to go ALL_RED while editing.
3. For each approach, press its number (1, 2, 3 or 4), then E.
4. Click the four OUTER road-corridor corners in order around the polygon
   (clockwise or counter-clockwise). Do not cross the edge order.
5. Press Enter to accept. If a point is wrong, right-click or U to remove the
   last point and click it again. Press E to redraw the selected corridor.
6. Press L or R for the correct inbound half for that road.
7. Repeat for all approaches. Use [ and ] to adjust the divider gap.
8. Inspect the cyan inbound-lane preview. Press S only when all four corridors
   and inbound regions are correct.
9. The system saves camera_config.json (backup: camera_config.json.bak), archives
   old reference banks, rebuilds the registration/master baseline and starts the
   four-road parallel fresh-median reference bake.

To replace all four corridors from scratch while the main script is running,
press C in the editor, then draw all four. C only clears the in-memory drafts;
it does not delete or modify the existing JSON until S is pressed.

SAFETY / VALIDATION
-------------------
- A manual corridor must contain exactly four vertices, lie inside the frame,
  be convex/non-self-intersecting, and have sufficient area.
- All four corridors and all four derived inbound lanes are validated before
  camera_config.json is changed.
- If validation fails, nothing is saved and the previous ROI geometry remains.
- On successful save, old ROI-specific reference banks are archived and all four
  references are rebuilt; old-coordinate references are not reused.
- The manual editor cannot be entered while a reference worker or camera
  recalibration is active. Wait for that operation to finish first.
- Keep roads clear during the reference bake. A vehicle that remains stationary
  during most samples can enter the temporal-median background.

FIRST-TIME SETUP NOTE
---------------------
The main runtime still requires a structurally valid camera_config.json to start,
because it needs initial polygons to create its camera and ROI geometry objects.
For a completely missing config, use the standalone fresh calibration utility
(calibrate_roads_fresh.py / auto_roi_geometry.py) to create the first config, then
use M in this runtime for precise manual vertex correction. This editor does not
silently invent placeholder roads.

INSTALLATION
------------
Place these files together in the V5 project directory:
  camera_difference_quadrants_adaptive_v5_3_14_manual_vertex_roi_bake.py
  auto_roi_geometry.py
  densitycontrol.py                 (existing project file)
  esp32_sender.py                   (existing project file)

Compile:
  python3 -m py_compile camera_difference_quadrants_adaptive_v5_3_14_manual_vertex_roi_bake.py auto_roi_geometry.py

Run:
  AUTO_REFRESH_ENABLED=0 ROAD_BAKE_WORKERS=4 python3 camera_difference_quadrants_adaptive_v5_3_14_manual_vertex_roi_bake.py

VALIDATION
----------
The included offline test verifies manual four-vertex event creation, inbound
lane derivation, rejection of invalid/non-convex geometry, and persistence of
manual lane-side settings with a backup. Syntax compilation also passes.
Live Picamera2 mouse-coordinate behaviour and ESP32 operation must be verified
on the Raspberry Pi.
