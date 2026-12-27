V5.3.13 — MANUAL ROI REGENERATION + MANUAL REFERENCE BAKING

This update is based on the working V5.3.12 auto-ROI reject-recovery script.
It adds an operator-triggered geometry refresh without changing the existing
automatic camera-movement recovery or reference reconstruction algorithm.

HOTKEYS (click/focus the OpenCV camera window first)
---------------------------------------------------
B  Start/stop a manual fresh reference bake for the CURRENT four ROIs.
   This does not change camera_config.json or ROI coordinates.
   It uses the proven fresh temporal-median reference method.

G  Manually regenerate all FOUR full-road corridor ROIs from the current live
   camera image, derive the inbound lanes, save camera_config.json, archive old
   ROI-coordinate reference banks, and start a parallel fresh reference bake.
   Existing corridor polygons are used only as search guides. They are NOT
   directly saved as the result. The image-based fitter must redetect all four
   roads and all lane geometry must pass validation first.

Q / ESC  Quit.

MANUAL G WORKFLOW
-----------------
1. Keep the camera in its current position and make sure road boundaries are
   visible. Ideally keep the miniature roads clear during the short capture.
2. Focus the camera preview window and press G once.
3. The program requests ALL_RED. If a reference-baking worker is currently
   collecting or reconstructing, the geometry request is queued and waits for
   that worker to finish.
4. The program captures seven frames and median-combines them.
5. The current full-road corridors are used as search guides. All four actual
   road corridors are refitted from current image pixels.
6. It derives all four inbound half-lanes and validates the complete geometry.
7. Only if all four corridors and lanes pass does it back up and update
   camera_config.json, archive the old ROI-specific reference banks, update the
   camera-registration/master state, and start the existing four-road parallel
   fresh-median bake.
8. If any road fails, the new config is NOT committed. The system remains
   ALL_RED; the previous config and road reference banks remain available.

IMPORTANT DIFFERENCE
--------------------
B = reference-only manual rebake using the current ROI geometry.
G = manual ROI geometry regeneration AND a subsequent all-road reference bake.

This is not a freehand corner editor. G re-fits road boundaries automatically
using the current polygons as rough guides. For a completely unrelated camera
view or severely corrupted guides, use the separate five-point initial
calibration utility (auto_roi_geometry.py), inspect its preview, save, then
start the main program.

INSTALLATION
------------
Copy these files into the same V5 project directory:
  camera_difference_quadrants_adaptive_v5_3_13_manual_roi_bake.py
  auto_roi_geometry.py                 (unchanged V5.3.12-compatible helper)
  densitycontrol.py                    (existing project file)
  esp32_sender.py                      (existing project file)

Compile:
  python3 -m py_compile camera_difference_quadrants_adaptive_v5_3_13_manual_roi_bake.py auto_roi_geometry.py

Run:
  AUTO_REFRESH_ENABLED=0 ROAD_BAKE_WORKERS=4 python3 camera_difference_quadrants_adaptive_v5_3_13_manual_roi_bake.py

No JSON deletion is required. G backs up camera_config.json to camera_config.json.bak
through the existing atomic save routine. Old road NPZ banks are copied to a
 timestamped camera_movement_reference_backups folder before being removed from
the live directory. New banks are installed only after validation.

VALIDATION
----------
The included offline regression test checks the G-key event builder, validation
of all four guides, immutable copies, rejection of invalid geometries, and the
presence of both B and G key paths. It does not substitute for testing the live
Picamera2 camera, segmentation quality, ESP32 network connection, or road ROI fit.
