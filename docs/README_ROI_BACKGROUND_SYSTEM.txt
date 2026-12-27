ROI-BASED TEMPORAL BACKGROUND RECONSTRUCTION — ROLLING V4.2
=========================================================

WHAT CHANGED
------------
- One compact background model is stored per calibrated road approach.
- Traffic-light state-specific references are not used; the dimmed LEDs are
  assumed to have negligible influence on the camera image.
- A full-frame master reference is also retained at
  output_difference/master_reference.npz. It includes the road and non-road
  portions of the camera view, but only pixels outside the four road polygons
  are used as an illumination sentinel.
- The sentinel checks for broad, persistent changes outside the road ROIs.
  It uses median brightness shift, changed-pixel ratio and spatial tile voting
  to distinguish a large lighting change from a small moving object.
- A sustained event triggers an emergency background refresh. If a scheduled
  refresh is already collecting, its sample window is discarded and restarted
  so it does not mix pre-change and post-change lighting conditions.
- The master reference and four road references are reconstructed from the
  same rolling sample window. The master is updated only on stable, unmasked
  pixels; the road references are updated using foreground-filtered ROI samples.
- The old active references remain in use until all four road candidates and
  the master sentinel candidate pass validation. The new set is then committed.
- After a successful commit, obsolete full-frame reference PNGs, older offline
  sample-session folders, and stale NPZ temp/backup files are removed.
- Video recording is disabled by default to protect Raspberry Pi FPS.

FILES
-----
calibrate_roads_clean.py
    Road-polygon editor. Saves output_difference/camera_config.json. It does
    not switch traffic LEDs or collect signal-state-specific references.

camera_difference_quadrants_adaptive.py
    Main camera runtime. Loads one NPZ reference per road, monitors unmasked
    pixels using the full-frame master reference, and automatically starts
    emergency or scheduled reference reconstruction.

reconstruct_road_references.py
    Optional offline/manual reconstruction utility for an existing saved
    reference_samples session. It is no longer required for normal automatic
    refresh operation.

esp32_sender.py
    Non-blocking signal sender with the approach_1/approach_2 LED mapping swap.

densitycontrol.py
    Existing traffic-signal decision controller; keep your current working copy.

INSTALL
-------
1. Back up your current scripts.
2. Copy the updated camera_difference_quadrants_adaptive.py,
   calibrate_roads_clean.py and esp32_sender.py into the project directory
   beside densitycontrol.py.
3. Keep output_difference/camera_config.json. Recalibrate only if road
   polygons have changed.
4. Run:
       python3 camera_difference_quadrants_adaptive.py
5. On the first run without a master reference, the camera captures 20 startup
   frames and creates output_difference/master_reference.npz. This takes only
   a short time and does not require empty roads because the sentinel evaluates
   only pixels outside the road polygons.
6. If ROI references do not exist, the script starts the first road-reference
   collection after a short delay. If references already exist, it warms up and
   then begins scheduled refreshes.
7. No separate reconstruction command is needed for automatic refresh.

MASTER ILLUMINATION SENTINEL
----------------------------
- The master image is full-frame, but road occupancy is NEVER computed from it.
- The sentinel evaluates only the complement of the union of the four road masks.
- It checks at most twice per second to limit Pi CPU load.
- A global shift is flagged when the median intensity shift reaches about 8
  grayscale levels and at least 55% of eligible image tiles show the shift.
- A spatially non-uniform change can also trigger when at least 18% of sentinel
  pixels and 25% of eligible tiles show a sufficiently large residual change.
- A trigger must persist for 1.2 seconds before an emergency refresh starts.
- After a trigger, the sentinel waits for the replacement master reference (or
  a failed-refresh cooldown) instead of repeatedly restarting collection.
- The emergency trigger has a 3-minute cooldown to avoid repeated rebakes.

These are starting thresholds. They should be tuned against the actual camera
view: broad shadows or persistent changes in the surrounding scene may also
trigger a refresh. Small isolated moving objects should not normally satisfy
both the pixel-area and tile-distribution checks.

AUTOMATIC REFRESH DEFAULTS
--------------------------
AUTO_REFRESH_ENABLED = True
AUTO_REFRESH_INTERVAL_SECONDS = 600  (10 minutes after each successful refresh)
AUTO_REFRESH_INITIAL_DELAY_SECONDS = 300 (5 minutes when references exist)
REFRESH_SAMPLE_COUNT = 40
REFRESH_SAMPLE_INTERVAL_SECONDS = 1.5 (about 60 seconds per refresh)
REFRESH_MIN_SAMPLES = 8
REFRESH_MIN_VALID_OBSERVATIONS = 5 per road pixel
REFRESH_MIN_COVERAGE_PERCENT = 30% of each road ROI
REFRESH_STABILITY_THRESHOLD = 16 grayscale levels after brightness correction

Environment overrides:
    AUTO_REFRESH_ENABLED=0 python3 camera_difference_quadrants_adaptive.py
    AUTO_REFRESH_INTERVAL_SECONDS=300 python3 camera_difference_quadrants_adaptive.py
    AUTO_REFRESH_INITIAL_DELAY_SECONDS=30 python3 camera_difference_quadrants_adaptive.py

CONTROLS
--------
B : start a manual reference refresh; press B again to stop early. At least
    REFRESH_MIN_SAMPLES samples are required to build candidates.
Q / Esc : quit.

A refresh takes about 60 seconds by default. The current references remain
active during collection and reconstruction. An emergency event restarts an
active collection so that the samples belong to the new illumination condition.

STORAGE
-------
- One full-frame master reference:
      output_difference/master_reference.npz
- Four active ROI NPZ files:
      output_difference/road_references/approach_1.npz
      output_difference/road_references/approach_2.npz
      output_difference/road_references/approach_3.npz
      output_difference/road_references/approach_4.npz
- The master reference contains a full-size grayscale image and a sentinel mask.
  The mask is derived from the road polygons and selects only the unmasked area.
- New candidates are staged temporarily and validated before replacement.
- After a successful refresh, obsolete empty_reference.png and old
  references/reference_*.png files are removed, along with old PNG sample
  session folders and stale temporary files.
- Samples for the current refresh exist in RAM only and are released after the
  candidate models are built.

IMPORTANT LIMITATIONS
---------------------
- The sentinel detects changes in unmasked regions. A lighting change confined
  entirely to the road polygons may not trigger an emergency refresh.
- A large moving object or a broad shadow outside the road masks can resemble a
  lighting change. Persistence and spatial tile voting reduce, but cannot
  eliminate, these false triggers.
- Temporal reconstruction works best when each road pixel is visible as road
  background in several samples. A vehicle parked in the same place throughout
  most of the refresh window can still contaminate those pixels.
- Pixels not observed often enough retain their previous reference rather than
  being overwritten with uncertain values.
- If a vehicle covers most of a road ROI, the robust median brightness estimate
  may be unreliable; refresh validation should reject poor coverage where
  possible.
- This is a fixed-camera miniature-junction prototype. Inspect occupancy logs,
  latest_difference_mask.png and reconstruction_summary.json after updates.
- The system estimates changed image area, not physical vehicle count or
  calibrated traffic density.

PERFORMANCE
-----------
- Runtime occupancy comparisons happen only inside each road's bounding box
  and polygon.
- The master sentinel is evaluated twice per second, not on every frame.
- Connected-component filtering is vectorized.
- Candidate temporal median/MAD work runs in a background worker, not in the
  per-frame processing path. Some temporary CPU/memory load is expected at the
  end of each refresh window.
- Video recording is disabled by default. Enable only if needed:
      ENABLE_VIDEO_RECORDING=1 python3 camera_difference_quadrants_adaptive.py
- FPS is measured across the camera loop including display/GUI wait.
  processing_ms measures capture, ROI processing and overlays before optional
  video writing.

LEGACY BOOTSTRAP
----------------
If ROI NPZ files do not exist, the runtime can temporarily crop the old
output_difference/empty_reference.png or the old
output_difference/references/reference_all_red.png as a starting background.
The first successful rolling refresh replaces these with new ROI references
and removes obsolete full-frame reference PNGs. A new master reference is
created separately from the unmasked pixels.

The road polygons, approach names, density controller and ESP32 mapping are not
changed by this illumination-sentinel update. The sender keeps the requested
approach_1/approach_2 LED swap.
