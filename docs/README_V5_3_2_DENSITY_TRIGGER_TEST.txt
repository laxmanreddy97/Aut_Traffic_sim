V5.3.2 — Density stability and road-lighting trigger test
=========================================================

Baseline
--------
This build is based directly on the user's working V5.3.1 automatic-refresh
script. The manual B-key fresh-relearn path is preserved.

Changes in this test build
--------------------------
1. Density stability trigger defaults to 5 seconds (was 10 seconds).
2. Occupancy is smoothed with an EMA (alpha 0.15) before determining whether
   density is stable. Raw frame-to-frame component flicker should no longer
   continually reset the stability timer.
3. Terminal diagnostics are printed once per second for every road:
     [DENSITY-MON] road:raw=... ema=... drift=... stable=.../5s
   READY means the timer has reached the trigger threshold and the road is not
   latched or in a refresh.
4. Road-lighting detection is more sensitive for test purposes:
     per-tile grayscale shift threshold: 5 levels
     changed tile ratio: 20% (discrete 4x4 tile grids mean the actual ratio
       advances in whole-tile steps)
     changed-tile mean absolute shift: 4 levels
     persistence: 1.5 seconds
     retry cooldown: 30 seconds
5. The lighting detector now measures mean shift among changed tiles rather
   than averaging that shift with every unchanged tile. Previously this could
   dilute a regional light change and cause its two thresholds to work against
   one another.
6. Preview status now displays road-local lighting metrics (RL) rather than
   showing only the master sentinel status. The master sentinel excludes road
   polygons, so its old "lighting stable" message did not mean road lighting
   had been checked.
7. The automatic refresh routes remain on the common illumination-adaptive
   start_automatic() path. Manual B-key fresh relearn remains unchanged.

Testing on Raspberry Pi
-----------------------
Stop any previously running camera script before starting this version.
Keep the existing road_references directory; do not delete it.

Syntax check:
  python3 -m py_compile camera_difference_quadrants_adaptive_v5_3_2_density_test.py

Run with periodic refresh disabled, while leaving density and road-lighting
triggers enabled:
  AUTO_REFRESH_ENABLED=0 ROAD_DENSITY_STABLE_SECONDS=5 ROAD_STABILITY_REFRESH_COOLDOWN_SECONDS=30 python3 camera_difference_quadrants_adaptive_v5_3_2_density_test.py

What to look for
----------------
Density path:
  [DENSITY-MON] approach_1:raw=... ema=... drift=... stable=.../5s
  [DENSITY-MON] ... READY
  [BG] AUTOMATIC ADAPTIVE MODE confirmed: reason=density_stable:approach_1
  [BG] ACTIVE reference bank installed: approach_1

Lighting path:
  [LIGHT-MON] approach_1:tiles=... all_shift=... hit_shift=... candidate=... since=...
  [LIGHT] Road-local lighting shift: approach_1
  [BG] AUTOMATIC ADAPTIVE MODE confirmed: reason=road_lighting_shift:approach_1
  [BG] ACTIVE reference bank installed: approach_1

Interpretation
--------------
- If DENSITY-MON stable seconds never reach 5, the EMA value is moving by at
  least 0.75 percentage points; inspect raw/EMA/drift values.
- If stable reaches 5 and says READY but no automatic start appears, inspect
  whether the refresher is active/busy or whether another trigger has priority.
- If RL tile ratio and hit_shift remain below thresholds during an actual light
  change, the camera's grayscale signal is not showing a sufficiently broad
  change under these metrics. The printed measurements will show which test
  threshold is not met.
- If a bake starts but is rejected, the [BG] Reference refresh rejected message
  will state the validation failure.

Important
---------
These are deliberately shortened/sensitive TEST thresholds. Once the automatic
triggers are confirmed on the actual camera, increase the density stability
threshold (for example 30 seconds), restore more conservative lighting
thresholds, and lengthen cooldowns to avoid unnecessary baking.

Offline validation
------------------
Python compilation passed. A hardware-import-stubbed test confirmed:
- +/-0.45 percentage-point raw occupancy jitter is suppressed by the EMA and
  does not prevent the 5-second stable trigger;
- a persistent broad +10 grayscale change triggers road-local lighting
  detection;
- a persistent change across 25% of the road's grid tiles triggers detection.

These tests do not replace validation with the Raspberry Pi camera.
