V5.4 — AUTOMATIC REFERENCE REFRESH FIX
======================================

Root cause corrected
--------------------
In V5.3, the 30-second road-density-stability trigger called refresher.start()
without allow_illumination_adaptation=True. It therefore used the conservative
old-reference foreground mask, unlike manual B-key relearning and the road-light
trigger. A density-triggered bake could finish while retaining much of the old
lighting appearance.

Changes
-------
1. Added start_automatic_road_refresh(). Both automatic road-local triggers
   (density stability and road lighting) now use illumination-adaptive capture.
2. Periodic full refresh also uses illumination-adaptive capture.
3. Road-light thresholds are more sensitive to modest changes:
   - tile change threshold: 5 grayscale levels (was 8)
   - minimum changed tiles: 20% (was 25%)
   - mean absolute tile shift: 4 (was 7)
   - persistence: 2 seconds (was 2.5)
4. Added rate-limited [LIGHT-MON] diagnostics for every road, showing tile ratio,
   mean shift, median shift, persistence and detector thresholds.
5. Density-stability monitoring now uses an EMA (alpha 0.12) to reduce resets
   caused by per-frame occupancy jitter. The 0.75 percentage-point meaningful
   change threshold and 30-second stable period remain.
6. Added messages when a lighting or density trigger is detected but cannot
   start because another refresh is active/busy.

Important limitations
---------------------
- Illumination-adaptive mode treats smooth spatial changes as lighting and
  sharper local residuals as foreground. Strong shadows, moving reflections,
  or a large stationary vehicle can still challenge that assumption.
- The 30-second density trigger does not itself prove a road is empty. The
  adaptive mask is intended to avoid learning local foreground objects, but
  should be validated with the physical model.
- Automatic road-specific refresh updates only that road. Periodic full refresh
  updates all four roads and the master sentinel.

Install
-------
1. Stop the currently running camera script.
2. Copy camera_difference_quadrants_adaptive_v5_4_automatic_refresh_fix.py to
   the Raspberry Pi project directory.
3. Ensure densitycontrol.py, esp32_sender.py and output_difference/camera_config.json
   are in the expected locations.
4. Run:

   python3 -m py_compile camera_difference_quadrants_adaptive_v5_4_automatic_refresh_fix.py
   AUTO_REFRESH_ENABLED=0 python3 camera_difference_quadrants_adaptive_v5_4_automatic_refresh_fix.py

   AUTO_REFRESH_ENABLED=0 disables only the periodic full refresh. Road density
   and road-local lighting triggers remain enabled.

Expected diagnostics
--------------------
[LIGHT-MON] approach_2 | candidate=True | tiles=... | mean_abs_shift=...
[LIGHT] Road-local lighting shift: approach_2 ...
[BG] Started road_lighting_shift:approach_2 ... capture_mode=illumination-adaptive

or

[BG] Started density_stable_30s:approach_2 ... capture_mode=illumination-adaptive

After completion:
[BG] ACTIVE reference bank installed: approach_2 ...

Offline syntax and synthetic tests do not replace validation on the actual Pi.
