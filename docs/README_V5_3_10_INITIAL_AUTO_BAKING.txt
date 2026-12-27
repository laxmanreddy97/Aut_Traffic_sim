V5.3.10 — AUTOMATIC INITIAL INBOUND-ROI REFERENCE BAKING
=======================================================

PURPOSE
-------
This version makes the first background/reference bake automatic after the
full-road corridors and inbound-lane ROIs have been configured. The operator no
longer needs to press B to create the initial references.

IMPORTANT SCOPE
---------------
This automates INITIAL BACKGROUND REFERENCE BAKING, not automatic discovery of
the four road polygons. The full-road corridors and per-approach inbound-side
settings must already exist in output_difference/camera_config.json. Use
calibrate_roads_directional_v5_3_9.py to view/edit those ROIs first.

WHAT CHANGED
------------
1) Automatic bootstrap for missing or incompatible road banks
   - At startup, the script validates each approach NPZ against the current
     bounding box and inbound ROI mask fingerprint.
   - Any missing/incompatible road bank is automatically added to an initial
     bootstrap batch.
   - If all four banks are missing, all four roads are captured in one shared
     camera sampling window and reconstructed in parallel.
   - If only one or two banks are incompatible, only those roads are rebuilt.
   - AUTO_REFRESH_ENABLED=0 does NOT disable mandatory initial baking.

2) The old full-frame legacy fallback is no longer treated as a valid bank
   - empty_reference.png and references/reference_all_red.png are ignored for
     directional inbound ROI initialization.
   - This prevents a legacy full-road image from making the loader think that
     new inbound-lane references already exist.
   - The main loop will fresh-bake valid inbound-lane references instead.

3) Dedicated initial sampling window
   - Default: 15 camera samples, one every 0.5 seconds (~7.5 seconds total).
   - Requires at least 9/15 valid observations for a pixel when validity masks
     are used.
   - Uses the same fresh temporal-median reconstruction as the proven manual B
     workflow. The old reference is not used as a per-pixel validity gate.
   - Camera remains in ALL_RED until every required bank has been written,
     verified, reloaded, and installed into the live reference dictionary.

4) Failure handling
   - A failed initial bake waits 20 seconds before retrying; it cannot spin in a
     tight loop on an invalid sample window.
   - A valid pre-existing bank is not re-baked unless it is incompatible or the
     operator explicitly requests FORCE_INITIAL_BAKE=1.

5) Optional forced initial bake
   - FORCE_INITIAL_BAKE=1 forces all four roads through a new initial baseline
     even when compatible banks already exist.
   - Existing road NPZ banks are copied to:
       output_difference/reference_backups_before_forced_initial_bake/<timestamp>/
     before they are replaced.
   - Use this option for a one-time clean reinitialization test. Unset it on
     subsequent launches; otherwise every launch will force another bake.

DEFAULT SETTINGS
----------------
AUTO_INITIAL_BAKE_ENABLED=1
INITIAL_BOOTSTRAP_SAMPLE_COUNT=15
INITIAL_BOOTSTRAP_SAMPLE_INTERVAL_SECONDS=0.5
INITIAL_BOOTSTRAP_MIN_SAMPLES=9
INITIAL_BOOTSTRAP_RETRY_SECONDS=20
ROAD_BAKE_WORKERS=4 (existing setting; capped at four roads)

INSTALLATION
------------
1. Stop the running traffic script.
2. Back up your current files:

   cp output_difference/camera_config.json output_difference/camera_config.json.before_v5310
   cp -a output_difference/road_references output_difference/road_references.before_v5310

3. Copy camera_difference_quadrants_adaptive_v5_3_10_initial_auto_baking.py
   into the same V5 project directory as densitycontrol.py and esp32_sender.py.
   Keep calibrate_roads_directional_v5_3_9.py and the existing camera_config.json.

4. Syntax check:

   python3 -m py_compile camera_difference_quadrants_adaptive_v5_3_10_initial_auto_baking.py

5. Normal first-run / missing-bank bootstrap:

   AUTO_REFRESH_ENABLED=0 ROAD_BAKE_WORKERS=4 \
   python3 camera_difference_quadrants_adaptive_v5_3_10_initial_auto_baking.py

   The initial bake is automatic even though periodic maintenance refresh is
   disabled. Do NOT press B; the system starts learning by itself.

6. To deliberately rebuild all four references once without manually deleting
   the existing NPZ files:

   FORCE_INITIAL_BAKE=1 AUTO_REFRESH_ENABLED=0 ROAD_BAKE_WORKERS=4 \
   python3 camera_difference_quadrants_adaptive_v5_3_10_initial_auto_baking.py

   This creates timestamped backups first. Remove FORCE_INITIAL_BAKE from the
   next launch command.

FIRST-RUN OPERATING CONDITIONS
------------------------------
- Keep the camera fixed during the initial sample window.
- Keep all four inbound lanes clear during the 15 samples.
- A moving vehicle present in fewer than half the samples is usually suppressed
  by the temporal median, but an object stationary for most of the sample window
  may become part of the learned background.
- The four road banks are sampled from the same frames; they are not baked in
  four sequential camera sessions.
- Wait for all lines similar to:

    [BOOTSTRAP] Initial reference installation complete: 4 road bank(s) installed and live.
    [BG] ACTIVE reference bank installed: approach_1 ...
    [BG] ACTIVE reference bank installed: approach_2 ...
    [BG] ACTIVE reference bank installed: approach_3 ...
    [BG] ACTIVE reference bank installed: approach_4 ...

  Only then does normal density-based signal control resume.

USEFUL ENVIRONMENT OVERRIDES
----------------------------
AUTO_INITIAL_BAKE_ENABLED=0       Disable mandatory first-run bootstrap (not recommended).
FORCE_INITIAL_BAKE=1              Force a clean fresh baseline on all four roads once.
INITIAL_BOOTSTRAP_SAMPLE_COUNT=20 Use more frames for an initial bake.
INITIAL_BOOTSTRAP_SAMPLE_INTERVAL_SECONDS=0.5
INITIAL_BOOTSTRAP_RETRY_SECONDS=30
ROAD_BAKE_WORKERS=2               Limit parallel reconstruction CPU load.
AUTO_REFRESH_ENABLED=0            Disable periodic full maintenance refreshes only.

FILES IN THIS PACKAGE
---------------------
camera_difference_quadrants_adaptive_v5_3_10_initial_auto_baking.py
    Updated main traffic script.
calibrate_roads_directional_v5_3_9.py
    Existing directional ROI setup utility (included unchanged).
camera_config_v5_3_9_migrated.json
    Example migrated configuration only. Do not overwrite your current config
    unless you explicitly intend to use this example.
test_v5_3_10_initial_auto_baking.py
    Offline regression tests for the bootstrap logic.

VALIDATION PERFORMED
--------------------
- Python compilation succeeds.
- Legacy full-frame reference does not suppress initial directional-ROI bake.
- Missing four banks trigger an automatic four-road batch even with
  AUTO_REFRESH_ENABLED=0.
- Only missing banks are selected when some compatible banks already exist.
- Initial bootstrap uses 15 samples at 0.5-second intervals and fresh temporal
  median capture.
- Retry backoff prevents tight-loop retries after a failed initial bake.
- The per-pixel initial validity threshold is at least 9/15.

Offline tests do not replace live Raspberry Pi camera validation.
