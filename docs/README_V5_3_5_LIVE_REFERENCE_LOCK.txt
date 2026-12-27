V5.3.5 — LIVE REFERENCE ACTIVATION FIX
======================================

Purpose
-------
This release addresses a case where a new ROI reference bank was baked and
committed to disk, but the running occupancy pipeline could immediately select
an older lighting variant from the same bank.

Two concrete issues were fixed:

1. Startup loading ignored the persisted `active_bank_index` and always chose the
   final bank entry. A newly baked reference that replaced an existing entry
   at another index could therefore fail to remain active after restart.

2. `process_road_rois()` ran cosine matching on every frame and could switch
   away from a just-installed active reference after a single frame-level score
   advantage. Moving objects and noise in the current ROI can influence this
   descriptor.

Changes
-------
- Restores `active_bank_index` from each road NPZ file.
- Holds a newly installed active variant for 30 seconds so the occupancy
  pipeline actually uses the reference produced by the bake.
- Holds the persisted active variant for 10 seconds after startup.
- After a hold, another variant must beat the active variant by cosine margin
  0.0100 continuously for 3 seconds before switching.
- Adds [REF-LIVE] diagnostics showing the exact active variant ID, mean pixel
  value, cosine score and selector state used by occupancy processing.
- Keeps the current V5.3.x reference-bank capacity of 50 for compatibility
  with existing banks. This release does not truncate existing banks.
- Preserves manual B-key fresh-relearn and automatic bake trigger logic from
  the V5.3.4 baseline.

Install
-------
1. Stop the old camera script completely.
2. Copy `camera_difference_quadrants_adaptive_v5_3_5_live_reference_lock.py`
   into the same folder as `densitycontrol.py`, `esp32_sender.py`, and
   `output_difference/camera_config.json`.
3. Keep the existing `output_difference/road_references` folder.
4. Run:

   python3 -m py_compile camera_difference_quadrants_adaptive_v5_3_5_live_reference_lock.py

5. Start the script:

   AUTO_REFRESH_ENABLED=0 python3 camera_difference_quadrants_adaptive_v5_3_5_live_reference_lock.py

AUTO_REFRESH_ENABLED=0 disables periodic full refreshes only. It does not
turn off road density or road lighting triggers.

What to verify
--------------
At startup, each road should print:

  RESTORED ACTIVE=<index> | id=<reference-id> | startup_hold=10s

After a successful bake:

  [BG] ACTIVE reference bank installed: <road> | ... | hold=30s | reason=...

During actual occupancy processing, every 5 seconds per road:

  [REF-LIVE] <road> | USING=<index>/<bank-size> | id=<reference-id> |
  mean=<value> | cosine=<score> | state=HOLD(...)

Immediately after a bake, [REF-LIVE] should report the same active reference ID
that was printed by [BG] ACTIVE reference bank installed, with state HOLD(...).
This directly confirms whether the processing loop is using the newly baked
reference, rather than merely confirming that the NPZ file was written.

Offline validation
------------------
The script passes Python compilation. The included test verifies:
- A newly installed active variant remains selected during the hold even when
  another variant has a higher instantaneous cosine score.
- A competing variant must win persistently for 3 seconds before switching.
- Startup restores the persisted `active_bank_index` from the NPZ file.

These are offline logic tests, not Raspberry Pi camera validation.
