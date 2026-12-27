V5.3.7 — PARALLEL ROAD REFERENCE BAKING
========================================

This version is based on the working V5.3.6 automatic fresh-median script.
The manual B-key and automatic fresh-temporal-median reconstruction methods
are preserved.

WHAT CHANGED
------------
1. Simultaneously eligible road triggers are batched into one refresh request.
   - Road-density monitor now returns every eligible road, not only the first.
   - Road-lighting monitor now returns every eligible road, not only the first.
   - If multiple roads become eligible during another refresh, they remain
     eligible and are grouped into the next batch after the active batch ends.
2. The selected roads share one camera sampling window. Each road's ROI frames
   are collected concurrently in the main capture loop, as before.
3. After collection, per-road median/MAD reconstruction, reference-bank merge,
   NPZ staging and validation run in a ThreadPoolExecutor.
4. The final file replacements are serialized after all selected road workers
   succeed. This keeps the commit phase simple and avoids two workers writing
   the same files. Unselected road banks are not modified.
5. Trigger reasons are kept per road so density-latch bookkeeping remains
   correct in mixed density + lighting batches.

WORKER COUNT
------------
Default: 4 workers (one per approach).

Override with the ROAD_BAKE_WORKERS environment variable:
  ROAD_BAKE_WORKERS=4  # maximum parallelism; default
  ROAD_BAKE_WORKERS=3  # leave more CPU headroom for the camera loop
  ROAD_BAKE_WORKERS=2  # lower CPU contention
  ROAD_BAKE_WORKERS=1  # serial reconstruction, for comparison/debugging

RUN
---
Stop any previous traffic camera script before starting this version.

  python3 -m py_compile camera_difference_quadrants_adaptive_v5_3_7_parallel_baking.py
  AUTO_REFRESH_ENABLED=0 ROAD_BAKE_WORKERS=4 python3 camera_difference_quadrants_adaptive_v5_3_7_parallel_baking.py

AUTO_REFRESH_ENABLED=0 disables only periodic full refreshes. Density and
road-lighting triggers remain active. Remove that variable or set it to 1 to
restore periodic refreshes.

EXPECTED LOGS
-------------
  [BG] PARALLEL ROAD BATCH STARTED: approach_1, approach_2, ... | workers=...
  [BG-PARALLEL] Reconstructing N road(s) using N worker(s): ...
  [BG-PARALLEL] approach_2 reconstructed and validated (1/N complete; ...)
  [BG] ACTIVE reference bank installed: approach_2 ...

TESTS PERFORMED
---------------
- Python syntax compilation passed.
- Existing V5.3.6 single-road fresh-median workflow test passed against this
  version: a new road reference was staged, committed, reloaded into RAM and
  produced 0.0% occupancy for the baked synthetic frame.
- Four simultaneously eligible density roads were returned in one batch.
- Four synthetic road references were reconstructed concurrently; instrumentation
  observed four overlapping worker tasks.
- All four NPZ files were committed and all four active references reloaded into
  the live in-memory references dictionary.
- Per-road trigger reasons were preserved for density-trigger completion logic.

HARDWARE NOTE
-------------
The worker-overlap and correctness tests were run off-device with synthetic
images. Actual Pi 5 wall-clock speedup and preview FPS have not been benchmarked.
If FPS drops during a four-road reconstruction, reduce ROAD_BAKE_WORKERS to 2
or 3. The reference collection window itself remains shared; parallelism is
applied to independent road reconstruction and staging after sample collection.
