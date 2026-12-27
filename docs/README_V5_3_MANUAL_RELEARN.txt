TRAFFIC CAMERA REFERENCE BANK V5.3 - MANUAL FRESH RELEARN FIX

WHY THIS CHANGE EXISTS
----------------------
V5.2 kept the loaded reference arrays in RAM. Deleting the NPZ folder while
Python was running did not remove those arrays. Pressing B then copied the
in-memory bank into the refresh worker, which could recreate the deleted files
with the stale bank still present. This is normal Python memory behaviour, but
it made deleting files during a live run ineffective as a reset operation.

WHAT V5.3 CHANGES
-----------------
1. Pressing B starts a fresh temporal-median relearn from the current camera
   frames. It does not use the old reference to decide which ROI pixels are
   valid. The goal is to learn the lighting actually present at bake time.
2. The fresh candidate is merged into the per-road bank using the existing
   cosine-similarity policy. If an on-disk road NPZ is missing when B is
   pressed, that road's stale in-memory bank is discarded before the rebuild,
   so it is not written back to disk.
3. Automatic road-lighting refreshes continue to use the illumination-adaptive
   foreground filter. Automatic conservative/stability refreshes are unchanged.
4. Startup prints the exact running script path, working directory, output
   directory and each road bank's absolute path / modification time.
5. After installation, logs include the active reference ID, mean pixel level,
   active variant, bank size, file path and modification time. Periodic logs
   show active IDs per road.

IMPORTANT MANUAL BAKE OPERATING NOTE
-----------------------------------
Keep the miniature intersection clear while performing a manual B-key bake.
The fresh temporal median suppresses moving objects that occupy a pixel for
less than about half of the sample sequence. An object parked in the same place
for most of the samples can become part of the background.

RUN
---
1. Stop all old camera-script instances first.
2. Copy this script to the Raspberry Pi project folder.
3. Run it directly, and confirm the startup banner says V5.3 and the [PATH]
   lines point to the intended project/output_difference/road_references path.
4. Press B once and wait for all samples and the reconstruction worker to
   finish. Do not press B again unless deliberately stopping early.
5. Confirm [BG] ACTIVE reference bank installed messages and the reference IDs.

Example:
  python3 -m py_compile camera_difference_quadrants_adaptive_v5_3_manual_relearn.py
  AUTO_REFRESH_ENABLED=0 python3 camera_difference_quadrants_adaptive_v5_3_manual_relearn.py

Use the absolute paths printed by the script to inspect the exact files that
this running process reads and writes. Do not assume a file manager tab named
output_difference is the same directory; verify its full path.

TESTS
-----
Offline tests passed for:
- deleting the on-disk bank directory while keeping stale references in RAM;
- pressing the B-key manual handler after deletion;
- fresh temporal-median capture without old-reference pixel gating;
- committing the rebuilt bank and installing it in the live dictionary;
- runtime occupancy using the new reference;
- loading the same reference after a simulated restart;
- V5.2 reference-bank, road-lighting and master-sentinel regression tests.

Hardware camera quality, lighting changes and stopped-vehicle contamination
must still be checked on the Raspberry Pi.
