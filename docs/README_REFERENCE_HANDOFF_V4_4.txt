V4.4 - Reference handoff and stable-trigger correction
======================================================

Main change
-----------
A successful road background bake is now explicitly reloaded from the committed
road_references/<approach>.npz file and verified before it is installed into the
live `references` dictionary used by process_road_rois(). The script prints an
ACTIVE reference id (SHA-1 prefix), sample count, and exact file path for each
installed road. This makes it clear which saved reference is actually being
used for occupancy calculation.

Repeated baking correction
--------------------------
The 30-second stable-density trigger is now one-shot per stable density level.
After a successful bake, that road will not be baked again merely because the
same occupancy remains stable for another five minutes. A meaningful occupancy
change (>= 0.75 percentage points) re-arms the trigger. Failed attempts retain
a five-minute retry cooldown so validation failures do not create a hot loop.

Path correction
---------------
The main script now anchors output_difference/ to the directory containing the
script, rather than the shell's current working directory. This avoids saving
references in one output_difference folder and reading from another when the
script is launched from a different directory.

Important: the separate periodic full refresh remains enabled by default:
  AUTO_REFRESH_ENABLED defaults to 1
  AUTO_REFRESH_INITIAL_DELAY_SECONDS defaults to 300 (5 minutes)
  AUTO_REFRESH_INTERVAL_SECONDS defaults to 600 (10 minutes)

To disable only that scheduled full refresh while keeping manual, emergency,
and road-stability refreshes available, run:
  AUTO_REFRESH_ENABLED=0 python3 camera_difference_quadrants_adaptive.py

Install
-------
1. Back up your current camera_difference_quadrants_adaptive.py.
2. Replace it with the camera_difference_quadrants_adaptive.py included in the
   V4.4 ZIP (or use the standalone v4_4 script and rename it accordingly).
3. Keep calibrate_roads_clean.py, esp32_sender.py, reconstruct_road_references.py,
   and densitycontrol.py in their expected project locations.
4. Run from the project directory:
   python3 -m py_compile camera_difference_quadrants_adaptive.py
   python3 camera_difference_quadrants_adaptive.py

On startup, check the printed Reference directory. After a successful bake,
expect lines like:
  [BG] ACTIVE reference installed: approach_2 | id=... | samples=40 | file=...

The following occupancy processing uses that reloaded NPZ reference. If the
install verification fails, the script reports an explicit error and retains
the prior in-memory references rather than silently claiming the bake is active.

Validation performed in this environment
-----------------------------------------
- Python compilation passed.
- Road-only refresh committed and reloaded the target NPZ into the live dict.
- The occupancy processor returned 0% difference for the exact frame used as
  the newly baked background, demonstrating that it read the installed ref.
- Other road references and the master reference remained untouched during a
  road-only refresh.
- Successful stable-density refresh remains latched until a meaningful density
  change; failed refresh can retry after cooldown.
- Full four-road + master refresh and master-sentinel tests passed.

These are synthetic/offline checks. Actual camera performance, lighting
conditions, and reference quality still need confirmation on the Raspberry Pi.
