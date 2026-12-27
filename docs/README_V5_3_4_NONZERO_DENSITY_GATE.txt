V5.3.4 — Non-zero occupancy gate for density-triggered refreshes

WHY THIS CHANGE
---------------
The V5.3.3 density monitor treated every stable occupancy value as eligible.
A road with 0.0% occupancy is also perfectly stable, so empty approaches were
being selected one after another for density-triggered reference baking. The
screenshot's D1:LATCH / D2:LATCH / D3:LATCH / D4:LATCH state is consistent with
all four density triggers having completed and latched.

V5.3.4 FIX
----------
- Adds ROAD_DENSITY_MIN_OCCUPANCY_PERCENT, default 0.20%.
- EMA occupancy below 0.20% is shown as IDLE and is not eligible for the
  density-stability trigger.
- When occupancy rises above the threshold, a fresh stability timer starts.
- When occupancy falls below the threshold, the density timer and density latch
  are reset; the road returns to IDLE.
- A stable 0.3% reading remains eligible, preserving the earlier requested
  low-density test case.
- Road-lighting detection is independent and still may refresh an empty road
  when a genuine illumination shift is detected in that road's ROI.
- Manual B-key baking and automatic bake/reload logic are otherwise preserved.

DEFAULT TEST SETTINGS IN THIS SCRIPT
-------------------------------------
ROAD_DENSITY_STABLE_SECONDS = 5.0 seconds
ROAD_STABILITY_REFRESH_COOLDOWN_SECONDS = 30.0 seconds
ROAD_DENSITY_MIN_OCCUPANCY_PERCENT = 0.20 percent

RUN ON RASPBERRY PI
-------------------
1. Stop the previous camera script completely.
2. Keep your current output_difference/road_references directory. Do not delete it.
3. Copy this script to the same folder as densitycontrol.py and esp32_sender.py.
4. Syntax-check:

   python3 -m py_compile camera_difference_quadrants_adaptive_v5_3_4_nonzero_density_gate.py

5. Run with periodic full refresh disabled for this test:

   AUTO_REFRESH_ENABLED=0 ROAD_DENSITY_STABLE_SECONDS=5 \
   ROAD_STABILITY_REFRESH_COOLDOWN_SECONDS=30 \
   ROAD_DENSITY_MIN_OCCUPANCY_PERCENT=0.20 \
   python3 camera_difference_quadrants_adaptive_v5_3_4_nonzero_density_gate.py

EXPECTED BEHAVIOUR
------------------
- Empty approach (~0.0%) displays D1:IDLE and is not selected by the density
  trigger.
- Approach with stable 0.3% or 11.6% occupancy displays a timer, reaches READY
  after 5 seconds, and then starts a targeted one-road density bake.
- Only the road with eligible non-zero occupancy is selected by the density
  trigger. A separate road-lighting event may still select another road if
  its own illumination monitor detects a persistent lighting change.
- After a successful density bake, that road displays LATCH until occupancy
  changes meaningfully or drops below the active-occupancy threshold.

DIAGNOSTICS
-----------
Terminal: [DENSITY-MON] lines show raw occupancy, EMA, drift, and IDLE / timer /
READY / latched / busy state.
Preview: D1:IDLE means below the minimum occupancy. D1:3/5s means eligible and
still accumulating stable time. D1:READY means the trigger can fire. D1:LATCH
means a density-triggered bake has completed for the current density level.

VALIDATION
----------
The offline test checks that four empty roads never trigger, that stable 0.3%
and 11.6% occupancies do trigger after the configured time, and that an active
road returns to IDLE and clears its density latch after occupancy falls below
the threshold. This is not a substitute for testing with the physical camera.
