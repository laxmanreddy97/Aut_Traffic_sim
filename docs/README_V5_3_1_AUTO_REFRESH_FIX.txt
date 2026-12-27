V5.3.1 AUTO REFRESH FIX
=======================

This revision is based directly on the user's uploaded V5.3 manual-relearn script.
The manual B-key relearn path has been preserved.

Changes
-------
1. Added RollingBackgroundRefresher.start_automatic(). All automatic refreshes
   now pass allow_illumination_adaptation=True through one shared entry point:
   - periodic automatic refresh
   - master-sentinel emergency refresh
   - road-local lighting-change refresh
   - road-density-stability refresh

2. Fixed the short sample-window validation. The supplied script collected five
   samples but required five valid observations for every pixel. Therefore, one
   rejected sample prevented that pixel from being updated. The median builder
   now requires the smaller of:
   - REFRESH_MIN_VALID_OBSERVATIONS, and
   - ceil(sample_count * REFRESH_MIN_VALID_FRACTION), with a minimum of 2.

   With the supplied settings (5 samples, 60% fraction), each pixel needs 3/5
   valid samples instead of 5/5. For longer sample windows, the configured cap
   of five valid samples applies.

3. The refresh summary records which capture mode was used.
4. Added periodic [LIGHT-MON] diagnostics displaying per-road changed-tile ratio,
   mean absolute shift, and candidate status.
5. The B-key manual_fresh_relearn path and its stale-in-memory deletion handling
   remain unchanged.

Testing
-------
- Python syntax compilation passed.
- Offline tests verified that automatic starts request illumination-adaptive mode.
- Offline test verified 3-of-5 valid samples update a pixel, while 2-of-5 leave
  the old reference pixel unchanged.
- Static routing checks verified periodic, road-lighting, and density-stability
  triggers all use the shared automatic start routine.

Hardware validation on the Raspberry Pi is still required. Keep the current
road-reference NPZ files for the first test; do not delete them.

Run
---
python3 -m py_compile camera_difference_quadrants_adaptive_v5_3_1_auto_refresh_fix.py
AUTO_REFRESH_ENABLED=0 python3 camera_difference_quadrants_adaptive_v5_3_1_auto_refresh_fix.py

AUTO_REFRESH_ENABLED=0 disables only the periodic full refresh timer. The
road-local lighting detector and density-stability trigger remain enabled.

Expected logs
-------------
[BG] AUTOMATIC ADAPTIVE MODE confirmed: reason=... minimum_valid_frames=3/5
[LIGHT-MON] approach_1:tiles=... ,shift=... ,candidate=... | ...
[BG] ACTIVE reference bank installed: approach_1 | ...

A successful file commit alone is not sufficient evidence of adaptation. Check
that the new bank is installed and that occupancy returns towards the expected
baseline after the new lighting condition is selected.
