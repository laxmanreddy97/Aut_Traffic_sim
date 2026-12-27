V5.3.3 — Density-trigger bookkeeping and on-screen diagnostics
==============================================================

Baseline
--------
Based on camera_difference_quadrants_adaptive_v5_3_2_density_test.py.
The manual B-key fresh-relearn path is preserved.

Root cause fixed
----------------
In V5.3.2, the main loop called mark_refresh_completed() for every successful
refresh, regardless of its reason. That method latched the density-stability
trigger until occupancy changed. Therefore a lighting-triggered, manual,
periodic, or master-sentinel bake could incorrectly consume/suppress the
independent density-stability trigger.

Changes
-------
1. The worker now includes its refresh reason in successful completion results.
2. Only a reason beginning with "density_stable:" calls mark_refresh_completed()
   and latches the density trigger.
3. Lighting/manual/periodic/master refresh completion calls
   mark_other_refresh_completed(): it resets the timer but does not latch it.
4. Density stability is observed on every valid frame, even while another
   refresh is active or reconstructing. Roads being refreshed are shown blocked.
5. The preview has two status lines:
     BG ...
     DENSITY D1:... D2:... D3:... D4:... | RL ...
   Dn:0/5s means timer not yet reached; Dn:READY means trigger may start;
   Dn:BUSY means that road is part of another refresh; Dn:LATCH means a
   successful density_stable bake has occurred and occupancy has not changed
   enough to re-arm it.
6. Successful completion prints its reason and whether it latched density:
     [BG] Completion classified: reason=... | density_trigger_latched=...

Test settings
-------------
Default density stability threshold is 5 seconds, cooldown is 30 seconds,
lighting detector uses the V5.3.2 sensitive test settings, and periodic full
refresh can be disabled with AUTO_REFRESH_ENABLED=0.

Run
---
  python3 -m py_compile camera_difference_quadrants_adaptive_v5_3_3_density_trigger_diagnostics.py
  AUTO_REFRESH_ENABLED=0 ROAD_DENSITY_STABLE_SECONDS=5 ROAD_STABILITY_REFRESH_COOLDOWN_SECONDS=30 python3 camera_difference_quadrants_adaptive_v5_3_3_density_trigger_diagnostics.py

Keep the existing road_references directory. Do not delete it for this test.

What to verify
--------------
For a stable displayed occupancy such as 0.3%, wait at least five seconds.
The preview should show the corresponding Dn timer advancing to READY, then
switch to a BG collecting message. The terminal should print:
  [BG] DENSITY STABILITY TRIGGER FIRED: approach_N ...
  [BG] AUTOMATIC ADAPTIVE MODE confirmed: reason=density_stable:approach_N ...

After installation, the terminal should show:
  [BG] Completion classified: reason=density_stable:approach_N | density_trigger_latched=True

For a lighting/manual/periodic bake, completion should say
  density_trigger_latched=False
and the density timer should restart rather than become LATCH.

Offline tests
-------------
Python compilation passed. Deterministic-clock tests verified:
- constant 0.3% occupancy reaches READY at 5 seconds;
- non-density refresh completion does not latch the density trigger;
- density-triggered completion does latch until meaningful occupancy change;
- the monitor remains observable while blocked by another refresh and becomes
  READY immediately after unblocking if the stability interval elapsed.

Hardware note
-------------
These are local code-path tests, not camera validation. If the preview does not
show a DENSITY line, verify the exact script path printed at startup and make
sure this V5.3.3 file is the one being executed.
