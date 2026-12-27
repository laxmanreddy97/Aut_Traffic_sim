V5.1 — ROAD-LOCAL LIGHTING RECOVERY
===================================

What V5.1 fixes
---------------
V5.0 had two limitations relevant to lighting changes confined to the road ROIs:

1. The full-frame master illumination sentinel intentionally ignored the four
   road polygons, so a street light changing the road image alone could not
   trigger an emergency re-bake.
2. During refresh, each pixel was accepted only if it stayed close to the old
   active reference after one global brightness-offset correction. Persistent
   road illumination changes could therefore be rejected as foreground, leaving
   the old reference largely unchanged. This explains why deleting old
   references and restarting appeared to fix the scene: bootstrap had no old
   reference to reject the new lighting.

V5.1 adds
---------
- A road-local lighting-change monitor. It checks each road ROI in a 4x4 tile
  grid every 0.5 seconds. A shift covering at least 25% of eligible tiles with
  a mean absolute tile shift of at least 7 grayscale levels must persist for
  2.5 seconds before that road is selected for a targeted refresh.
- A 180-second per-road cooldown after a lighting-triggered refresh.
- An illumination-adaptive refresh mask. It estimates a smooth spatial
  illumination field from the current-vs-old-reference difference and admits
  pixels whose residual from that field is at most 18 grayscale levels. Sharp,
  local foreground differences are still rejected.
- The new variant is merged into the road's existing bank (up to 10 variants),
  committed to that road's NPZ, reloaded and installed in the active pipeline.
- The existing outside-road master sentinel, 30-second stable-density trigger,
  reference-bank cosine matching, controller, and ESP32 interface are retained.

Files
-----
- camera_difference_quadrants_adaptive_v5_1_lighting_recovery.py
- densitycontrol.py
- esp32_sender.py
- calibrate_roads_clean.py
- reconstruct_road_references.py

Installation
------------
1. Back up the current camera script.
2. Copy the V5.1 script into the same project directory as densitycontrol.py,
   esp32_sender.py, and output_difference/camera_config.json.
3. Keep the existing output_difference/road_references/*.npz files. V5.1 uses
   them as its starting reference banks; do not erase them for this upgrade.
4. Syntax-check and run:

   python3 -m py_compile camera_difference_quadrants_adaptive_v5_1_lighting_recovery.py
   AUTO_REFRESH_ENABLED=0 python3 camera_difference_quadrants_adaptive_v5_1_lighting_recovery.py

   AUTO_REFRESH_ENABLED=0 disables only the scheduled all-road refresh. The
   road-local lighting trigger remains active.

Expected logs
-------------
[LIGHT] Road-local lighting shift: approach_X ... Starting an illumination-adaptive one-road bake.
[BG] Started road_lighting_shift:approach_X refresh for approach_X.
[BG] ACTIVE reference bank installed: approach_X | variants=N/10 | active=N ...
[REF] approach_X: switched lighting variant to N/...

Important limitations
---------------------
- This is still an image-based prototype. A large stationary vehicle that stays
  in the same pixels for most of the 60-second sample window can resemble stable
  background. The smooth-field filter reduces this risk but cannot eliminate it.
- The 4x4 tile detector may need threshold tuning for your exact camera exposure,
  street-light position, and road-mask geometry.
- Validation completed here is offline/synthetic, not a live Raspberry Pi camera
  trial. Check the terminal messages and occupancy after installing.

Offline tests run
-----------------
- Existing reference-bank save/reload and cosine matching test: passed.
- Existing master sentinel and four-road commit tests: passed.
- Existing one-road stable-density refresh test: passed.
- New road-local lighting trigger test: passed.
- New smooth-illumination capture, bank commit, active installation and runtime
  selection test: passed.
