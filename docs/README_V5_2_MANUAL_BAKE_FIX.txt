V5.2 — MANUAL BAKE REFERENCE-UPDATE FIX
=======================================

Root cause found in V5.1
------------------------
The B-key manual refresh called:

    self.start(references, reason="manual")

But allow_illumination_adaptation defaults to False. Therefore manual baking
still used the conservative old-reference foreground mask. When lighting had
changed, the changed pixels could be rejected as foreground and the reconstructed
reference could retain much of the old lighting. The commit/install handler could
still report that the bank was installed, even though its pixel content had not
adapted sufficiently.

Fix in V5.2
-----------
The B-key manual refresh now explicitly starts with:

    reason="manual_illumination_adaptive"
    allow_illumination_adaptation=True

It therefore uses the same smooth illumination-field mask as the road-local
lighting trigger. Broad, smooth lighting shifts can be incorporated into the
new reference while sharper local differences remain filtered as likely
foreground. The existing ten-reference cosine-similarity bank and verified
NPZ-to-live-memory installation path are retained.

How to install
--------------
1. Back up the current camera script.
2. Copy camera_difference_quadrants_adaptive_v5_2_manual_adaptive.py into the
   project directory containing densitycontrol.py, esp32_sender.py and
   output_difference/camera_config.json.
3. Keep output_difference/road_references/*.npz. Do NOT delete the old banks.
4. Syntax-check:

   python3 -m py_compile camera_difference_quadrants_adaptive_v5_2_manual_adaptive.py

5. Run (disables only scheduled full refreshes):

   AUTO_REFRESH_ENABLED=0 python3 camera_difference_quadrants_adaptive_v5_2_manual_adaptive.py

Manual bake controls
--------------------
- Press B once to start a full four-road + master manual bake.
- The target is 40 samples at 1.5 seconds apart (about 60 seconds).
- Press B again to stop early only after at least 8 samples (about 12 seconds).
  Pressing B too early cancels the sample window.
- Wait for reconstruction to finish. Do not quit while the worker is writing.

Expected messages
-----------------
[BG] Started manual_illumination_adaptive refresh ... capture_mode=illumination-adaptive.
[BG] MANUAL BAKE MODE: illumination-adaptive ...
[BG] ACTIVE reference bank installed: approach_X ...

The ACTIVE line is emitted only after the saved NPZ bank has been reopened,
checked and installed into the current process's references dictionary.

Validation
----------
- py_compile passed.
- Manual B-key handler test passed.
- Synthetic +30 grayscale lighting-shift test accepted >95% of ROI pixels.
- Saved reference bank was reloaded into live memory.
- Runtime processing of the baked frame returned near-zero occupancy.
- Existing reference-bank, road-lighting, master-sentinel, four-road commit,
  and road-stability tests passed.

These are offline synthetic tests. Live Pi camera behaviour still needs to be
verified. During a manual bake, avoid leaving a vehicle stationary in an ROI
for the entire sample window, because long-stationary foreground can resemble
background even with the smooth-field filter.
