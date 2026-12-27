V5.3.6 — AUTOMATIC FRESH-MEDIAN RECONSTRUCTION

ROOT CAUSE ADDRESSED
The previous automatic path used an illumination-adaptive validity mask based on the old reference. The reconstructed candidate was seeded from the old reference and only pixels accepted by that mask were overwritten. Rejected pixels therefore retained old-reference values. Manual baking did not do this: it accepted all ROI pixels in the sample window and reconstructed them from the temporal median.

V5.3.6 CHANGE
All automatic triggers now set manual_fresh_relearn=True internally. This intentionally reuses the exact working fresh-temporal-median capture/reconstruction path used by the manual B key. The old reference is not used to decide per-pixel validity.

REFERENCE BANK BEHAVIOUR
Older lighting variants are still retained as separate entries in the road bank. They are NOT averaged or pixelwise blended with the new candidate. The new candidate is installed as the active bank entry and the post-refresh active-reference lock keeps it selected temporarily. The runtime selector may later choose another distinct stored lighting variant if its cosine score wins persistently.

SAFETY / LIMITATION
Fresh temporal median can absorb an object that remains in the same pixel location for most of the captured frames. Keep roads clear during the manual bake. For automatic bakes, this is a trade-off: same proven image reconstruction as manual, but automatic triggers can occur while a vehicle is stopped. If stationary-vehicle contamination occurs, the next design should use a motion mask or longer temporal sample window rather than reverting to an old-reference pixel gate.

TEST
- Syntax compilation passed.
- Synthetic capture test verifies automatic density/lighting/periodic triggers set fresh-relearn mode.
- Synthetic mask test verifies all ROI pixels are eligible in each sampled frame for automatic fresh-medan mode.
- Existing road bank is preserved as distinct alternatives, while the newly reconstructed candidate becomes the selected active entry.

Run:
  python3 -m py_compile camera_difference_quadrants_adaptive_v5_3_6_auto_fresh_median.py
  AUTO_REFRESH_ENABLED=0 python3 camera_difference_quadrants_adaptive_v5_3_6_auto_fresh_median.py

Keep the existing output_difference/road_references folder. Do not delete old banks for this test.
