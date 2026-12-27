V5.0 — PER-ROAD MULTI-REFERENCE LIGHTING BANK
================================================

WHAT CHANGED
------------
Each of the four road ROIs can now retain up to 10 background/reference
variants. This is intended to handle different ambient-light conditions, such
as street lights switching on, without forcing the system to use one background
for every lighting condition.

The four banks are stored in:
    output_difference/road_references/approach_1.npz
    output_difference/road_references/approach_2.npz
    output_difference/road_references/approach_3.npz
    output_difference/road_references/approach_4.npz

Each NPZ holds a compressed stack of reference images and their MAD maps,
plus the sample count and creation time for each entry. It is one file per road;
there is no need to manage ten separate PNG files manually.

HOW REFERENCE MATCHING WORKS
----------------------------
1. On every processed frame, the script computes a compact appearance
   signature for each current road crop.
2. It compares that signature with the signatures of that road's stored
   references using cosine similarity.
3. The closest matching reference is used for that road's occupancy estimate.
   A small switching margin prevents rapid toggling between almost identical
   variants.
4. When a new bake is completed, its signature is compared with the existing
   bank:
      - cosine similarity >= 0.985: replace the most similar existing variant;
      - cosine similarity < 0.985: add it as a new lighting variant;
      - if the bank already has 10 variants, evict the least-recently-used
        non-active entry to make room.

A threshold of 0.985 means that a cosine distance of 0.015 or less is treated
as a sufficiently similar lighting/background state. The signature uses a
masked 16-bin grayscale histogram plus regional median brightness values.
This is a practical starting threshold, not a value calibrated to every camera
or every street-light condition.

UPGRADING FROM V4.4
------------------
1. Stop the current traffic script.
2. Copy camera_difference_quadrants_adaptive.py from this package into the
   project folder, replacing the old main script.
3. Keep densitycontrol.py, esp32_sender.py, calibrate_roads_clean.py and your
   existing output_difference/camera_config.json.
4. Do NOT delete output_difference/road_references/*.npz.

Existing V4.x files containing one `reference` and one `mad` image are loaded
as a one-entry bank. They are upgraded to the multi-reference format after the
next successful bake. The old references are retained as the first bank entry.

RUN
---
From the project folder:
    python3 camera_difference_quadrants_adaptive.py

To disable only the scheduled periodic full refresh while testing:
    AUTO_REFRESH_ENABLED=0 python3 camera_difference_quadrants_adaptive.py

The manual B refresh, emergency illumination refresh, and 30-second road
stability refresh continue to work when periodic refresh is disabled.

WHAT TO LOOK FOR IN THE LOG
---------------------------
When a reference bank is committed and installed, the log reports something
similar to:
    [BG] ACTIVE reference bank installed: approach_2 | variants=3/10 | active=3 | action=added_new | cosine=0.91...

When the live camera selects another stored lighting state:
    [REF] approach_2: switched lighting variant to 1/3 (cosine=0.99...)

The occupancy CSV now also records the active reference variant number for
each approach.

IMPORTANT LIMITATIONS
---------------------
- A new lighting condition must first be captured by a successful refresh
  before it exists in the bank. The master illumination sentinel can trigger a
  full refresh when a broad change is visible outside the road ROIs; the
  per-road stable-density trigger remains another refresh path.
- Live variant selection uses the current road crop, which can be influenced
  by a very dense queue or a large object covering much of the ROI. The feature
  uses a histogram and regional medians to reduce, but not eliminate, that risk.
- If all ten entries are used, the least-recently-used non-active variant is
  removed. A condition not seen for a long time may therefore need to be
  re-learned if it returns.
- The code has passed offline synthetic tests for bank insertion/replacement,
  ten-entry capacity, runtime selection, persistence/reload, full refresh,
  master sentinel, and road-only refresh. Actual street-light performance and
  Raspberry Pi frame rate still need to be checked with the physical setup.
