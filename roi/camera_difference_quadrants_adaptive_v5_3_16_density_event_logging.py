#!/usr/bin/env python3
"""Four-approach traffic occupancy using per-road temporal-median references.

Raspberry Pi 5 + Picamera2 + OpenCV.

Key changes from the full-frame adaptive-reference version:
- Up to ten lighting/background reference variants per calibrated road ROI.
- Per-frame cosine matching selects the reference that best fits current lighting.
- No signal-state-specific references; assumes reduced LED illumination.
- Automatic periodic ROI sample collection and background reconstruction.
- Simultaneously eligible roads are sampled in one batch and reconstructed in parallel.
- A road-specific trigger refreshes only one occupied road after stable occupancy.
- Press B to start/stop a manual fresh reference bake for the current ROIs.
- Press M to enter manual vertex editing, click four corners for each road, then save and fresh-bake them.
- Press G to run automatic image-based ROI regeneration from the current corridors.
- Manual and automatic refresh candidates use the same fresh temporal-median method;
  old-reference pixel gating is disabled for both, avoiding old-pixel carryover.
- Candidate references are cosine-matched into each bank as separate variants and validated before activation.
- An EMA-smoothed occupancy-stability trigger refreshes only an occupied road ROI.
- Periodic/manual and emergency illumination refreshes still update all four roads
  and the master reference together.
- Per-road crop comparisons and vectorized component filtering.
- ORB/RANSAC camera-view registration uses features inside the planar road
  corridors, reducing perspective warp from raised objects outside the roadway.
- Full road corridors are retained for registration, while traffic occupancy is
  measured only on the inbound half-lane for each approach. The default is
  left-hand traffic, with per-road left/right overrides in camera_config.json.
- Small camera perturbations below a configurable deadband do not change ROIs
  or trigger reference baking. Significant movement requires three consistent
  high-confidence detections. Valid homographies transform the operator-defined
  corridor vertices directly; image-based ROI regeneration is reserved for an
  explicitly requested G operation or a rejected strict transform. Significant
  accepted camera moves trigger a fresh parallel reference bake.
- Video recording is disabled by default to protect FPS.

This estimates changed image area inside each road polygon; it does not
count vehicles or measure calibrated physical density.
"""

import csv
from concurrent.futures import ThreadPoolExecutor, as_completed
import hashlib
import json
import os
import queue
import shutil
import threading
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
from picamera2 import Picamera2

try:
    from auto_roi_geometry import automatic_refit_corridors
except ImportError as exc:
    raise ImportError(
        "V5.3.12 requires auto_roi_geometry.py in the same project directory. "
        "Copy it beside this main script before running camera-movement ROI recovery."
    ) from exc

REFERENCE_BANK_VERSION = "5.3.16-density-event-logging-low-light-threshold-30"

from densitycontrol import TrafficSignalController, ROADS
from esp32_sender import send_signal_state_to_esp32

# ---------------- CAMERA / PROCESSING ----------------
WIDTH = 640
HEIGHT = 480
CAMERA_FORMAT = "RGB888"
BLUR_SIZE = 5
DIFF_THRESHOLD = 30  # Lower threshold validated by the user in low-light testing
MIN_CHANGED_AREA = 60
MORPH_KERNEL_SIZE = 3

# The MAD map raises the local threshold slightly where the training sequence
# showed camera noise / transient variation. This is capped to avoid hiding cars.
MAD_THRESHOLD_GAIN = 0.45
MAD_THRESHOLD_MAX = 12

# ---------------- PERFORMANCE ----------------
DISPLAY_FPS = 15.0
MASK_SAVE_INTERVAL = 60

# CSV logging is event-driven instead of writing every processed frame.
# A row is written when at least one inbound road has non-zero detected
# occupancy, then only when a logged density changes meaningfully.
LOG_MIN_DETECTION_PERCENT = float(os.environ.get("LOG_MIN_DETECTION_PERCENT", "0.0"))
LOG_DENSITY_CHANGE_THRESHOLD_PP = float(
    os.environ.get("LOG_DENSITY_CHANGE_THRESHOLD_PP", "0.20")
)
LOG_MIN_INTERVAL_SECONDS = float(os.environ.get("LOG_MIN_INTERVAL_SECONDS", "1.0"))
# Periodic self-correction. The camera keeps the current references active while
# collecting a short rolling window in RAM and reconstructing candidates in a
# background worker.
AUTO_REFRESH_ENABLED = os.environ.get("AUTO_REFRESH_ENABLED", "1") == "1"
AUTO_REFRESH_INTERVAL_SECONDS = float(os.environ.get("AUTO_REFRESH_INTERVAL_SECONDS", "600"))
AUTO_REFRESH_INITIAL_DELAY_SECONDS = float(os.environ.get("AUTO_REFRESH_INITIAL_DELAY_SECONDS", "300"))
AUTO_REFRESH_RETRY_SECONDS = 120.0
REFRESH_SAMPLE_INTERVAL_SECONDS = 1.5
REFRESH_SAMPLE_COUNT = 5                 # ordinary/manual maintenance refresh window
REFRESH_MIN_SAMPLES = min(8, REFRESH_SAMPLE_COUNT)  # early-stop minimum never exceeds target
REFRESH_MIN_VALID_OBSERVATIONS = 5        # upper bound; reduced for short windows in the median builder
REFRESH_MIN_VALID_FRACTION = 0.60         # require a majority of the captured frames, not every frame

# First-run / incompatible-ROI bootstrap is a dedicated capture mode. It uses
# more temporally spaced samples than a normal maintenance refresh, and it is
# independent of AUTO_REFRESH_ENABLED. A legacy full-frame empty_reference.png
# is NOT a valid inbound-lane background and must never suppress this bootstrap.
AUTO_INITIAL_BAKE_ENABLED = os.environ.get("AUTO_INITIAL_BAKE_ENABLED", "1") == "1"
FORCE_INITIAL_BAKE = os.environ.get("FORCE_INITIAL_BAKE", "0") == "1"
INITIAL_BOOTSTRAP_SAMPLE_COUNT = max(5, int(os.environ.get("INITIAL_BOOTSTRAP_SAMPLE_COUNT", "15")))
INITIAL_BOOTSTRAP_SAMPLE_INTERVAL_SECONDS = max(
    0.2, float(os.environ.get("INITIAL_BOOTSTRAP_SAMPLE_INTERVAL_SECONDS", "0.5"))
)
INITIAL_BOOTSTRAP_MIN_SAMPLES = max(
    5, min(INITIAL_BOOTSTRAP_SAMPLE_COUNT, int(os.environ.get("INITIAL_BOOTSTRAP_MIN_SAMPLES", "9")))
)
INITIAL_BOOTSTRAP_RETRY_SECONDS = max(
    5.0, float(os.environ.get("INITIAL_BOOTSTRAP_RETRY_SECONDS", "20"))
)
REFRESH_STABILITY_THRESHOLD = 16          # difference after global offset correction
REFRESH_MAX_BRIGHTNESS_SHIFT = 40         # robust per-ROI offset clamp

# Each road keeps up to ten lighting/background variants. A newly baked
# candidate replaces its closest existing variant when cosine similarity
# is at least this value; otherwise it becomes a separate variant.
MAX_REFERENCES_PER_ROAD = 50  # retain compatibility with existing V5.3.x banks
REFERENCE_BANK_COSINE_THRESHOLD = 0.985
REFERENCE_SWITCH_MARGIN = 0.0100
# A just-installed (or just-restored) bank variant must actually be used by the
# occupancy pipeline. Prevent the per-frame cosine selector from immediately
# switching back to an older entry because of vehicles/noise in the live ROI.
REFERENCE_POST_REFRESH_HOLD_SECONDS = 30.0
REFERENCE_STARTUP_HOLD_SECONDS = 10.0
REFERENCE_SWITCH_PERSISTENCE_SECONDS = 3.0
REFERENCE_SWITCH_DIAGNOSTIC_INTERVAL_SECONDS = 5.0
REFERENCE_HISTOGRAM_BINS = 16
REFRESH_MIN_COVERAGE_PERCENT = 30.0       # minimum ROI pixels observed often enough
REFRESH_MAX_P90_MAD = 55.0                # reject severely unstable candidate models
BRIGHTNESS_COMPENSATION_LIMIT = 25        # runtime per-ROI compensation

# Road-specific refresh trigger: when one road's occupancy remains within this
# tolerance for the configured duration, refresh ONLY that road's reference.
# Values are percentage points of ROI occupancy, not relative percentages.
# TEST MODE: shorter trigger so the automatic density path can be verified quickly.
# Increase this to 30.0 or 60.0 after testing on the physical model.
ROAD_DENSITY_STABLE_SECONDS = float(os.environ.get("ROAD_DENSITY_STABLE_SECONDS", "5.0"))
ROAD_DENSITY_CHANGE_EPSILON_PP = float(os.environ.get("ROAD_DENSITY_CHANGE_EPSILON_PP", "0.75"))
ROAD_DENSITY_MIN_OCCUPANCY_PERCENT = float(os.environ.get("ROAD_DENSITY_MIN_OCCUPANCY_PERCENT", "0.20"))
ROAD_DENSITY_EMA_ALPHA = float(os.environ.get("ROAD_DENSITY_EMA_ALPHA", "0.15"))
ROAD_DENSITY_DIAGNOSTIC_INTERVAL_SECONDS = 1.0
ROAD_STABILITY_REFRESH_COOLDOWN_SECONDS = float(os.environ.get("ROAD_STABILITY_REFRESH_COOLDOWN_SECONDS", "30.0"))

# Road-local lighting-shift detection. Unlike the master sentinel, this examines
# the road polygons themselves, so a street light illuminating only the model
# roads can trigger a targeted re-bake.
ROAD_LIGHTING_CHECK_INTERVAL_SECONDS = 0.5
# More sensitive test settings. The detector reports measurements every 5s so
# we can distinguish a missed trigger from a rejected refresh.
ROAD_LIGHTING_PERSISTENCE_SECONDS = float(os.environ.get("ROAD_LIGHTING_PERSISTENCE_SECONDS", "1.5"))
ROAD_LIGHTING_COOLDOWN_SECONDS = float(os.environ.get("ROAD_LIGHTING_COOLDOWN_SECONDS", "30.0"))
ROAD_LIGHTING_GRID_ROWS = 4
ROAD_LIGHTING_GRID_COLS = 4
ROAD_LIGHTING_TILE_SHIFT_THRESHOLD = float(os.environ.get("ROAD_LIGHTING_TILE_SHIFT_THRESHOLD", "5.0"))
ROAD_LIGHTING_MIN_CHANGED_TILE_RATIO = float(os.environ.get("ROAD_LIGHTING_MIN_CHANGED_TILE_RATIO", "0.20"))
ROAD_LIGHTING_MIN_ABS_SHIFT = float(os.environ.get("ROAD_LIGHTING_MIN_ABS_SHIFT", "4.0"))
ROAD_LIGHTING_DIAGNOSTIC_INTERVAL_SECONDS = 5.0

# During a lighting-triggered bake, allow a smooth spatial illumination field
# to explain persistent changes relative to the old reference. This prevents
# a new light level from being rejected as foreground merely because it differs
# from the previous lighting condition. Sharp local objects remain filtered by
# the residual from this smooth field.
REFRESH_ILLUMINATION_SMOOTH_SIGMA = 14.0
REFRESH_ILLUMINATION_RESIDUAL_THRESHOLD = 18.0

# Full-frame master reference monitors ONLY pixels outside the four road ROIs.
# It is not used for occupancy; it is an illumination-change sentinel.
MASTER_BOOTSTRAP_FRAMES = 20
MASTER_MAX_PIXEL_MAD = 32
MASTER_MIN_SENTINEL_COVERAGE_PERCENT = 50.0
SENTINEL_PIXEL_CHANGE_THRESHOLD = 14
SENTINEL_GLOBAL_SHIFT_THRESHOLD = 8.0
SENTINEL_SPATIAL_CHANGE_RATIO = 0.18
SENTINEL_TILE_CHANGE_RATIO = 0.25
SENTINEL_GLOBAL_TILE_RATIO = 0.55
SENTINEL_PERSISTENCE_SECONDS = 1.2
SENTINEL_EVALUATION_INTERVAL_SECONDS = 0.5  # check twice per second to limit Pi CPU load
SENTINEL_COOLDOWN_SECONDS = 180.0
SENTINEL_GRID_ROWS = 8
SENTINEL_GRID_COLS = 8

# Video encoding can be expensive on the Pi. Enable only when needed:
# ENABLE_VIDEO_RECORDING=1 python3 camera_difference_quadrants_adaptive.py
ENABLE_VIDEO_RECORDING = os.environ.get("ENABLE_VIDEO_RECORDING", "0") == "1"

# ---------------- PATHS ----------------
WINDOW_NAME = "Raspberry Pi - ROI Traffic Occupancy"
# Keep all references tied to this script, not the shell's current directory.
# This prevents baking in one output_difference folder and loading from another
# when the script is launched via an absolute path, service, desktop shortcut, etc.
SCRIPT_DIR = Path(__file__).resolve().parent
OUTPUT_DIR = SCRIPT_DIR / "output_difference"
REFERENCE_PATH = OUTPUT_DIR / "empty_reference.png"  # legacy bootstrap only
CONFIG_PATH = OUTPUT_DIR / "camera_config.json"
ROAD_REFERENCES_DIR = OUTPUT_DIR / "road_references"
LEGACY_REFERENCES_DIR = OUTPUT_DIR / "references"
SAMPLE_ROOT = OUTPUT_DIR / "reference_samples"
LOG_PATH = OUTPUT_DIR / "occupancy_log.csv"
VIDEO_PATH = OUTPUT_DIR / "annotated_difference_roi.mp4"
MASK_PATH = OUTPUT_DIR / "latest_difference_mask.png"
MASTER_REFERENCE_PATH = OUTPUT_DIR / "master_reference.npz"
CAMERA_REGISTRATION_PATH = OUTPUT_DIR / "camera_registration.npz"

# Camera movement detection uses ORB feature correspondences and a RANSAC
# homography. Detection is intentionally conservative: a candidate transform
# must be well-supported and repeat consistently before it changes any ROI.
CAMERA_REGISTRATION_ENABLED = os.environ.get("CAMERA_REGISTRATION_ENABLED", "1") == "1"
CAMERA_REGISTRATION_INTERVAL_SECONDS = float(os.environ.get("CAMERA_REGISTRATION_INTERVAL_SECONDS", "1.0"))
CAMERA_REGISTRATION_DIAGNOSTIC_INTERVAL_SECONDS = 5.0
# V5.3.8.1 uses more tolerant registration gates. All values remain
# configurable so they can be tuned on the physical camera without editing code.
CAMERA_REGISTRATION_FEATURES = int(os.environ.get("CAMERA_REGISTRATION_FEATURES", "2200"))
CAMERA_REGISTRATION_MIN_MATCHES = int(os.environ.get("CAMERA_REGISTRATION_MIN_MATCHES", "16"))
CAMERA_REGISTRATION_MIN_INLIERS = int(os.environ.get("CAMERA_REGISTRATION_MIN_INLIERS", "12"))
CAMERA_REGISTRATION_MIN_INLIER_RATIO = float(os.environ.get("CAMERA_REGISTRATION_MIN_INLIER_RATIO", "0.25"))
CAMERA_REGISTRATION_RANSAC_REPROJECTION_PX = float(os.environ.get("CAMERA_REGISTRATION_RANSAC_REPROJECTION_PX", "4.0"))
CAMERA_REGISTRATION_MAX_MEDIAN_REPROJECTION_PX = float(os.environ.get("CAMERA_REGISTRATION_MAX_MEDIAN_REPROJECTION_PX", "3.5"))
CAMERA_REGISTRATION_MIN_ROI_SHIFT_PX = float(os.environ.get("CAMERA_REGISTRATION_MIN_ROI_SHIFT_PX", "6.0"))
CAMERA_REGISTRATION_MIN_MAX_SHIFT_PX = float(os.environ.get("CAMERA_REGISTRATION_MIN_MAX_SHIFT_PX", "12.0"))
CAMERA_REGISTRATION_CONSISTENCY_PX = float(os.environ.get("CAMERA_REGISTRATION_CONSISTENCY_PX", "2.5"))
CAMERA_REGISTRATION_STABLE_CHECKS = int(os.environ.get("CAMERA_REGISTRATION_STABLE_CHECKS", "3"))
CAMERA_REGISTRATION_FRAME_MARGIN_PX = float(os.environ.get("CAMERA_REGISTRATION_FRAME_MARGIN_PX", "35.0"))
CAMERA_REGISTRATION_MIN_AREA_RATIO = float(os.environ.get("CAMERA_REGISTRATION_MIN_AREA_RATIO", "0.35"))
CAMERA_REGISTRATION_MAX_AREA_RATIO = float(os.environ.get("CAMERA_REGISTRATION_MAX_AREA_RATIO", "2.20"))
CAMERA_REGISTRATION_MATCH_RATIO = float(os.environ.get("CAMERA_REGISTRATION_MATCH_RATIO", "0.82"))
CAMERA_REGISTRATION_CLAHE_ENABLED = os.environ.get("CAMERA_REGISTRATION_CLAHE_ENABLED", "1") == "1"
CAMERA_REGISTRATION_ANCHOR_FRAMES = 5
# Registration features are extracted only from the calibrated road-surface
# corridors. This avoids letting elevated wires, rails, cables and other objects
# bias a homography that should describe the planar road surface.
CAMERA_REGISTRATION_FEATURE_MASK_ERODE_PX = int(os.environ.get("CAMERA_REGISTRATION_FEATURE_MASK_ERODE_PX", "3"))
CAMERA_REGISTRATION_JUNCTION_EXCLUSION_RADIUS_PX = int(os.environ.get("CAMERA_REGISTRATION_JUNCTION_EXCLUSION_RADIUS_PX", "42"))
CAMERA_REGISTRATION_MIN_SUPPORTED_ROADS = int(os.environ.get("CAMERA_REGISTRATION_MIN_SUPPORTED_ROADS", "2"))
CAMERA_REGISTRATION_MIN_INLIERS_PER_ROAD = int(os.environ.get("CAMERA_REGISTRATION_MIN_INLIERS_PER_ROAD", "3"))
# If the homography itself is reliable but transformed corners fail geometry
# validation (for example, one corridor extends beyond the camera frame), use
# its clipped polygons only as guides for a fresh image-based road-edge refit.
# Weak/ambiguous homographies never invoke this fallback.
CAMERA_AUTO_ROI_ON_GEOMETRY_REJECT = os.environ.get("CAMERA_AUTO_ROI_ON_GEOMETRY_REJECT", "1") == "1"
CAMERA_AUTO_ROI_MAX_GUIDE_OVERSHOOT_PX = float(os.environ.get("CAMERA_AUTO_ROI_MAX_GUIDE_OVERSHOOT_PX", "120"))
CAMERA_AUTO_ROI_MIN_GUIDE_AREA_PX = float(os.environ.get("CAMERA_AUTO_ROI_MIN_GUIDE_AREA_PX", "700"))

# Occupancy is measured only on the inbound half of each road corridor.
# `left`/`right` are relative to a driver travelling from the outer road end
# toward the central junction. The default is left-hand traffic (India).
INBOUND_LANE_ROI_ENABLED = os.environ.get("INBOUND_LANE_ROI_ENABLED", "1") == "1"
INBOUND_LANE_DEFAULT_SIDE = os.environ.get("INBOUND_LANE_DEFAULT_SIDE", "left").strip().lower()
INBOUND_LANE_DIVIDER_GAP_FRACTION = float(os.environ.get("INBOUND_LANE_DIVIDER_GAP_FRACTION", "0.03"))
INBOUND_LANE_MIN_AREA_RATIO = float(os.environ.get("INBOUND_LANE_MIN_AREA_RATIO", "0.30"))
INBOUND_LANE_MAX_AREA_RATIO = float(os.environ.get("INBOUND_LANE_MAX_AREA_RATIO", "0.70"))

ROAD_NAMES = ("approach_1", "approach_2", "approach_3", "approach_4")
# Independent road ROI reconstruction jobs run concurrently after the shared
# camera sample window has completed. Default: one worker per road on the Pi 5.
try:
    ROAD_BAKE_WORKERS = max(1, min(len(ROAD_NAMES), int(os.environ.get("ROAD_BAKE_WORKERS", "4"))))
except ValueError:
    ROAD_BAKE_WORKERS = len(ROAD_NAMES)
LABEL_POSITIONS = {
    "approach_1": (10, 150),
    "approach_2": (WIDTH - 190, 150),
    "approach_3": (10, HEIGHT - 20),
    "approach_4": (WIDTH - 190, HEIGHT - 20),
}


def camera_frame(camera):
    """Capture and normalize a frame to HxWx3 for OpenCV."""
    frame = camera.capture_array()
    if frame is None:
        raise RuntimeError("Camera returned an empty frame")
    if frame.ndim == 2:
        frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
    elif frame.ndim == 3 and frame.shape[2] == 4:
        frame = cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)
    elif frame.ndim != 3 or frame.shape[2] != 3:
        raise RuntimeError(f"Unexpected camera frame shape: {frame.shape}")
    if frame.shape[:2] != (HEIGHT, WIDTH):
        frame = cv2.resize(frame, (WIDTH, HEIGHT))
    # Preserve the same established OpenCV convention as the existing Pi script.
    return np.ascontiguousarray(frame)


def preprocess(frame):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    return cv2.GaussianBlur(gray, (BLUR_SIZE, BLUR_SIZE), 0)


def load_road_polygons(config_path=CONFIG_PATH):
    if not config_path.exists():
        raise FileNotFoundError(
            f"Road calibration file not found: {config_path.resolve()}. "
            "Run calibrate_roads_clean.py and save all four approaches first."
        )
    try:
        data = json.loads(config_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"Cannot read {config_path}: {exc}") from exc

    roads_data = data.get("roads") if isinstance(data, dict) else None
    if not isinstance(roads_data, dict):
        raise ValueError("camera_config.json must contain a top-level 'roads' object")

    polygons = {}
    for name in ROAD_NAMES:
        points = roads_data.get(name)
        if not isinstance(points, list) or len(points) < 3:
            raise ValueError(f"Missing or invalid polygon for {name}")
        polygon = np.asarray(points, dtype=np.int32)
        if polygon.ndim != 2 or polygon.shape[1] != 2 or len(polygon) < 3:
            raise ValueError(f"Invalid polygon shape for {name}: {polygon.shape}")
        if ((polygon[:, 0] < 0).any() or (polygon[:, 0] >= WIDTH).any()
                or (polygon[:, 1] < 0).any() or (polygon[:, 1] >= HEIGHT).any()):
            raise ValueError(f"Polygon {name} has coordinates outside {WIDTH}x{HEIGHT}")
        polygons[name] = polygon
    print(f"Loaded full road-corridor polygons from {config_path.resolve()}")
    return polygons


def load_inbound_lane_settings(config_path=CONFIG_PATH):
    """Load per-approach traffic-side settings from camera_config.json.

    Config format (optional):
      "traffic_lane_roi": {
        "enabled": true,
        "divider_gap_fraction": 0.03,
        "inbound_side_by_road": {
          "approach_1": "left", ...
        }
      }
    Missing values default to left-hand traffic, appropriate for India.
    """
    settings = {
        "enabled": INBOUND_LANE_ROI_ENABLED,
        "divider_gap_fraction": float(np.clip(INBOUND_LANE_DIVIDER_GAP_FRACTION, 0.0, 0.20)),
        "inbound_side_by_road": {name: INBOUND_LANE_DEFAULT_SIDE for name in ROAD_NAMES},
    }
    if not config_path.exists():
        return settings
    try:
        data = json.loads(config_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return settings
    saved = data.get("traffic_lane_roi", {}) if isinstance(data, dict) else {}
    if isinstance(saved, dict):
        if "enabled" in saved and "INBOUND_LANE_ROI_ENABLED" not in os.environ:
            settings["enabled"] = bool(saved["enabled"])
        if "divider_gap_fraction" in saved:
            try:
                settings["divider_gap_fraction"] = float(np.clip(
                    float(saved["divider_gap_fraction"]), 0.0, 0.20
                ))
            except (TypeError, ValueError):
                pass
        sides = saved.get("inbound_side_by_road", {})
        if isinstance(sides, dict):
            for name in ROAD_NAMES:
                side = str(sides.get(name, settings["inbound_side_by_road"][name])).lower()
                if side in ("left", "right"):
                    settings["inbound_side_by_road"][name] = side
    return settings


def _quad_from_corridor(polygon, road_name):
    """Return a convex four-corner corridor polygon, simplifying near-collinear clicks."""
    points = np.asarray(polygon, dtype=np.float32).reshape(-1, 1, 2)
    if len(points) != 4:
        perimeter = cv2.arcLength(points, True)
        approx = cv2.approxPolyDP(points, max(1.0, 0.012 * perimeter), True)
        if len(approx) == 4:
            points = approx.astype(np.float32)
        else:
            raise ValueError(
                f"{road_name} has {len(points)} corners; inbound-lane splitting needs "
                "a four-corner road corridor. Please redraw it using the four road-edge corners."
            )
    quad = points.reshape(4, 2)
    if not cv2.isContourConvex(np.round(quad).astype(np.int32)):
        raise ValueError(f"{road_name} corridor is not a convex quadrilateral")
    return quad


def estimate_junction_center(corridor_polygons):
    """Estimate the centre from the four closest ends of the road corridors."""
    import itertools
    midpoints = {}
    for name in ROAD_NAMES:
        quad = _quad_from_corridor(corridor_polygons[name], name)
        lengths = np.linalg.norm(np.roll(quad, -1, axis=0) - quad, axis=1)
        short_edge = 0 if (lengths[0] + lengths[2]) <= (lengths[1] + lengths[3]) else 1
        opposite = (short_edge + 2) % 4
        midpoints[name] = (
            (quad[short_edge] + quad[(short_edge + 1) % 4]) / 2.0,
            (quad[opposite] + quad[(opposite + 1) % 4]) / 2.0,
        )
    best_points = None
    best_cost = float("inf")
    for choices in itertools.product((0, 1), repeat=len(ROAD_NAMES)):
        selected = np.stack([midpoints[name][choices[i]] for i, name in enumerate(ROAD_NAMES)])
        centre = selected.mean(axis=0)
        cost = float(np.mean(np.sum((selected - centre) ** 2, axis=1)))
        if cost < best_cost:
            best_cost = cost
            best_points = selected
    return np.mean(best_points, axis=0)


def derive_inbound_lane_polygons(corridor_polygons, settings=None):
    """Split each full road corridor into only the inbound half-lane.

    The four approach polygons are quadrilaterals. Their two short opposite
    edges are treated as the inner (junction-side) and outer (far-side) ends.
    The junction-side end of each road is found as the tightest cluster among
    the 2^4 possible endpoint combinations. The inbound side is then selected
    relative to travel from the outer end toward the junction.

    In image coordinates, the left normal of a travel vector (dx,dy) is
    (dy,-dx), because image y increases downward.
    """
    settings = settings or load_inbound_lane_settings()
    if not settings.get("enabled", True):
        return {name: np.asarray(corridor_polygons[name], dtype=np.int32).copy()
                for name in ROAD_NAMES}, {}

    quads = {name: _quad_from_corridor(corridor_polygons[name], name) for name in ROAD_NAMES}
    end_pairs = {}
    end_midpoints = {}
    for name, quad in quads.items():
        edge_lengths = np.linalg.norm(np.roll(quad, -1, axis=0) - quad, axis=1)
        pair_a = float(edge_lengths[0] + edge_lengths[2])
        pair_b = float(edge_lengths[1] + edge_lengths[3])
        if abs(pair_a - pair_b) < 1e-4:
            raise ValueError(f"{name}: cannot distinguish road-width ends from road-length sides")
        short_edge = 0 if pair_a < pair_b else 1
        opposite_edge = (short_edge + 2) % 4
        end_pairs[name] = (short_edge, opposite_edge)
        end_midpoints[name] = (
            (quad[short_edge] + quad[(short_edge + 1) % 4]) / 2.0,
            (quad[opposite_edge] + quad[(opposite_edge + 1) % 4]) / 2.0,
        )

    # Pick one endpoint per approach. The four junction-side endpoints should
    # form a compact cluster around the central intersection; outer endpoints
    # are widely separated. Enumerating only 16 combinations is inexpensive.
    import itertools
    best_choice = None
    best_cost = float("inf")
    for choices in itertools.product((0, 1), repeat=len(ROAD_NAMES)):
        points = np.stack([end_midpoints[name][choices[i]] for i, name in enumerate(ROAD_NAMES)])
        center = points.mean(axis=0)
        cost = float(np.mean(np.sum((points - center) ** 2, axis=1)))
        if cost < best_cost:
            best_cost = cost
            best_choice = choices

    lane_polygons = {}
    diagnostics = {"junction_center": np.mean([
        end_midpoints[name][best_choice[i]] for i, name in enumerate(ROAD_NAMES)
    ], axis=0).tolist(), "roads": {}}
    gap = float(np.clip(settings.get("divider_gap_fraction", 0.03), 0.0, 0.20))
    side_map = settings.get("inbound_side_by_road", {})

    for index, name in enumerate(ROAD_NAMES):
        quad = quads[name]
        inner_edge, outer_edge = end_pairs[name]
        if best_choice[index] == 1:
            inner_edge, outer_edge = outer_edge, inner_edge

        inner_mid = (quad[inner_edge] + quad[(inner_edge + 1) % 4]) / 2.0
        outer_mid = (quad[outer_edge] + quad[(outer_edge + 1) % 4]) / 2.0
        travel = inner_mid - outer_mid
        travel_norm = float(np.linalg.norm(travel))
        if travel_norm < 10.0:
            raise ValueError(f"{name}: road direction is too short to derive inbound lane")
        left_normal = np.asarray([travel[1], -travel[0]], dtype=np.float32) / travel_norm

        # The two longitudinal road boundaries connect the end-cap vertices.
        inner_a = quad[(inner_edge + 1) % 4]
        outer_a = quad[(inner_edge + 2) % 4]
        inner_b = quad[inner_edge]
        outer_b = quad[(inner_edge + 3) % 4]
        midline_mid = (inner_mid + outer_mid) / 2.0
        side_a_mid = (inner_a + outer_a) / 2.0
        side_b_mid = (inner_b + outer_b) / 2.0
        side_a_score = float(np.dot(side_a_mid - midline_mid, left_normal))
        side_b_score = float(np.dot(side_b_mid - midline_mid, left_normal))

        side = str(side_map.get(name, INBOUND_LANE_DEFAULT_SIDE)).lower()
        if side not in ("left", "right"):
            raise ValueError(f"{name}: inbound side must be 'left' or 'right', got {side!r}")
        choose_a = side_a_score >= side_b_score if side == "left" else side_a_score < side_b_score
        if choose_a:
            inner_boundary, outer_boundary = inner_a, outer_a
            chosen_score = side_a_score
        else:
            inner_boundary, outer_boundary = inner_b, outer_b
            chosen_score = side_b_score

        # Move the lane divider a small fraction into the selected inbound half.
        # This leaves a safety strip and avoids the outbound lane contributing
        # occupancy around the centreline/shared markings.
        inner_divider = inner_mid + gap * (inner_boundary - inner_mid)
        outer_divider = outer_mid + gap * (outer_boundary - outer_mid)
        lane = np.round(np.stack([
            inner_divider, inner_boundary, outer_boundary, outer_divider
        ])).astype(np.int32)
        full_area = abs(float(cv2.contourArea(quad.astype(np.float32))))
        lane_area = abs(float(cv2.contourArea(lane.astype(np.float32))))
        ratio = lane_area / max(full_area, 1.0)
        if not (INBOUND_LANE_MIN_AREA_RATIO <= ratio <= INBOUND_LANE_MAX_AREA_RATIO):
            raise ValueError(
                f"{name}: derived inbound lane area is {ratio:.2f} of corridor; "
                "check the four clicked corridor corners and inbound side."
            )
        if not cv2.isContourConvex(lane):
            raise ValueError(f"{name}: derived inbound lane is not convex")
        lane_polygons[name] = lane
        diagnostics["roads"][name] = {
            "inbound_side": side,
            "area_ratio": ratio,
            "left_side_score": side_a_score,
            "right_side_score": side_b_score,
        }

    print("[ROI-LANE] Derived inbound-only lane polygons:")
    for name in ROAD_NAMES:
        info = diagnostics["roads"][name]
        print(f"[ROI-LANE] {name}: side={info['inbound_side']} "
              f"area={info['area_ratio'] * 100:.1f}% of full corridor")
    return lane_polygons, diagnostics


def create_roi_geometry(road_polygons):
    """Precompute each road's tight bounding box and local binary mask."""
    geometry = {}
    for name, polygon in road_polygons.items():
        full_mask = np.zeros((HEIGHT, WIDTH), dtype=np.uint8)
        cv2.fillPoly(full_mask, [polygon], 255)
        x, y, w, h = cv2.boundingRect(polygon)
        local_mask = full_mask[y:y + h, x:x + w].copy()
        area = int(cv2.countNonZero(local_mask))
        if area < 100:
            raise ValueError(f"Road mask {name} is unexpectedly small ({area} pixels)")
        geometry[name] = {
            "bbox": (int(x), int(y), int(w), int(h)),
            "mask": local_mask,
            "area": area,
            "polygon": polygon,
        }
    return geometry


def roi_mask_digest(mask):
    """Stable fingerprint of an ROI mask; prevents reusing banks for old lane geometry."""
    binary = np.ascontiguousarray((np.asarray(mask) > 0).astype(np.uint8))
    return hashlib.sha1(binary.tobytes()).hexdigest()


def archive_obsolete_road_reference_banks():
    """Move old-coordinate ROI banks out of the live directory before re-baking.

    Keeping them under a timestamped backup avoids accidental startup loading if
    the process is interrupted between writing the new camera_config and finishing
    the new four-road bake. The active road_references directory is left empty.
    """
    if not ROAD_REFERENCES_DIR.exists():
        return None
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    backup_dir = OUTPUT_DIR / "camera_movement_reference_backups" / timestamp
    archived = []
    for road in ROAD_NAMES:
        source = ROAD_REFERENCES_DIR / f"{road}.npz"
        if not source.exists():
            continue
        backup_dir.mkdir(parents=True, exist_ok=True)
        destination = backup_dir / source.name
        shutil.copy2(source, destination)
        source.unlink()
        archived.append(destination)
    if archived:
        print(
            f"[CAMERA] Archived {len(archived)} old-coordinate road banks to "
            f"{backup_dir.resolve()} and removed them from the live reference directory."
        )
    return backup_dir if archived else None


def archive_reference_banks_for_forced_initial_bake():
    """Back up compatible banks before an explicitly forced fresh bootstrap."""
    if not ROAD_REFERENCES_DIR.exists():
        return None
    existing = [ROAD_REFERENCES_DIR / f"{road}.npz" for road in ROAD_NAMES]
    existing = [path for path in existing if path.exists()]
    if not existing:
        return None
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    backup_dir = OUTPUT_DIR / "reference_backups_before_forced_initial_bake" / timestamp
    backup_dir.mkdir(parents=True, exist_ok=True)
    for source in existing:
        shutil.copy2(source, backup_dir / source.name)
        source.unlink()
    print(
        f"[BOOTSTRAP] Archived {len(existing)} previous road bank(s) to "
        f"{backup_dir.resolve()} before forced fresh initialization."
    )
    return backup_dir


def save_road_polygons(road_polygons, config_path=CONFIG_PATH, lane_settings=None):
    """Atomically persist full-road polygons and optional inbound-lane settings."""
    try:
        data = json.loads(config_path.read_text(encoding="utf-8")) if config_path.exists() else {}
    except (OSError, json.JSONDecodeError) as exc:
        raise RuntimeError(f"Cannot preserve existing camera config: {exc}") from exc
    if not isinstance(data, dict):
        data = {}
    data["roads"] = {
        name: np.asarray(road_polygons[name], dtype=np.int32).tolist()
        for name in ROAD_NAMES
    }
    data["camera_roi_updated_at"] = datetime.now().isoformat(timespec="seconds")
    if lane_settings is not None:
        data["traffic_lane_roi"] = {
            "enabled": bool(lane_settings.get("enabled", True)),
            "divider_gap_fraction": float(np.clip(
                lane_settings.get("divider_gap_fraction", INBOUND_LANE_DIVIDER_GAP_FRACTION),
                0.0, 0.20,
            )),
            "inbound_side_by_road": {
                name: str(lane_settings.get("inbound_side_by_road", {}).get(
                    name, INBOUND_LANE_DEFAULT_SIDE
                )).lower()
                for name in ROAD_NAMES
            },
            "side_reference": (
                "left/right from the perspective of a driver travelling from the "
                "outer end toward the central junction"
            ),
        }
    else:
        data.setdefault("traffic_lane_roi", {
            "enabled": INBOUND_LANE_ROI_ENABLED,
            "divider_gap_fraction": float(np.clip(INBOUND_LANE_DIVIDER_GAP_FRACTION, 0.0, 0.20)),
            "inbound_side_by_road": {name: INBOUND_LANE_DEFAULT_SIDE for name in ROAD_NAMES},
            "side_reference": "left/right from the perspective of a driver travelling toward the central junction",
        })
    temp_path = config_path.with_name(config_path.stem + ".tmp" + config_path.suffix)
    temp_path.write_text(json.dumps(data, indent=2), encoding="utf-8")
    if config_path.exists():
        backup_path = config_path.with_suffix(config_path.suffix + ".bak")
        shutil.copy2(config_path, backup_path)
    os.replace(temp_path, config_path)


def make_manual_roi_regeneration_event(road_polygons):
    """Build a validated event for the operator-requested G-key ROI re-fit.

    The current full-road corridors are used only as guides for
    ``automatic_refit_corridors``. The refitter must rediscover all four road
    boundaries from the current camera pixels before anything is saved.
    """
    if not isinstance(road_polygons, dict) or set(road_polygons) != set(ROAD_NAMES):
        raise ValueError("Manual ROI regeneration requires all four current road corridors")

    guides = {}
    for name in ROAD_NAMES:
        points = np.asarray(road_polygons[name], dtype=np.float32)
        if points.shape != (4, 2) or not np.isfinite(points).all():
            raise ValueError(f"{name}: manual ROI guide must contain four finite corners")
        if (
            (points[:, 0] < 0).any() or (points[:, 0] >= WIDTH).any()
            or (points[:, 1] < 0).any() or (points[:, 1] >= HEIGHT).any()
        ):
            raise ValueError(f"{name}: current corridor guide is outside the camera frame")
        if not cv2.isContourConvex(np.round(points).astype(np.int32)):
            raise ValueError(f"{name}: current corridor guide is not convex")
        if abs(float(cv2.contourArea(points))) < 100:
            raise ValueError(f"{name}: current corridor guide is too small")
        guides[name] = np.round(points).astype(np.int32).copy()

    return {
        "polygons": guides,
        "requires_auto_roi_refit": True,
        "manual_geometry_refresh": True,
        "strict_validation_error": "operator requested a manual full-road geometry refresh",
        "median_roi_shift_px": 0.0,
        "max_roi_shift_px": 0.0,
        "inliers": 0,
        "matches": 0,
        "inlier_ratio": 1.0,
        "median_reprojection_error_px": 0.0,
    }


def camera_motion_exceeds_recalibration_deadband(median_roi_shift_px, max_roi_shift_px):
    """True only for a meaningful, persistent camera displacement.

    The two thresholds are ORed: broad movement is caught by the median
    threshold; a more local perspective movement can be caught by the maximum.
    """
    return (
        float(median_roi_shift_px) >= CAMERA_REGISTRATION_MIN_ROI_SHIFT_PX
        or float(max_roi_shift_px) >= CAMERA_REGISTRATION_MIN_MAX_SHIFT_PX
    )


def should_regenerate_roi_geometry_from_image(movement):
    """Image-refit only when explicitly requested or strict geometry is rejected.

    Ordinary high-confidence homography movements preserve the manually authored
    quadrilateral shape and merely transform its four vertices.
    """
    return bool(
        movement.get("manual_geometry_refresh")
        or movement.get("requires_auto_roi_refit")
    )


class CameraMovementROITracker:
    """Estimate camera-view movement and transform calibrated ROIs.

    ORB features are matched from a persistent anchor frame to the current frame.
    A RANSAC homography maps anchor-image coordinates to current-image coordinates.
    The returned polygons remain provisional until the caller applies them and
    starts a fresh all-road reference bake.

    This is suitable for small-to-moderate viewpoint changes over a mostly planar
    miniature intersection. It deliberately refuses weak/ambiguous estimates.
    """

    def __init__(self, registration_path=CAMERA_REGISTRATION_PATH):
        self.path = Path(registration_path)
        self.enabled = CAMERA_REGISTRATION_ENABLED
        self.orb = cv2.ORB_create(
            nfeatures=CAMERA_REGISTRATION_FEATURES,
            scaleFactor=1.2,
            nlevels=8,
            edgeThreshold=15,
            fastThreshold=10,
        )
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=False)
        self.feature_clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        self.anchor_gray = None
        self.anchor_polygons = None
        self.anchor_keypoints = None
        self.anchor_descriptors = None
        self.anchor_feature_mask = None
        self.last_road_inlier_counts = {name: 0 for name in ROAD_NAMES}
        self.last_check = 0.0
        self.last_diagnostic = 0.0
        self.pending_points = None
        self.pending_hits = 0
        # Separate confirmation state for a high-confidence homography whose
        # transformed polygons are geometrically rejected. This route asks the
        # image-based auto-ROI fitter to regenerate the four road corridors.
        self.recovery_pending_points = None
        self.recovery_pending_hits = 0
        self.status = "DISABLED" if not self.enabled else "INITIALIZING"
        self.last_metrics = {
            "keypoints": 0,
            "matches": 0,
            "inliers": 0,
            "inlier_ratio": 0.0,
            "median_error": 0.0,
            "roi_shift_px": 0.0,
            "max_shift_px": 0.0,
        }

    def _feature_image(self, gray):
        """Normalize local contrast before ORB so moderate lighting shifts
        do not destroy otherwise stable keypoint descriptors.
        """
        image = np.asarray(gray, dtype=np.uint8)
        if CAMERA_REGISTRATION_CLAHE_ENABLED:
            return self.feature_clahe.apply(image)
        return image

    @staticmethod
    def _polygons_json(polygons):
        serializable = {
            name: np.asarray(polygons[name], dtype=np.int32).tolist()
            for name in ROAD_NAMES
        }
        return json.dumps(serializable, separators=(",", ":"))

    def _save_anchor(self):
        if self.anchor_gray is None or self.anchor_polygons is None:
            return
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temp_path = self.path.with_name(self.path.stem + ".tmp.npz")
        np.savez_compressed(
            temp_path,
            anchor_gray=self.anchor_gray.astype(np.uint8),
            polygons_json=np.asarray(self._polygons_json(self.anchor_polygons)),
            width=np.asarray(WIDTH, dtype=np.int32),
            height=np.asarray(HEIGHT, dtype=np.int32),
            updated_at=np.asarray(datetime.now().isoformat(timespec="seconds")),
            method=np.asarray("ORB+RANSAC homography"),
        )
        os.replace(temp_path, self.path)

    def _build_anchor_feature_mask(self):
        """Restrict reference keypoints to the planar calibrated road corridors."""
        mask = np.zeros((HEIGHT, WIDTH), dtype=np.uint8)
        for name in ROAD_NAMES:
            polygon = np.asarray(self.anchor_polygons[name], dtype=np.int32)
            cv2.fillPoly(mask, [polygon], 255)
        # The centre of this miniature junction contains raised wiring and a
        # breadboard. Exclude that non-planar clutter from homography features;
        # the camera transform should be driven by the flat road/table surface.
        try:
            junction = estimate_junction_center(self.anchor_polygons)
            radius = max(0, int(CAMERA_REGISTRATION_JUNCTION_EXCLUSION_RADIUS_PX))
            if radius:
                cv2.circle(mask, tuple(np.round(junction).astype(int)), radius, 0, -1)
        except (ValueError, KeyError):
            pass
        erode_px = max(0, int(CAMERA_REGISTRATION_FEATURE_MASK_ERODE_PX))
        if erode_px > 0:
            size = 2 * erode_px + 1
            kernel = np.ones((size, size), dtype=np.uint8)
            eroded = cv2.erode(mask, kernel, iterations=1)
            if cv2.countNonZero(eroded) >= 1200:
                mask = eroded
        self.anchor_feature_mask = mask
        return mask

    def _compute_anchor_features(self):
        feature_mask = self._build_anchor_feature_mask()
        self.anchor_keypoints, self.anchor_descriptors = self.orb.detectAndCompute(
            self._feature_image(self.anchor_gray), feature_mask
        )
        count = 0 if self.anchor_keypoints is None else len(self.anchor_keypoints)
        if self.anchor_descriptors is None or count < CAMERA_REGISTRATION_MIN_MATCHES:
            self.status = f"LOW ANCHOR FEATURES ({count})"
            print(
                f"[CAMERA] Warning: only {count} ORB features in anchor frame. "
                "Automatic camera movement recovery may be unavailable; "
                "consider adding ArUco markers or improving scene texture."
            )
        else:
            self.status = "LOCKED"
            print(
                f"[CAMERA] Registration anchor ready: {count} ORB features "
                "restricted to the four road-surface corridors."
            )

    def initialize(self, gray, polygons):
        """Load a compatible registration anchor or create a new one."""
        if not self.enabled:
            self.status = "DISABLED"
            return
        loaded = False
        if self.path.exists():
            try:
                with np.load(self.path, allow_pickle=False) as data:
                    stored_gray = data["anchor_gray"].astype(np.uint8, copy=True)
                    stored_polygons = json.loads(str(data["polygons_json"].item()))
                    stored_width = int(data["width"].item())
                    stored_height = int(data["height"].item())
                current_json = json.loads(self._polygons_json(polygons))
                if (
                    stored_gray.shape == (HEIGHT, WIDTH)
                    and stored_width == WIDTH
                    and stored_height == HEIGHT
                    and stored_polygons == current_json
                ):
                    self.anchor_gray = stored_gray
                    self.anchor_polygons = {
                        name: np.asarray(stored_polygons[name], dtype=np.int32)
                        for name in ROAD_NAMES
                    }
                    loaded = True
                    print(f"[CAMERA] Loaded persistent registration anchor: {self.path.resolve()}")
                else:
                    print("[CAMERA] Registration anchor does not match the current ROI config; creating a new anchor.")
            except (OSError, ValueError, KeyError, json.JSONDecodeError) as exc:
                print(f"[CAMERA] Could not load registration anchor ({exc}); creating a new one.")

        if not loaded:
            self.anchor_gray = np.asarray(gray, dtype=np.uint8).copy()
            self.anchor_polygons = {
                name: np.asarray(polygons[name], dtype=np.int32).copy()
                for name in ROAD_NAMES
            }
            self._save_anchor()
            print(f"[CAMERA] Created initial registration anchor: {self.path.resolve()}")

        self.pending_points = None
        self.pending_hits = 0
        self.recovery_pending_points = None
        self.recovery_pending_hits = 0
        self.last_check = 0.0
        self._compute_anchor_features()

    def reanchor(self, gray, polygons, save=True):
        """Accept a new camera coordinate system after ROI migration/rebaking."""
        self.anchor_gray = np.asarray(gray, dtype=np.uint8).copy()
        self.anchor_polygons = {
            name: np.asarray(polygons[name], dtype=np.int32).copy()
            for name in ROAD_NAMES
        }
        self.pending_points = None
        self.pending_hits = 0
        self.recovery_pending_points = None
        self.recovery_pending_hits = 0
        self.last_check = 0.0
        if save:
            self._save_anchor()
        self._compute_anchor_features()
        self.status = "REANCHORED"

    def _validate_transformed_polygons(self, homography):
        transformed = {}
        all_points = []
        for name in ROAD_NAMES:
            polygon = self.anchor_polygons[name].astype(np.float32).reshape(-1, 1, 2)
            new_points = cv2.perspectiveTransform(polygon, homography).reshape(-1, 2)
            if not np.isfinite(new_points).all():
                return None, None, "non-finite transformed coordinates"
            margin = CAMERA_REGISTRATION_FRAME_MARGIN_PX
            if (
                (new_points[:, 0] < -margin).any()
                or (new_points[:, 0] > WIDTH - 1 + margin).any()
                or (new_points[:, 1] < -margin).any()
                or (new_points[:, 1] > HEIGHT - 1 + margin).any()
            ):
                return None, None, f"{name} would move outside the camera frame"

            old_area = abs(float(cv2.contourArea(self.anchor_polygons[name].astype(np.float32))))
            new_area = abs(float(cv2.contourArea(new_points.astype(np.float32))))
            if old_area < 100 or new_area < 100:
                return None, None, f"{name} transformed polygon is too small"
            area_ratio = new_area / old_area
            if not (CAMERA_REGISTRATION_MIN_AREA_RATIO <= area_ratio <= CAMERA_REGISTRATION_MAX_AREA_RATIO):
                return None, None, (
                    f"{name} area scale {area_ratio:.2f} outside "
                    f"[{CAMERA_REGISTRATION_MIN_AREA_RATIO:.2f},"
                    f"{CAMERA_REGISTRATION_MAX_AREA_RATIO:.2f}]"
                )

            clipped = np.round(new_points).astype(np.int32)
            clipped[:, 0] = np.clip(clipped[:, 0], 0, WIDTH - 1)
            clipped[:, 1] = np.clip(clipped[:, 1], 0, HEIGHT - 1)
            clipped_area = abs(float(cv2.contourArea(clipped.astype(np.float32))))
            if clipped_area < 100:
                return None, None, f"{name} clipped polygon is too small"
            visible_fraction = clipped_area / max(new_area, 1.0)
            if visible_fraction < 0.30:
                return None, None, (
                    f"{name} only {visible_fraction * 100:.0f}% remains inside the frame"
                )
            transformed[name] = clipped
            all_points.append((self.anchor_polygons[name].astype(np.float32), new_points))

        old_flat = np.concatenate([item[0] for item in all_points], axis=0)
        new_flat = np.concatenate([item[1] for item in all_points], axis=0)
        shifts = np.linalg.norm(new_flat - old_flat, axis=1)
        return transformed, shifts, None

    def _build_auto_roi_recovery_guides(self, homography):
        """Clip transformed corridor guides for the image-based ROI refitter.

        These clipped polygons are NEVER installed as final ROIs. They only
        provide approximate junction/seed locations to automatic_refit_corridors,
        which must re-detect all four road edges from the current camera image.
        """
        frame_poly = np.asarray(
            [[0, 0], [WIDTH - 1, 0], [WIDTH - 1, HEIGHT - 1], [0, HEIGHT - 1]],
            dtype=np.float32,
        )
        guides = {}
        max_overshoot_seen = 0.0
        all_shifts = []

        for name in ROAD_NAMES:
            source = np.asarray(self.anchor_polygons[name], dtype=np.float32).reshape(-1, 1, 2)
            projected = cv2.perspectiveTransform(source, homography).reshape(-1, 2)
            if not np.isfinite(projected).all():
                return None, f"{name}: homography produced non-finite guide coordinates"
            all_shifts.extend(np.linalg.norm(
                projected - np.asarray(self.anchor_polygons[name], dtype=np.float32), axis=1
            ).tolist())

            overshoot = np.maximum(
                np.maximum(-projected[:, 0], projected[:, 0] - (WIDTH - 1)),
                np.maximum(-projected[:, 1], projected[:, 1] - (HEIGHT - 1)),
            )
            road_overshoot = float(max(0.0, np.max(overshoot)))
            max_overshoot_seen = max(max_overshoot_seen, road_overshoot)
            if road_overshoot > CAMERA_AUTO_ROI_MAX_GUIDE_OVERSHOOT_PX:
                return None, (
                    f"{name}: guide extends {road_overshoot:.1f}px beyond frame "
                    f"(limit {CAMERA_AUTO_ROI_MAX_GUIDE_OVERSHOOT_PX:.1f}px)"
                )

            # Intersect the projected road corridor with the visible image.
            # The exact clipped polygon may have 5+ corners; reduce it to a
            # four-corner oriented guide. It is only a seed prior, never final.
            hull = cv2.convexHull(projected.astype(np.float32))
            try:
                area, intersection = cv2.intersectConvexConvex(hull, frame_poly)
            except cv2.error as exc:
                return None, f"{name}: frame intersection failed: {exc}"
            if intersection is None or float(area) < CAMERA_AUTO_ROI_MIN_GUIDE_AREA_PX:
                return None, f"{name}: visible guide area is too small ({float(area):.1f}px)"

            intersection = cv2.convexHull(np.asarray(intersection, dtype=np.float32))
            perimeter = cv2.arcLength(intersection, True)
            approx = cv2.approxPolyDP(intersection, max(1.0, 0.025 * perimeter), True)
            if len(approx) == 4 and cv2.isContourConvex(approx.astype(np.int32)):
                quad = approx.reshape(4, 2).astype(np.float32)
            else:
                # minAreaRect supplies a valid four-corner directional guide
                # when clipping introduced extra vertices. Current-image edge
                # fitting will replace this approximation before it is saved.
                rect = cv2.minAreaRect(intersection)
                quad = cv2.boxPoints(rect).astype(np.float32)

            quad[:, 0] = np.clip(quad[:, 0], 0, WIDTH - 1)
            quad[:, 1] = np.clip(quad[:, 1], 0, HEIGHT - 1)
            if not cv2.isContourConvex(np.round(quad).astype(np.int32)):
                return None, f"{name}: clipped recovery guide is not convex"
            guide_area = abs(float(cv2.contourArea(quad)))
            if guide_area < CAMERA_AUTO_ROI_MIN_GUIDE_AREA_PX:
                return None, f"{name}: clipped recovery guide is too small ({guide_area:.1f}px)"
            guides[name] = np.round(quad).astype(np.int32)

        return guides, {
            "max_overshoot_px": round(max_overshoot_seen, 2),
            "median_roi_shift_px": round(float(np.median(all_shifts)), 2) if all_shifts else 0.0,
            "max_roi_shift_px": round(float(np.max(all_shifts)), 2) if all_shifts else 0.0,
            "method": "homography_clipped_guides_for_image_refit",
        }

    def _confirm_auto_roi_recovery(self, guides, homography, median_error,
                                   inlier_count, match_count, inlier_ratio,
                                   road_inlier_counts):
        """Require repeated consistent recovery guides before invoking auto-ROI."""
        current_points = np.concatenate(
            [np.asarray(guides[name], dtype=np.float32) for name in ROAD_NAMES], axis=0
        )
        if (self.recovery_pending_points is not None
                and self.recovery_pending_points.shape == current_points.shape):
            consistency = float(np.mean(
                np.linalg.norm(current_points - self.recovery_pending_points, axis=1)
            ))
        else:
            consistency = float("inf")

        if consistency <= CAMERA_REGISTRATION_CONSISTENCY_PX:
            self.recovery_pending_hits += 1
        else:
            self.recovery_pending_hits = 1
        self.recovery_pending_points = current_points
        self.pending_points = None
        self.pending_hits = 0
        self.status = (
            f"AUTO-ROI RECOVERY {self.recovery_pending_hits}/"
            f"{CAMERA_REGISTRATION_STABLE_CHECKS}"
        )
        print(
            f"[CAMERA-MON] strict ROI transform rejected; AUTO-ROI recovery candidate | "
            f"inliers={inlier_count}/{match_count} ({inlier_ratio:.2f}) | "
            f"reproj={median_error:.2f}px | road_inliers={road_inlier_counts} | "
            f"consistent={self.recovery_pending_hits}/{CAMERA_REGISTRATION_STABLE_CHECKS}"
        )
        if self.recovery_pending_hits < CAMERA_REGISTRATION_STABLE_CHECKS:
            return None

        return {
            "homography": homography.astype(np.float64),
            "polygons": guides,
            "requires_auto_roi_refit": True,
            "strict_validation_error": self.last_metrics.get("validation_error", "geometry rejected"),
            "median_roi_shift_px": 0.0,
            "max_roi_shift_px": 0.0,
            "inliers": int(inlier_count),
            "matches": int(match_count),
            "inlier_ratio": float(inlier_ratio),
            "median_reprojection_error_px": float(median_error),
        }

    def observe(self, gray, force=False):
        """Return an accepted movement event after repeated, confident estimates."""
        if not self.enabled or self.anchor_descriptors is None:
            return None
        now = time.monotonic()
        if not force and now - self.last_check < CAMERA_REGISTRATION_INTERVAL_SECONDS:
            return None
        self.last_check = now

        current_keypoints, current_descriptors = self.orb.detectAndCompute(
            self._feature_image(gray), None
        )
        if current_descriptors is None or len(current_keypoints) < CAMERA_REGISTRATION_MIN_MATCHES:
            self.status = "LOW CURRENT FEATURES"
            self.pending_points = None
            self.pending_hits = 0
            self.recovery_pending_points = None
            self.recovery_pending_hits = 0
            self._diagnostic(now, 0, 0, 0, 0.0, 0.0, 0.0)
            return None

        try:
            pairs = self.matcher.knnMatch(self.anchor_descriptors, current_descriptors, k=2)
        except cv2.error:
            self.status = "MATCH ERROR"
            self.recovery_pending_points = None
            self.recovery_pending_hits = 0
            return None
        good = [m for pair in pairs if len(pair) == 2
                for m, n in [pair] if m.distance < CAMERA_REGISTRATION_MATCH_RATIO * n.distance]
        if len(good) < CAMERA_REGISTRATION_MIN_MATCHES:
            self.status = f"LOW MATCHES ({len(good)})"
            self.pending_points = None
            self.pending_hits = 0
            self.recovery_pending_points = None
            self.recovery_pending_hits = 0
            self._diagnostic(now, len(current_keypoints), len(good), 0, 0.0, 0.0, 0.0)
            return None

        src = np.float32([self.anchor_keypoints[m.queryIdx].pt for m in good]).reshape(-1, 1, 2)
        dst = np.float32([current_keypoints[m.trainIdx].pt for m in good]).reshape(-1, 1, 2)
        homography, inlier_mask = cv2.findHomography(
            src, dst, cv2.RANSAC, CAMERA_REGISTRATION_RANSAC_REPROJECTION_PX
        )
        if homography is None or inlier_mask is None:
            self.status = "HOMOGRAPHY FAILED"
            self.pending_points = None
            self.pending_hits = 0
            self.recovery_pending_points = None
            self.recovery_pending_hits = 0
            self._diagnostic(now, len(current_keypoints), len(good), 0, 0.0, 0.0, 0.0)
            return None

        inliers = inlier_mask.ravel().astype(bool)
        inlier_count = int(np.count_nonzero(inliers))
        inlier_ratio = inlier_count / max(len(good), 1)
        inlier_source_points = src.reshape(-1, 2)[inliers]
        road_inlier_counts = {}
        for road_name in ROAD_NAMES:
            road_poly = np.asarray(self.anchor_polygons[road_name], dtype=np.float32)
            count_on_road = 0
            for point in inlier_source_points:
                if cv2.pointPolygonTest(
                    road_poly, (float(point[0]), float(point[1])), False
                ) >= 0:
                    count_on_road += 1
            road_inlier_counts[road_name] = count_on_road
        self.last_road_inlier_counts = road_inlier_counts
        supported_roads = sum(
            count >= CAMERA_REGISTRATION_MIN_INLIERS_PER_ROAD
            for count in road_inlier_counts.values()
        )
        projected = cv2.perspectiveTransform(src, homography)
        errors = np.linalg.norm(projected.reshape(-1, 2) - dst.reshape(-1, 2), axis=1)
        median_error = float(np.median(errors[inliers])) if inlier_count else float("inf")

        confidence_failures = []
        if inlier_count < CAMERA_REGISTRATION_MIN_INLIERS:
            confidence_failures.append(f"inliers {inlier_count}<{CAMERA_REGISTRATION_MIN_INLIERS}")
        if inlier_ratio < CAMERA_REGISTRATION_MIN_INLIER_RATIO:
            confidence_failures.append(
                f"ratio {inlier_ratio:.2f}<{CAMERA_REGISTRATION_MIN_INLIER_RATIO:.2f}"
            )
        if median_error > CAMERA_REGISTRATION_MAX_MEDIAN_REPROJECTION_PX:
            confidence_failures.append(
                f"reproj {median_error:.2f}>{CAMERA_REGISTRATION_MAX_MEDIAN_REPROJECTION_PX:.2f}px"
            )
        if supported_roads < CAMERA_REGISTRATION_MIN_SUPPORTED_ROADS:
            confidence_failures.append(
                f"road-plane support {supported_roads}<{CAMERA_REGISTRATION_MIN_SUPPORTED_ROADS} "
                f"(inliers by road: {road_inlier_counts})"
            )
        if confidence_failures:
            self.status = "LOW CONFIDENCE: " + "; ".join(confidence_failures)
            self.pending_points = None
            self.pending_hits = 0
            self.recovery_pending_points = None
            self.recovery_pending_hits = 0
            self._diagnostic(now, len(current_keypoints), len(good), inlier_count,
                             inlier_ratio, median_error, 0.0)
            return None

        new_polygons, shifts, validation_error = self._validate_transformed_polygons(homography)
        if validation_error:
            self.status = f"REJECTED: {validation_error}"
            self.pending_points = None
            self.pending_hits = 0
            self._diagnostic(now, len(current_keypoints), len(good), inlier_count,
                             inlier_ratio, median_error, 0.0)
            if CAMERA_AUTO_ROI_ON_GEOMETRY_REJECT:
                guides, guide_info = self._build_auto_roi_recovery_guides(homography)
                if guides is not None:
                    # A high-confidence homography is available, but directly
                    # transforming the old corners is unsafe. Treat it only as
                    # a search guide and ask the live image segmenter to rebuild
                    # the four corridors before any config/reference is changed.
                    self.last_metrics["validation_error"] = validation_error
                    event = self._confirm_auto_roi_recovery(
                        guides, homography, median_error, inlier_count, len(good),
                        inlier_ratio, road_inlier_counts,
                    )
                    if event is not None:
                        event["strict_validation_error"] = validation_error
                        event["auto_roi_guide_info"] = guide_info
                        event["median_roi_shift_px"] = float(guide_info.get("median_roi_shift_px", 0.0))
                        event["max_roi_shift_px"] = float(guide_info.get("max_roi_shift_px", 0.0))
                        return event
                    return None
                self.recovery_pending_points = None
                self.recovery_pending_hits = 0
                self.status = f"REJECTED (AUTO-ROI GUIDE FAILED): {guide_info}"
            else:
                self.recovery_pending_points = None
                self.recovery_pending_hits = 0
            return None

        # A strict homography transform passed; clear any previous rejected-
        # geometry recovery sequence so old candidates cannot be combined.
        self.recovery_pending_points = None
        self.recovery_pending_hits = 0

        median_shift = float(np.median(shifts))
        max_shift = float(np.max(shifts))
        self._diagnostic(now, len(current_keypoints), len(good), inlier_count,
                         inlier_ratio, median_error, median_shift)

        if not camera_motion_exceeds_recalibration_deadband(median_shift, max_shift):
            self.status = "LOCKED"
            self.pending_points = None
            self.pending_hits = 0
            return None

        current_points = np.concatenate(
            [new_polygons[name].astype(np.float32) for name in ROAD_NAMES], axis=0
        )
        if self.pending_points is not None and self.pending_points.shape == current_points.shape:
            consistency = float(np.mean(np.linalg.norm(current_points - self.pending_points, axis=1)))
        else:
            consistency = float("inf")

        if consistency <= CAMERA_REGISTRATION_CONSISTENCY_PX:
            self.pending_hits += 1
        else:
            self.pending_hits = 1
        self.pending_points = current_points
        self.status = f"MOVE CANDIDATE {self.pending_hits}/{CAMERA_REGISTRATION_STABLE_CHECKS}"

        print(
            f"[CAMERA-MON] movement candidate | roi_shift={median_shift:.1f}px "
            f"max={max_shift:.1f}px | inliers={inlier_count}/{len(good)} "
            f"({inlier_ratio:.2f}) | reproj={median_error:.2f}px | "
            f"road_inliers={road_inlier_counts} | "
            f"consistent={self.pending_hits}/{CAMERA_REGISTRATION_STABLE_CHECKS}"
        )

        if self.pending_hits < CAMERA_REGISTRATION_STABLE_CHECKS:
            return None

        return {
            "homography": homography.astype(np.float64),
            "polygons": new_polygons,
            "median_roi_shift_px": median_shift,
            "max_roi_shift_px": max_shift,
            "inliers": inlier_count,
            "matches": len(good),
            "inlier_ratio": inlier_ratio,
            "median_reprojection_error_px": median_error,
        }

    def _diagnostic(self, now, keypoints, matches, inliers, inlier_ratio, median_error, shift):
        self.last_metrics = {
            "keypoints": int(keypoints),
            "matches": int(matches),
            "inliers": int(inliers),
            "inlier_ratio": float(inlier_ratio),
            "median_error": float(median_error),
            "roi_shift_px": float(shift),
            "road_inlier_counts": dict(self.last_road_inlier_counts),
        }
        if now - self.last_diagnostic >= CAMERA_REGISTRATION_DIAGNOSTIC_INTERVAL_SECONDS:
            self.last_diagnostic = now
            print(
                f"[CAMERA-MON] status={self.status} | keypoints={keypoints} "
                f"matches={matches} inliers={inliers} "
                f"inlier_ratio={inlier_ratio:.2f} reproj={median_error:.2f}px "
                f"roi_shift={shift:.1f}px | gates: matches>={CAMERA_REGISTRATION_MIN_MATCHES}, "
                f"inliers>={CAMERA_REGISTRATION_MIN_INLIERS}, "
                f"ratio>={CAMERA_REGISTRATION_MIN_INLIER_RATIO:.2f}, "
                f"reproj<={CAMERA_REGISTRATION_MAX_MEDIAN_REPROJECTION_PX:.1f}px"
            )


def make_manual_vertex_roi_event(road_polygons, lane_settings):
    """Validate and package operator-clicked full-road corridor vertices.

    Unlike the G-key automatic refit event, these exact polygons are saved as
    drawn by the operator. They are not passed through automatic_refit_corridors.
    """
    if not isinstance(road_polygons, dict) or set(road_polygons) != set(ROAD_NAMES):
        raise ValueError("Manual vertex ROI save requires all four road corridors")
    checked = {}
    for name in ROAD_NAMES:
        points = np.asarray(road_polygons[name], dtype=np.float32)
        if points.shape != (4, 2) or not np.isfinite(points).all():
            raise ValueError(f"{name}: draw exactly four finite vertices")
        if (
            (points[:, 0] < 0).any() or (points[:, 0] >= WIDTH).any()
            or (points[:, 1] < 0).any() or (points[:, 1] >= HEIGHT).any()
        ):
            raise ValueError(f"{name}: vertex lies outside the {WIDTH}x{HEIGHT} frame")
        integer_points = np.round(points).astype(np.int32)
        if not cv2.isContourConvex(integer_points):
            raise ValueError(f"{name}: vertices must form a convex, non-self-intersecting quadrilateral")
        area = abs(float(cv2.contourArea(integer_points)))
        if area < 150:
            raise ValueError(f"{name}: corridor is too small ({area:.0f} pixels)")
        checked[name] = integer_points.copy()

    # Validate lane derivation now, before the config or reference files are touched.
    derived, diagnostics = derive_inbound_lane_polygons(checked, lane_settings)
    if set(derived) != set(ROAD_NAMES):
        raise ValueError("Could not derive all four inbound lanes from the manually drawn corridors")

    normalized_settings = {
        "enabled": bool(lane_settings.get("enabled", True)),
        "divider_gap_fraction": float(np.clip(lane_settings.get("divider_gap_fraction", 0.03), 0.0, 0.20)),
        "inbound_side_by_road": {
            name: str(lane_settings.get("inbound_side_by_road", {}).get(name, "left")).lower()
            for name in ROAD_NAMES
        },
    }
    return {
        "polygons": checked,
        "manual_vertex_roi_edit": True,
        "inbound_lane_settings": normalized_settings,
        "lane_diagnostics": diagnostics,
        "manual_geometry_refresh": False,
        "requires_auto_roi_refit": False,
        "median_roi_shift_px": 0.0,
        "max_roi_shift_px": 0.0,
        "inliers": 0,
        "matches": 0,
        "inlier_ratio": 1.0,
        "median_reprojection_error_px": 0.0,
    }


def reference_signature(gray_roi, roi_mask):
    """Create a compact illumination/appearance descriptor for cosine matching.

    The descriptor combines a masked grayscale histogram with robust regional
    medians. Histogram changes make broad lighting shifts visible; regional
    medians retain coarse spatial information while being less sensitive than
    raw flattened pixels to small moving objects.
    """
    mask = roi_mask > 0
    pixels = gray_roi[mask].astype(np.float32)
    if pixels.size == 0:
        return np.zeros(REFERENCE_HISTOGRAM_BINS + 16, dtype=np.float32)

    hist = np.histogram(
        pixels, bins=REFERENCE_HISTOGRAM_BINS, range=(0, 256)
    )[0].astype(np.float32)
    hist /= max(float(np.linalg.norm(hist)), 1e-8)
    hist *= 4.0

    height, width = gray_roi.shape
    regional = []
    for row in range(4):
        for col in range(4):
            y0, y1 = row * height // 4, (row + 1) * height // 4
            x0, x1 = col * width // 4, (col + 1) * width // 4
            local_mask = mask[y0:y1, x0:x1]
            local_pixels = gray_roi[y0:y1, x0:x1][local_mask]
            regional.append(
                float(np.median(local_pixels)) / 255.0 if local_pixels.size else 0.0
            )

    regional = np.asarray(regional, dtype=np.float32) * 0.5
    descriptor = np.concatenate((hist, regional)).astype(np.float32)
    norm = float(np.linalg.norm(descriptor))
    if norm > 1e-8:
        descriptor /= norm
    return descriptor


def cosine_similarity_features(feature_a, feature_b):
    """Cosine similarity for already-normalized reference descriptors."""
    a = np.asarray(feature_a, dtype=np.float32).reshape(-1)
    b = np.asarray(feature_b, dtype=np.float32).reshape(-1)
    if a.shape != b.shape or a.size == 0:
        return -1.0
    denom = float(np.linalg.norm(a) * np.linalg.norm(b))
    if denom <= 1e-8:
        return -1.0
    return float(np.clip(np.dot(a, b) / denom, -1.0, 1.0))


def make_reference_entry(reference, mad, sample_count, source, roi_mask,
                         created_at=None, last_used=None):
    reference = np.asarray(reference, dtype=np.uint8).copy()
    mad = np.asarray(mad, dtype=np.uint8).copy()
    digest = hashlib.sha1(reference.tobytes()).hexdigest()[:12]
    return {
        "reference": reference,
        "mad": mad,
        "sample_count": int(sample_count),
        "source": str(source),
        "created_at": created_at or datetime.now().isoformat(timespec="seconds"),
        "reference_id": digest,
        "feature": reference_signature(reference, roi_mask),
        "last_used": time.monotonic() if last_used is None else float(last_used),
    }


def set_active_bank_entry(road_item, index):
    """Expose the chosen bank variant through the legacy active-reference keys."""
    bank = road_item.get("bank", [])
    if not bank:
        raise ValueError("Cannot activate an empty reference bank")
    index = int(np.clip(index, 0, len(bank) - 1))
    entry = bank[index]
    road_item["active_index"] = index
    road_item["reference"] = entry["reference"]
    road_item["mad"] = entry["mad"]
    road_item["sample_count"] = entry["sample_count"]
    road_item["source"] = entry["source"]
    road_item["reference_id"] = entry["reference_id"]
    entry["last_used"] = time.monotonic()


def select_reference_variant(road_item, similarities, now=None):
    """Select a lighting variant without undoing a just-installed reference.

    A newly installed or restored active variant is held for a short interval.
    After the hold expires, another variant must beat the active variant by a
    meaningful cosine margin continuously for several seconds before switching.
    This prevents a single frame, moving vehicle, or noisy descriptor from
    immediately replacing the reference selected by the bake operation.
    """
    if now is None:
        now = time.monotonic()
    bank = road_item.get("bank", [])
    if not bank:
        raise ValueError("Cannot select from an empty reference bank")

    active = int(road_item.get("active_index", 0))
    if not (0 <= active < len(bank)):
        active = 0
        set_active_bank_entry(road_item, active)

    hold_until = float(road_item.get("active_lock_until", 0.0))
    if now < hold_until:
        road_item["pending_switch_index"] = None
        road_item["pending_switch_since"] = None
        remaining = hold_until - now
        return active, f"HOLD({remaining:.1f}s)"

    scores = np.asarray(similarities, dtype=np.float32).reshape(-1)
    if len(scores) != len(bank):
        raise ValueError("Similarity count does not match reference-bank size")
    best = int(np.argmax(scores))
    if best == active or float(scores[best]) < float(scores[active]) + REFERENCE_SWITCH_MARGIN:
        road_item["pending_switch_index"] = None
        road_item["pending_switch_since"] = None
        return active, "ACTIVE"

    pending = road_item.get("pending_switch_index")
    if pending != best:
        road_item["pending_switch_index"] = best
        road_item["pending_switch_since"] = now
        return active, f"CANDIDATE({best + 1})"

    pending_since = road_item.get("pending_switch_since")
    if pending_since is None or now - float(pending_since) < REFERENCE_SWITCH_PERSISTENCE_SECONDS:
        return active, f"VERIFY({best + 1})"

    previous = active
    set_active_bank_entry(road_item, best)
    road_item["pending_switch_index"] = None
    road_item["pending_switch_since"] = None
    road_item["active_lock_until"] = now + 2.0
    road_item["active_lock_reason"] = "persistent_cosine_match"
    return best, f"SWITCHED({previous + 1}->{best + 1})"


def merge_reference_candidate(road_name, candidate, candidate_mad, sample_count,
                              old_item, roi_mask):
    """Replace a similar variant, append a new lighting mode, or LRU-evict.

    The active variant is protected from capacity eviction. A similarity of
    >= REFERENCE_BANK_COSINE_THRESHOLD is considered the same lighting mode.
    """
    bank = []
    if old_item:
        existing = old_item.get("bank")
        if existing:
            for entry in existing:
                bank.append({
                    **entry,
                    "reference": entry["reference"].copy(),
                    "mad": entry["mad"].copy(),
                    "feature": np.asarray(entry.get("feature", reference_signature(
                        entry["reference"], roi_mask
                    )), dtype=np.float32).copy(),
                    "last_used": float(entry.get("last_used", 0.0)),
                })
        elif old_item.get("reference") is not None:
            bank.append(make_reference_entry(
                old_item["reference"], old_item.get("mad", np.zeros_like(old_item["reference"])),
                old_item.get("sample_count", 0), old_item.get("source", "legacy"), roi_mask,
                last_used=time.monotonic(),
            ))

    candidate_entry = make_reference_entry(
        candidate, candidate_mad, sample_count, "rolling_auto", roi_mask
    )
    similarities = [
        cosine_similarity_features(candidate_entry["feature"], entry["feature"])
        for entry in bank
    ]

    previous_active = int(old_item.get("active_index", 0)) if old_item else 0
    if similarities:
        best_index = int(np.argmax(similarities))
        best_similarity = float(similarities[best_index])
    else:
        best_index, best_similarity = None, -1.0

    if best_index is not None and best_similarity >= REFERENCE_BANK_COSINE_THRESHOLD:
        bank[best_index] = candidate_entry
        selected_index = best_index
        decision = {
            "action": "replaced_similar",
            "similarity": best_similarity,
            "matched_index": best_index,
            "bank_size": len(bank),
        }
    elif len(bank) < MAX_REFERENCES_PER_ROAD:
        bank.append(candidate_entry)
        selected_index = len(bank) - 1
        decision = {
            "action": "added_new",
            "similarity": best_similarity,
            "matched_index": best_index,
            "bank_size": len(bank),
        }
    else:
        # Keep the currently active light condition; evict the least recently
        # selected alternative to make room for a genuinely new condition.
        candidates = [i for i in range(len(bank)) if i != previous_active]
        if not candidates:
            candidates = list(range(len(bank)))
        evicted_index = min(candidates, key=lambda i: bank[i].get("last_used", 0.0))
        bank[evicted_index] = candidate_entry
        selected_index = evicted_index
        decision = {
            "action": "added_new_evicted_lru",
            "similarity": best_similarity,
            "matched_index": best_index,
            "evicted_index": evicted_index,
            "bank_size": len(bank),
        }

    return bank, selected_index, decision


def load_road_references(roi_geometry):
    """Load only reference banks compatible with the current inbound ROI mask.

    A bank without the current ROI mask fingerprint is rejected so a legacy
    full-road or different-direction background cannot masquerade as a valid
    initial inbound-lane reference. Missing/incompatible banks are learned by
    the automatic first-run bootstrap before traffic control is enabled.
    """
    refs = {}
    missing = []
    for name in ROAD_NAMES:
        path = ROAD_REFERENCES_DIR / f"{name}.npz"
        if not path.exists():
            missing.append(name)
            continue
        try:
            with np.load(path, allow_pickle=False) as data:
                bbox = tuple(int(v) for v in data["bbox"].tolist())
                expected_bbox = roi_geometry[name]["bbox"]
                if bbox != expected_bbox:
                    print(f"WARNING: {name} reference bbox {bbox} != current ROI {expected_bbox}; ignoring it")
                    missing.append(name)
                    continue

                expected_shape = roi_geometry[name]["mask"].shape
                expected_mask_hash = roi_mask_digest(roi_geometry[name]["mask"])
                # Old V5.3.8.x banks were built on full-road ROIs and have no mask
                # fingerprint. Do not silently reuse them for the new inbound-only
                # masks, even when their crop bbox happens to be the same.
                if "roi_mask_hash" not in data.files:
                    raise ValueError("reference has no ROI-mask fingerprint; rebuild for inbound-lane geometry")
                stored_mask_hash = str(data["roi_mask_hash"].item())
                if stored_mask_hash != expected_mask_hash:
                    raise ValueError(
                        f"ROI mask changed (stored={stored_mask_hash[:10]}, "
                        f"current={expected_mask_hash[:10]}); reference bank must be rebuilt"
                    )
                if "bank_references" in data.files:
                    bank_refs = data["bank_references"].astype(np.uint8, copy=True)
                    bank_mads = data["bank_mads"].astype(np.uint8, copy=True)
                    bank_samples = data["bank_sample_counts"].astype(np.int32, copy=True)
                    if "bank_created_at" in data.files:
                        bank_created = data["bank_created_at"].astype(str).tolist()
                    else:
                        bank_created = [""] * len(bank_refs)
                    stored_active_index = (
                        int(data["active_bank_index"].item())
                        if "active_bank_index" in data.files else len(bank_refs) - 1
                    )
                    if bank_refs.ndim != 3 or not (1 <= len(bank_refs) <= MAX_REFERENCES_PER_ROAD):
                        raise ValueError(f"invalid reference-bank shape {bank_refs.shape}")
                    if bank_mads.shape != bank_refs.shape or len(bank_samples) != len(bank_refs):
                        raise ValueError("reference-bank metadata dimensions do not match")
                else:
                    # V4.x single-reference migration path.
                    bank_refs = data["reference"].astype(np.uint8, copy=True)[None, :, :]
                    bank_mads = data["mad"].astype(np.uint8, copy=True)[None, :, :]
                    bank_samples = np.asarray([int(data["sample_count"].item())], dtype=np.int32)
                    bank_created = [""]
                    stored_active_index = 0

            if bank_refs.shape[1:] != expected_shape:
                raise ValueError(f"reference shape {bank_refs.shape[1:]} != expected {expected_shape}")

            bank = []
            # Older entries are treated as least-recently-used at startup.
            now_mono = time.monotonic()
            for index in range(len(bank_refs)):
                created = bank_created[index] if index < len(bank_created) else ""
                bank.append(make_reference_entry(
                    bank_refs[index], bank_mads[index], bank_samples[index],
                    "temporal_roi", roi_geometry[name]["mask"],
                    created_at=created or datetime.now().isoformat(timespec="seconds"),
                    last_used=now_mono - (len(bank_refs) - index) * 60.0,
                ))

            if not (0 <= stored_active_index < len(bank)):
                print(
                    f"WARNING: {name} stored active_bank_index={stored_active_index} "
                    f"is invalid for bank size {len(bank)}; using newest variant."
                )
                stored_active_index = len(bank) - 1
            road_item = {
                "bank": bank,
                "active_index": stored_active_index,
                "active_lock_until": time.monotonic() + REFERENCE_STARTUP_HOLD_SECONDS,
                "active_lock_reason": "restored_persisted_active_index",
                "pending_switch_index": None,
                "pending_switch_since": None,
            }
            set_active_bank_entry(road_item, stored_active_index)
            refs[name] = road_item
            active_entry = bank[stored_active_index]
            print(
                f"  {name}: loaded {len(bank)}/{MAX_REFERENCES_PER_ROAD} variants | "
                f"RESTORED ACTIVE={stored_active_index + 1} | "
                f"id={active_entry['reference_id']} | "
                f"startup_hold={REFERENCE_STARTUP_HOLD_SECONDS:.0f}s"
            )

        except (OSError, ValueError, KeyError) as exc:
            print(f"WARNING: Could not load {path}: {exc}")
            missing.append(name)

    # A legacy full-frame reference is deliberately NOT converted into an
    # active inbound-lane bank. It was baked for different geometry (often the
    # full two-way roads), so treating it as valid would bypass the mandatory
    # fresh initial bake and could leave occupancy using an inaccurate model.
    legacy_candidates = [REFERENCE_PATH, LEGACY_REFERENCES_DIR / "reference_all_red.png"]
    existing_legacy = [path for path in legacy_candidates if path.exists()]
    if missing and existing_legacy:
        print(
            "[BOOTSTRAP] Legacy full-frame reference found but ignored for "
            "directional ROI initialization: "
            + ", ".join(path.name for path in existing_legacy)
        )

    if missing:
        print("Missing ROI references for: " + ", ".join(missing))
        print("The main camera loop will automatically fresh-bake missing banks before enabling traffic control.")
        print("Press B in the camera window to start/stop a manual fresh relearn after startup.")
    return refs


def vectorized_component_filter(mask, min_area):
    """Morphology + connected-component filtering without a Python loop per component."""
    kernel = np.ones((MORPH_KERNEL_SIZE, MORPH_KERNEL_SIZE), dtype=np.uint8)
    cleaned = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    cleaned = cv2.morphologyEx(cleaned, cv2.MORPH_CLOSE, kernel)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(cleaned, connectivity=8)
    keep = np.zeros(count, dtype=np.uint8)
    if count > 1:
        keep[1:] = (stats[1:, cv2.CC_STAT_AREA] >= min_area).astype(np.uint8) * 255
    return keep[labels]


def process_road_rois(gray, roi_geometry, references):
    """Choose the closest stored lighting variant, then calculate occupancy."""
    full_diff = np.zeros((HEIGHT, WIDTH), dtype=np.uint8)
    results = {}

    for name in ROAD_NAMES:
        if name not in references:
            continue

        item = roi_geometry[name]
        x, y, w, h = item["bbox"]
        roi_mask = item["mask"] > 0
        road_item = references[name]
        current_roi = gray[y:y + h, x:x + w]

        bank = road_item.get("bank")
        if not bank:
            # Compatibility guard for in-memory objects created by older tests
            # or callers that still supply a single reference dictionary.
            bank = [make_reference_entry(
                road_item["reference"], road_item["mad"],
                road_item.get("sample_count", 0), road_item.get("source", "unknown"),
                item["mask"],
            )]
            road_item["bank"] = bank
            road_item["active_index"] = 0

        current_feature = reference_signature(current_roi, item["mask"])
        similarities = [
            cosine_similarity_features(current_feature, entry["feature"])
            for entry in bank
        ]
        active_index, selection_state = select_reference_variant(
            road_item, similarities
        )
        bank[active_index]["last_used"] = time.monotonic()
        if ("reference" not in road_item
                or road_item.get("reference") is not bank[active_index]["reference"]):
            set_active_bank_entry(road_item, active_index)

        # Periodic diagnostics prove which bank entry the occupancy calculation
        # is actually consuming, not merely which file was written by the worker.
        diag_now = time.monotonic()
        last_diag = float(road_item.get("last_live_reference_diag", 0.0))
        if diag_now - last_diag >= REFERENCE_SWITCH_DIAGNOSTIC_INTERVAL_SECONDS:
            active_entry = bank[active_index]
            print(
                f"[REF-LIVE] {name} | USING={active_index + 1}/{len(bank)} | "
                f"id={active_entry['reference_id']} | "
                f"mean={float(np.mean(active_entry['reference'])):.2f} | "
                f"cosine={similarities[active_index]:.4f} | "
                f"state={selection_state}"
            )
            road_item["last_live_reference_diag"] = diag_now

        ref_item = road_item
        reference = ref_item["reference"]
        mad = ref_item["mad"]

        # Estimate a robust ROI-wide offset to handle small residual brightness
        # drift within a selected lighting mode. Large changes should select a
        # different bank entry instead of being hidden by this compensation.
        delta = current_roi.astype(np.int16) - reference.astype(np.int16)
        valid_delta = delta[roi_mask]
        offset = float(np.median(valid_delta)) if valid_delta.size else 0.0
        offset = float(np.clip(
            offset,
            -BRIGHTNESS_COMPENSATION_LIMIT,
            BRIGHTNESS_COMPENSATION_LIMIT,
        ))
        adjusted = np.clip(
            current_roi.astype(np.int16) - int(round(offset)), 0, 255
        ).astype(np.uint8)

        difference = cv2.absdiff(adjusted, reference)
        threshold_map = DIFF_THRESHOLD + np.minimum(
            mad.astype(np.float32) * MAD_THRESHOLD_GAIN,
            MAD_THRESHOLD_MAX,
        )
        raw = ((difference.astype(np.float32) > threshold_map) & roi_mask).astype(np.uint8) * 255
        cleaned = vectorized_component_filter(raw, MIN_CHANGED_AREA)
        cleaned[~roi_mask] = 0

        changed_pixels = int(cv2.countNonZero(cleaned))
        total_pixels = item["area"]
        occupancy = 100.0 * changed_pixels / total_pixels if total_pixels else 0.0
        full_diff[y:y + h, x:x + w] = cv2.bitwise_or(
            full_diff[y:y + h, x:x + w], cleaned
        )
        results[name] = {
            "changed_pixels": changed_pixels,
            "total_pixels": total_pixels,
            "occupancy_percent": occupancy,
            "reference_source": ref_item["source"],
            "reference_id": ref_item.get("reference_id", "unknown"),
            "active_reference_id": bank[active_index]["reference_id"],
            "active_reference_mean": float(np.mean(reference)),
            "reference_bank_size": len(bank),
            "active_reference_index": active_index,
            "reference_selection_state": selection_state,
            "reference_cosine_similarity": float(similarities[active_index]),
            "brightness_offset": offset,
        }

    return results, full_diff


class MasterIlluminationSentinel:
    """Full-frame master reference used to detect broad lighting changes.

    Only pixels outside the four road polygons are evaluated. The full-frame
    reference is retained on disk for diagnostics/continuity, but it is never
    used to calculate road occupancy.
    """

    def __init__(self, roi_geometry):
        road_union = np.zeros((HEIGHT, WIDTH), dtype=np.uint8)
        for item in roi_geometry.values():
            x, y, w, h = item["bbox"]
            road_union[y:y + h, x:x + w] = cv2.bitwise_or(
                road_union[y:y + h, x:x + w], item["mask"]
            )
        self.sentinel_mask = cv2.bitwise_not(road_union)
        self.mask_bool = self.sentinel_mask > 0
        self.pixel_count = int(np.count_nonzero(self.mask_bool))
        if self.pixel_count < 5000:
            raise RuntimeError(
                f"Too few unmasked pixels for illumination monitoring ({self.pixel_count}). "
                "Check the road polygons."
            )
        self.reference = None
        self.candidate_since = None
        self.pending = False
        self.awaiting_reference_update = False
        self.last_evaluation_time = 0.0
        self.last_trigger_time = 0.0
        self.last_metrics = {
            "median_shift": 0.0,
            "changed_ratio": 0.0,
            "changed_tile_ratio": 0.0,
            "global_tile_ratio": 0.0,
            "status": "master reference not initialized",
        }

    def _save(self, reference, sample_count, mad=None, coverage=100.0):
        temp_path = MASTER_REFERENCE_PATH.with_name(".master_reference.tmp.npz")
        np.savez_compressed(
            temp_path,
            reference=reference.astype(np.uint8),
            sentinel_mask=self.sentinel_mask.astype(np.uint8),
            sample_count=np.asarray(sample_count, dtype=np.int32),
            updated_at=np.asarray(datetime.now().isoformat(timespec="seconds")),
            mad=(np.zeros_like(reference, dtype=np.uint8) if mad is None else mad.astype(np.uint8)),
            sentinel_coverage_percent=np.asarray(coverage, dtype=np.float32),
        )
        os.replace(temp_path, MASTER_REFERENCE_PATH)

    def initialize(self, camera):
        """Load the master reference or bootstrap it from a short startup median."""
        if MASTER_REFERENCE_PATH.exists():
            try:
                with np.load(MASTER_REFERENCE_PATH, allow_pickle=False) as data:
                    reference = data["reference"].astype(np.uint8)
                if reference.shape == (HEIGHT, WIDTH):
                    self.reference = reference
                    self.last_metrics["status"] = "master reference loaded"
                    print(
                        f"[LIGHT] Loaded master illumination reference: "
                        f"{MASTER_REFERENCE_PATH.resolve()}"
                    )
                    return
                print("[LIGHT] Existing master reference has the wrong shape; rebuilding it.")
            except (OSError, ValueError, KeyError) as exc:
                print(f"[LIGHT] Could not load master reference ({exc}); rebuilding it.")

        print(
            f"[LIGHT] Capturing {MASTER_BOOTSTRAP_FRAMES} startup frames "
            "to initialize the unmasked master reference..."
        )
        frames = []
        for index in range(MASTER_BOOTSTRAP_FRAMES):
            frames.append(preprocess(camera_frame(camera)))
            if (index + 1) % 5 == 0:
                print(f"[LIGHT] Master bootstrap {index + 1}/{MASTER_BOOTSTRAP_FRAMES}")
            time.sleep(0.025)
        stack = np.stack(frames, axis=0)
        reference = np.median(stack, axis=0).astype(np.uint8)
        mad = np.median(
            np.abs(stack.astype(np.int16) - reference.astype(np.int16)[None, :, :]),
            axis=0,
        ).astype(np.uint8)
        self.reference = reference
        self._save(reference, len(frames), mad=mad)
        self.last_metrics["status"] = "master reference initialized"
        print(f"[LIGHT] Saved master reference: {MASTER_REFERENCE_PATH.resolve()}")

    def evaluate(self, gray):
        """Return metrics and latch a persistent broad illumination-change event."""
        if self.reference is None:
            return self.last_metrics

        now = time.monotonic()
        if now - self.last_evaluation_time < SENTINEL_EVALUATION_INTERVAL_SECONDS:
            return self.last_metrics
        self.last_evaluation_time = now

        current = np.asarray(gray, dtype=np.uint8)
        if current.shape != (HEIGHT, WIDTH):
            raise ValueError(f"Master sentinel expected {(HEIGHT, WIDTH)}, got {current.shape}")

        delta_full = current.astype(np.int16) - self.reference.astype(np.int16)
        delta = delta_full[self.mask_bool]
        if delta.size == 0:
            return self.last_metrics

        median_shift = float(np.median(delta))
        abs_change = np.abs(delta.astype(np.float32))
        residual = np.abs(delta.astype(np.float32) - median_shift)
        changed_ratio = float(np.mean(residual >= SENTINEL_PIXEL_CHANGE_THRESHOLD))
        median_abs_change = float(np.median(abs_change))

        # Tile voting helps distinguish broad illumination changes from a person
        # or object moving through only one small part of the unmasked scene.
        changed_tiles = 0
        global_tiles = 0
        eligible_tiles = 0
        for row in range(SENTINEL_GRID_ROWS):
            y0 = row * HEIGHT // SENTINEL_GRID_ROWS
            y1 = (row + 1) * HEIGHT // SENTINEL_GRID_ROWS
            for col in range(SENTINEL_GRID_COLS):
                x0 = col * WIDTH // SENTINEL_GRID_COLS
                x1 = (col + 1) * WIDTH // SENTINEL_GRID_COLS
                tile_mask = self.mask_bool[y0:y1, x0:x1]
                if int(np.count_nonzero(tile_mask)) < 25:
                    continue
                tile_delta = delta_full[y0:y1, x0:x1][tile_mask].astype(np.float32)
                eligible_tiles += 1
                tile_residual = np.abs(tile_delta - median_shift)
                if float(np.median(tile_residual)) >= SENTINEL_PIXEL_CHANGE_THRESHOLD:
                    changed_tiles += 1
                if float(np.median(np.abs(tile_delta))) >= SENTINEL_GLOBAL_SHIFT_THRESHOLD:
                    global_tiles += 1

        changed_tile_ratio = changed_tiles / eligible_tiles if eligible_tiles else 0.0
        global_tile_ratio = global_tiles / eligible_tiles if eligible_tiles else 0.0

        # Case A: mostly uniform brightness/exposure shift across the sentinel.
        global_shift_event = (
            abs(median_shift) >= SENTINEL_GLOBAL_SHIFT_THRESHOLD
            and global_tile_ratio >= SENTINEL_GLOBAL_TILE_RATIO
        )
        # Case B: a broad but spatially non-uniform change, such as a large shadow
        # or room-light change affecting a substantial part of the surrounding scene.
        spatial_change_event = (
            changed_ratio >= SENTINEL_SPATIAL_CHANGE_RATIO
            and changed_tile_ratio >= SENTINEL_TILE_CHANGE_RATIO
        )
        candidate = global_shift_event or spatial_change_event

        if candidate:
            if self.candidate_since is None:
                self.candidate_since = now
            elif (
                not self.awaiting_reference_update
                and now - self.candidate_since >= SENTINEL_PERSISTENCE_SECONDS
                and now - self.last_trigger_time >= SENTINEL_COOLDOWN_SECONDS
            ):
                self.pending = True
        else:
            self.candidate_since = None

        self.last_metrics = {
            "median_shift": median_shift,
            "changed_ratio": changed_ratio,
            "changed_tile_ratio": changed_tile_ratio,
            "global_tile_ratio": global_tile_ratio,
            "median_abs_change": median_abs_change,
            "candidate": candidate,
            "pending": self.pending,
            "status": (
                "EMERGENCY LIGHTING CHANGE DETECTED"
                if self.pending else
                "illumination change candidate" if candidate else
                "lighting stable"
            ),
        }
        return self.last_metrics

    def mark_triggered(self):
        self.pending = False
        self.awaiting_reference_update = True
        self.candidate_since = None
        self.last_trigger_time = time.monotonic()
        self.last_metrics["pending"] = False
        self.last_metrics["status"] = "emergency background refresh started"

    def install_reference(self, reference):
        self.reference = reference.astype(np.uint8, copy=True)
        self.candidate_since = None
        self.last_evaluation_time = 0.0
        self.pending = False
        self.awaiting_reference_update = False
        self.last_metrics["pending"] = False
        self.last_metrics["status"] = "master reference refreshed"

    def refresh_failed(self):
        # Keep the old master active, but do not repeatedly restart the same
        # failed refresh. The persistence timer can detect a later sustained change.
        self.awaiting_reference_update = False
        self.pending = False
        self.candidate_since = None
        self.last_evaluation_time = 0.0
        self.last_trigger_time = time.monotonic()
        self.last_metrics["pending"] = False
        self.last_metrics["status"] = "refresh rejected; old master retained"


class RoadDensityStabilityMonitor:
    """Trigger a road-only bake after smoothed occupancy stays stable.

    Raw occupancy can fluctuate because connected components flicker at edges.
    An EMA suppresses frame noise. A density change is considered meaningful
    only when the smoothed value moves by the configured percentage-point band.
    A successful bake is latched until a later meaningful density change.
    """

    def __init__(self, road_names):
        self.road_names = tuple(road_names)
        self.ema_density = {name: None for name in self.road_names}
        self.above_min_occupancy = {name: False for name in self.road_names}
        self.anchor_density = {name: None for name in self.road_names}
        self.last_change_time = {name: time.monotonic() for name in self.road_names}
        self.last_refresh_time = {name: float("-inf") for name in self.road_names}
        self.refreshed_since_change = {name: False for name in self.road_names}
        self.refresh_in_progress = set()
        self.last_diagnostic_time = 0.0
        self.last_metrics = {}

    def observe_all(self, densities, blocked_roads=()):
        now = time.monotonic()
        blocked = set(blocked_roads)
        eligible = []
        metrics = {}

        for road in self.road_names:
            if road not in densities:
                continue

            raw = float(densities[road])
            old_ema = self.ema_density[road]
            if old_ema is None:
                smooth = raw
                self.ema_density[road] = smooth
            else:
                smooth = (
                    ROAD_DENSITY_EMA_ALPHA * raw
                    + (1.0 - ROAD_DENSITY_EMA_ALPHA) * old_ema
                )
                self.ema_density[road] = smooth

            # A stable zero/near-zero road is idle, not a density-stability
            # refresh candidate. This prevents empty approaches from being
            # baked one after another merely because 0% occupancy is constant.
            # The default 0.20% gate deliberately still allows the user's
            # observed ~0.3% occupancy case to be tested.
            is_active = smooth >= ROAD_DENSITY_MIN_OCCUPANCY_PERCENT
            was_active = self.above_min_occupancy[road]

            if not is_active:
                self.above_min_occupancy[road] = False
                self.anchor_density[road] = smooth
                self.last_change_time[road] = now
                self.refreshed_since_change[road] = False
                stable_for = 0.0
                changed = False
                latched = False
                ready = False
            else:
                if not was_active:
                    # Start a fresh stability window when meaningful occupancy
                    # first appears; time spent at 0% must not count.
                    self.anchor_density[road] = smooth
                    self.last_change_time[road] = now
                    self.refreshed_since_change[road] = False
                    changed = False
                else:
                    anchor = self.anchor_density[road]
                    changed = abs(smooth - anchor) >= ROAD_DENSITY_CHANGE_EPSILON_PP
                    if changed:
                        self.anchor_density[road] = smooth
                        self.last_change_time[road] = now
                        self.refreshed_since_change[road] = False

                self.above_min_occupancy[road] = True
                stable_for = max(0.0, now - self.last_change_time[road])
                latched = self.refreshed_since_change[road]
                is_blocked = road in blocked or road in self.refresh_in_progress
                since_refresh = now - self.last_refresh_time[road]
                cooldown_remaining = max(
                    0.0,
                    ROAD_STABILITY_REFRESH_COOLDOWN_SECONDS - since_refresh,
                )
                ready = (
                    not is_blocked
                    and not latched
                    and stable_for >= ROAD_DENSITY_STABLE_SECONDS
                    and cooldown_remaining <= 0.0
                )

            is_blocked = road in blocked or road in self.refresh_in_progress
            since_refresh = now - self.last_refresh_time[road]
            cooldown_remaining = max(
                0.0,
                ROAD_STABILITY_REFRESH_COOLDOWN_SECONDS - since_refresh,
            )
            latched = self.refreshed_since_change[road] if is_active else False
            metrics[road] = {
                "raw": raw,
                "ema": smooth,
                "anchor": self.anchor_density[road],
                "stable_seconds": stable_for,
                "cooldown_remaining": cooldown_remaining,
                "changed": changed,
                "active": is_active,
                "ready": ready,
                "latched": latched,
                "blocked": is_blocked,
            }
            if ready:
                eligible.append((stable_for, road, smooth))

        self.last_metrics = metrics
        if now - self.last_diagnostic_time >= ROAD_DENSITY_DIAGNOSTIC_INTERVAL_SECONDS:
            self.last_diagnostic_time = now
            fields = []
            for road in self.road_names:
                m = metrics.get(road)
                if m is None:
                    continue
                if not m["active"]:
                    state = f"IDLE<{ROAD_DENSITY_MIN_OCCUPANCY_PERCENT:.2f}%"
                elif m["latched"]:
                    state = "latched"
                elif m["blocked"]:
                    state = "busy"
                elif m["ready"]:
                    state = "READY"
                else:
                    state = f"stable={m['stable_seconds']:.1f}/{ROAD_DENSITY_STABLE_SECONDS:.0f}s"
                fields.append(
                    f"{road}:raw={m['raw']:.2f}% ema={m['ema']:.2f}% "
                    f"drift={m['ema'] - m['anchor']:+.2f}pp {state}"
                )
            if fields:
                print("[DENSITY-MON] " + " | ".join(fields))

        if not eligible:
            return []
        eligible.sort(key=lambda item: (-item[0], self.road_names.index(item[1])))
        return [item[1] for item in eligible]

    def observe(self, densities, blocked_roads=()):
        """Compatibility wrapper returning the highest-priority eligible road."""
        roads = self.observe_all(densities, blocked_roads=blocked_roads)
        return roads[0] if roads else None

    def mark_refresh_started(self, road, current_density=None):
        now = time.monotonic()
        self.refresh_in_progress.add(road)
        self.last_refresh_time[road] = now
        self.last_change_time[road] = now
        smoothed = self.ema_density.get(road)
        if smoothed is not None:
            self.anchor_density[road] = float(smoothed)
        elif current_density is not None:
            self.anchor_density[road] = float(current_density)

    def mark_refresh_completed(self, road, current_density=None):
        now = time.monotonic()
        self.refresh_in_progress.discard(road)
        self.last_refresh_time[road] = now
        self.last_change_time[road] = now
        self.refreshed_since_change[road] = True
        smoothed = self.ema_density.get(road)
        if smoothed is not None:
            self.anchor_density[road] = float(smoothed)
        elif current_density is not None:
            self.anchor_density[road] = float(current_density)

    def mark_refresh_failed(self, road, current_density=None):
        """Allow a failed bake to retry after cooldown without hot-looping."""
        now = time.monotonic()
        self.refresh_in_progress.discard(road)
        self.last_refresh_time[road] = now
        self.last_change_time[road] = now
        smoothed = self.ema_density.get(road)
        if smoothed is not None:
            self.anchor_density[road] = float(smoothed)
        elif current_density is not None:
            self.anchor_density[road] = float(current_density)

    def mark_other_refresh_completed(self, road, current_density=None):
        """Reset density timer after non-density baking without latching it."""
        now = time.monotonic()
        self.refresh_in_progress.discard(road)
        self.last_change_time[road] = now
        smoothed = self.ema_density.get(road)
        if smoothed is not None:
            self.anchor_density[road] = float(smoothed)
        elif current_density is not None:
            self.anchor_density[road] = float(current_density)


class RoadLightingChangeMonitor:
    """Detect persistent, spatially broad lighting changes inside each road ROI.

    The master sentinel intentionally excludes road polygons. This monitor fills
    that gap by voting over local tiles of each road crop. One or two changed
    tiles (a passing vehicle) are insufficient; a persistent change across at
    least a quarter of the occupied tiles is treated as a lighting event.
    """

    def __init__(self, road_names):
        self.road_names = tuple(road_names)
        self.last_check = 0.0
        self.candidate_since = {name: None for name in self.road_names}
        self.last_trigger_time = {name: float("-inf") for name in self.road_names}
        self.last_metrics = {name: {"tile_ratio": 0.0, "median_shift": 0.0,
                                    "mean_abs_shift": 0.0, "candidate": False}
                             for name in self.road_names}
        self.last_diagnostic_time = 0.0

    def observe_all(self, gray, roi_geometry, references):
        now = time.monotonic()
        if now - self.last_check < ROAD_LIGHTING_CHECK_INTERVAL_SECONDS:
            # Stable return type: the caller batches this result as an iterable.
            # Returning None here caused a crash on frames between lighting checks.
            return []
        self.last_check = now
        eligible = []

        for name in self.road_names:
            road_item = references.get(name)
            if road_item is None or road_item.get("reference") is None:
                continue
            x, y, w, h = roi_geometry[name]["bbox"]
            mask = roi_geometry[name]["mask"] > 0
            current = gray[y:y + h, x:x + w].astype(np.float32)
            reference = road_item["reference"].astype(np.float32)
            if current.shape != reference.shape:
                self.candidate_since[name] = None
                continue

            delta = current - reference
            changed_tiles = 0
            eligible_tiles = 0
            tile_shifts = []
            changed_tile_shifts = []
            for row in range(ROAD_LIGHTING_GRID_ROWS):
                y0 = row * h // ROAD_LIGHTING_GRID_ROWS
                y1 = (row + 1) * h // ROAD_LIGHTING_GRID_ROWS
                for col in range(ROAD_LIGHTING_GRID_COLS):
                    x0 = col * w // ROAD_LIGHTING_GRID_COLS
                    x1 = (col + 1) * w // ROAD_LIGHTING_GRID_COLS
                    tile_mask = mask[y0:y1, x0:x1]
                    if int(np.count_nonzero(tile_mask)) < 12:
                        continue
                    tile_delta = delta[y0:y1, x0:x1][tile_mask]
                    tile_median = float(np.median(tile_delta))
                    eligible_tiles += 1
                    tile_shifts.append(tile_median)
                    if abs(tile_median) >= ROAD_LIGHTING_TILE_SHIFT_THRESHOLD:
                        changed_tiles += 1
                        changed_tile_shifts.append(abs(tile_median))

            ratio = changed_tiles / eligible_tiles if eligible_tiles else 0.0
            median_shift = float(np.median(tile_shifts)) if tile_shifts else 0.0
            mean_abs_shift = float(np.mean(np.abs(tile_shifts))) if tile_shifts else 0.0
            changed_mean_abs_shift = (
                float(np.mean(changed_tile_shifts)) if changed_tile_shifts else 0.0
            )
            candidate = (
                ratio >= ROAD_LIGHTING_MIN_CHANGED_TILE_RATIO
                and changed_mean_abs_shift >= ROAD_LIGHTING_MIN_ABS_SHIFT
            )
            self.last_metrics[name] = {
                "tile_ratio": ratio,
                "median_shift": median_shift,
                "mean_abs_shift": mean_abs_shift,
                "changed_tile_mean_abs_shift": changed_mean_abs_shift,
                "candidate": candidate,
            }

            if candidate:
                if self.candidate_since[name] is None:
                    self.candidate_since[name] = now
                persistence = now - self.candidate_since[name]
                cooldown_elapsed = now - self.last_trigger_time[name]
                if (persistence >= ROAD_LIGHTING_PERSISTENCE_SECONDS
                        and cooldown_elapsed >= ROAD_LIGHTING_COOLDOWN_SECONDS):
                    eligible.append((ratio, changed_mean_abs_shift, name))
            else:
                self.candidate_since[name] = None

        if now - self.last_diagnostic_time >= ROAD_LIGHTING_DIAGNOSTIC_INTERVAL_SECONDS:
            self.last_diagnostic_time = now
            details = " | ".join(
                f"{name}:tiles={self.last_metrics[name]['tile_ratio'] * 100:.0f}%"
                f",all_shift={self.last_metrics[name]['mean_abs_shift']:.1f}"
                f",hit_shift={self.last_metrics[name].get('changed_tile_mean_abs_shift', 0.0):.1f}"
                f",candidate={self.last_metrics[name]['candidate']}"
                f",since={0.0 if self.candidate_since[name] is None else time.monotonic() - self.candidate_since[name]:.1f}s"
                for name in self.road_names
            )
            print(f"[LIGHT-MON] {details}")

        if not eligible:
            return []
        # Return every eligible road so simultaneous changes can share one
        # temporal sample window and one multi-road reconstruction job.
        eligible.sort(key=lambda item: (-item[0], -item[1], self.road_names.index(item[2])))
        return [
            {
                "road": road,
                "tile_ratio": ratio,
                "mean_abs_shift": mean_abs_shift,
                "median_shift": self.last_metrics[road]["median_shift"],
            }
            for ratio, mean_abs_shift, road in eligible
        ]

    def observe(self, gray, roi_geometry, references):
        """Compatibility wrapper returning only the strongest lighting event."""
        events = self.observe_all(gray, roi_geometry, references)
        return events[0] if events else None

    def mark_triggered(self, road):
        now = time.monotonic()
        self.last_trigger_time[road] = now
        self.candidate_since[road] = None


class RollingBackgroundRefresher:
    """Rebuild all roads periodically, or just one road after density stagnates.

    The current references remain active during collection/reconstruction. For
    a road-specific refresh, only that road is sampled, reconstructed, validated
    and replaced. The master full-frame illumination reference is left untouched.
    """

    def __init__(self, roi_geometry, master_sentinel=None):
        self.roi_geometry = roi_geometry
        self.master_sentinel = master_sentinel
        self.active = False
        self.busy = False
        self.reason = ""
        self.status = "Auto refresh scheduled"
        self.sample_count = 0
        self.last_sample_time = 0.0
        self.samples = {}
        self.valid_masks = {}
        self.base_references = {}
        self.master_samples = []
        self.base_master_reference = None
        self.roads_to_refresh = tuple(ROAD_NAMES)
        self.update_master = True
        self.allow_illumination_adaptation = False
        # Manual B-key learning is rebuilt from the live temporal sample window,
        # not gated by the previously loaded reference. This avoids resurrecting
        # stale references after the on-disk folder was deleted while running.
        self.manual_fresh_relearn = False
        self.last_completed_roads = []
        self.last_completed_reason = ""
        self.last_completed_road_reasons = {}
        self.last_failed_roads = []
        self.last_failed_reason = ""
        self.road_trigger_reasons = {}
        self.result_queue = queue.Queue(maxsize=1)
        self.worker = None
        self.next_auto_refresh = time.monotonic() + AUTO_REFRESH_INITIAL_DELAY_SECONDS
        self.last_refresh_time = None
        self.target_sample_count = REFRESH_SAMPLE_COUNT
        self.sample_interval_seconds = REFRESH_SAMPLE_INTERVAL_SECONDS
        self.minimum_stop_samples = REFRESH_MIN_SAMPLES
        self.initial_bootstrap_attempts = 0
        self.initial_bootstrap_retry_at = 0.0
        self.last_bootstrap_retry_log = 0.0

    @staticmethod
    def _copy_references(references, roads=None):
        selected = tuple(references) if roads is None else tuple(roads)
        copied = {}
        for name in selected:
            item = references.get(name)
            if item is None:
                continue
            bank = []
            for entry in item.get("bank", []):
                bank.append({
                    **entry,
                    "reference": entry["reference"].copy(),
                    "mad": entry["mad"].copy(),
                    "feature": np.asarray(entry["feature"], dtype=np.float32).copy(),
                    "last_used": float(entry.get("last_used", 0.0)),
                })
            copied[name] = {
                "reference": item["reference"].copy(),
                "mad": item["mad"].copy(),
                "sample_count": int(item.get("sample_count", 0)),
                "source": item.get("source", "unknown"),
                "active_index": int(item.get("active_index", 0)),
                "bank": bank,
            }
        return copied


    def start(
        self,
        references,
        reason="manual",
        restart=False,
        roads_to_refresh=None,
        update_master=None,
        allow_illumination_adaptation=False,
        manual_fresh_relearn=False,
        road_trigger_reasons=None,
    ):
        if self.busy:
            return False
        if self.active and not restart:
            return False
        if self.active and restart:
            print(
                "[BG] Discarding the in-progress sample window and restarting "
                "for emergency illumination change."
            )

        selected_roads = tuple(
            ROAD_NAMES if roads_to_refresh is None else roads_to_refresh
        )
        if not selected_roads or any(name not in ROAD_NAMES for name in selected_roads):
            raise ValueError(f"Invalid road refresh selection: {selected_roads}")

        self.roads_to_refresh = selected_roads
        self.road_trigger_reasons = {}
        for road in selected_roads:
            value = (road_trigger_reasons or {}).get(road, (reason,))
            if isinstance(value, str):
                value = (value,)
            self.road_trigger_reasons[road] = tuple(str(item) for item in value)
        self.update_master = (
            set(selected_roads) == set(ROAD_NAMES)
            if update_master is None else bool(update_master)
        )
        if self.update_master and set(selected_roads) != set(ROAD_NAMES):
            raise ValueError("Master reference can only be updated during a full four-road refresh")

        self.base_references = self._copy_references(
            references,
            selected_roads,
        )
        self.manual_fresh_relearn = bool(manual_fresh_relearn)

        # If the user deleted the reference directory while this process was
        # running, the old arrays still exist in RAM. Do not write those stale
        # banks back to disk during the next manual bake. Missing files are an
        # explicit request to bootstrap those roads from the current camera.
        if self.manual_fresh_relearn:
            for name in selected_roads:
                disk_path = ROAD_REFERENCES_DIR / f"{name}.npz"
                if not disk_path.exists() and name in self.base_references:
                    self.base_references.pop(name, None)
                    print(
                        f"[REF] {name}: on-disk bank is missing; discarding stale "
                        "in-memory copy for this manual relearn."
                    )

        self.base_master_reference = (
            self.master_sentinel.reference.copy()
            if self.update_master
            and self.master_sentinel is not None
            and self.master_sentinel.reference is not None
            else None
        )
        self.master_samples = []
        self.samples = {name: [] for name in selected_roads}
        self.valid_masks = {name: [] for name in selected_roads}
        self.sample_count = 0
        self.last_sample_time = 0.0
        self.reason = reason
        is_initial_bootstrap = reason in (
            "initial_roi_reference_bootstrap",
            "forced_initial_reference_bootstrap",
        )
        is_geometry_rebootstrap = reason == "camera_movement_recalibration"
        if is_initial_bootstrap or is_geometry_rebootstrap:
            self.target_sample_count = INITIAL_BOOTSTRAP_SAMPLE_COUNT
            self.sample_interval_seconds = INITIAL_BOOTSTRAP_SAMPLE_INTERVAL_SECONDS
            self.minimum_stop_samples = INITIAL_BOOTSTRAP_MIN_SAMPLES
        else:
            self.target_sample_count = REFRESH_SAMPLE_COUNT
            self.sample_interval_seconds = REFRESH_SAMPLE_INTERVAL_SECONDS
            self.minimum_stop_samples = REFRESH_MIN_SAMPLES
        self.allow_illumination_adaptation = bool(allow_illumination_adaptation)
        self.active = True
        road_label = ", ".join(selected_roads)
        self.status = f"BG refresh collecting: {road_label}"
        capture_mode = (
            "fresh-temporal-median (old-reference pixel gate OFF)"
            if self.manual_fresh_relearn else
            "illumination-adaptive" if self.allow_illumination_adaptation
            else "conservative foreground-filtered"
        )
        print(
            f"[BG] Started {reason} refresh for {road_label}. "
            f"Target: {self.target_sample_count} samples, "
            f"one every {self.sample_interval_seconds:.1f}s | "
            f"capture_mode={capture_mode}."
        )
        if is_initial_bootstrap:
            print(
                "[BOOTSTRAP] First-run reference learning is active. "
                "Keep the camera fixed and all four inbound lanes clear; "
                "traffic control remains ALL_RED until every required bank is installed."
            )
        if not self.update_master:
            print("[BG] Road-only refresh: master reference and other roads will not be changed.")
        return True

    def _capture_one(self, gray):
        if self.update_master:
            self.master_samples.append(gray.copy())

        for name in self.roads_to_refresh:
            item = self.roi_geometry[name]
            x, y, w, h = item["bbox"]
            mask = item["mask"] > 0
            current = gray[y:y + h, x:x + w].copy()

            base = self.base_references.get(name)
            if self.manual_fresh_relearn:
                # Manual relearn deliberately does not compare against the old
                # background. The temporal median rejects moving objects that
                # occupy a pixel in fewer than half the samples. The operator
                # should keep the intersection clear during this manual bake.
                valid = mask.copy()
            elif base is None:
                valid = mask.copy()
            else:
                reference = base["reference"]
                delta = current.astype(np.float32) - reference.astype(np.float32)

                if self.allow_illumination_adaptation:
                    # Estimate a slowly varying illumination field from the
                    # current-vs-old-reference difference. A lamp/exposure shift
                    # is generally spatially smooth; vehicle edges and other
                    # local objects leave a larger high-frequency residual.
                    road_values = delta[mask]
                    fill_value = float(np.median(road_values)) if road_values.size else 0.0
                    delta_for_blur = delta.copy()
                    delta_for_blur[~mask] = fill_value
                    illumination_field = cv2.GaussianBlur(
                        delta_for_blur,
                        (0, 0),
                        sigmaX=REFRESH_ILLUMINATION_SMOOTH_SIGMA,
                        sigmaY=REFRESH_ILLUMINATION_SMOOTH_SIGMA,
                        borderType=cv2.BORDER_REFLECT,
                    )
                    residual = np.abs(delta - illumination_field)
                    valid = (
                        residual <= REFRESH_ILLUMINATION_RESIDUAL_THRESHOLD
                    ) & mask
                else:
                    road_delta = delta[mask]
                    offset = float(np.median(road_delta)) if road_delta.size else 0.0
                    offset = float(np.clip(
                        offset,
                        -REFRESH_MAX_BRIGHTNESS_SHIFT,
                        REFRESH_MAX_BRIGHTNESS_SHIFT,
                    ))
                    residual = np.abs(delta - offset)
                    # Ordinary refreshes retain the conservative old-reference
                    # foreground filter. Lighting-triggered refreshes use the
                    # smooth-field path above so changed illumination can enter.
                    valid = (residual <= REFRESH_STABILITY_THRESHOLD) & mask

            self.samples[name].append(current)
            self.valid_masks[name].append(valid.astype(np.uint8))

        self.sample_count += 1
        target = ",".join(self.roads_to_refresh)
        self.status = f"BG {target}: {self.sample_count}/{self.target_sample_count} samples"

    def maybe_capture(self, gray):
        if not self.active:
            return
        now = time.monotonic()
        if now - self.last_sample_time < self.sample_interval_seconds:
            return
        self.last_sample_time = now
        self._capture_one(gray)
        if self.sample_count >= self.target_sample_count:
            self._finish_collection()

    def stop_early(self):
        if not self.active:
            return
        if self.sample_count < self.minimum_stop_samples:
            print(
                f"[BG] Refresh cancelled: only {self.sample_count} samples; "
                f"need at least {self.minimum_stop_samples}."
            )
            self.active = False
            self.samples.clear()
            self.valid_masks.clear()
            self.master_samples.clear()
            self.status = "BG refresh cancelled (too few samples)"
            now = time.monotonic()
            self.next_auto_refresh = now + AUTO_REFRESH_RETRY_SECONDS
            if self.reason in ("initial_roi_reference_bootstrap", "forced_initial_reference_bootstrap"):
                self.initial_bootstrap_retry_at = now + INITIAL_BOOTSTRAP_RETRY_SECONDS
            return
        self._finish_collection()

    def _finish_collection(self):
        self.active = False
        selected_roads = self.roads_to_refresh
        snapshots = {
            name: (
                np.stack(self.samples[name], axis=0),
                np.stack(self.valid_masks[name], axis=0).astype(bool),
            )
            for name in selected_roads
        }
        base = self.base_references
        master_frames = (
            np.stack(self.master_samples, axis=0)
            if self.update_master and self.master_samples
            else None
        )
        base_master = self.base_master_reference
        sentinel_mask = (
            self.master_sentinel.sentinel_mask.copy()
            if self.update_master and self.master_sentinel is not None
            else None
        )
        sample_count = self.sample_count
        reason = self.reason
        update_master = self.update_master
        manual_fresh_relearn = self.manual_fresh_relearn
        allow_illumination_adaptation = self.allow_illumination_adaptation
        road_trigger_reasons = {road: tuple(reasons) for road, reasons in self.road_trigger_reasons.items()}
        self.samples = {}
        self.valid_masks = {}
        self.master_samples = []
        self.busy = True
        self.status = f"BG reconstructing: {', '.join(selected_roads)}"

        self.worker = threading.Thread(
            target=self._reconstruct_and_commit,
            args=(
                snapshots, base, master_frames, base_master, sentinel_mask,
                sample_count, reason, selected_roads, update_master,
                manual_fresh_relearn,
                allow_illumination_adaptation, road_trigger_reasons,
            ),
            daemon=True,
            name="ROI-Background-Reconstruction",
        )
        self.worker.start()
        print(
            f"[BG] Collected {sample_count} sample sets for "
            f"{', '.join(selected_roads)}; reconstructing in background."
        )

    @staticmethod
    def _masked_median_and_mad(frames, valid, old_reference, old_mad, roi_mask):
        counts = valid.sum(axis=0).astype(np.uint16)
        # Require both the configured minimum count and the configured fraction,
        # capped by the actual window length. For the 5-frame manual/maintenance
        # window this remains 5/5; for the 15-frame first-run window it becomes
        # 9/15, preventing a weak automatic candidate from passing on a handful
        # of valid observations.
        required_observations = min(
            frames.shape[0],
            max(
                REFRESH_MIN_VALID_OBSERVATIONS,
                2,
                int(np.ceil(frames.shape[0] * REFRESH_MIN_VALID_FRACTION)),
            ),
        )
        enough = counts >= required_observations

        values = np.where(valid, frames.astype(np.uint16), 256).astype(np.uint16)
        values.sort(axis=0)
        lo_idx = np.maximum((counts.astype(np.int32) - 1) // 2, 0)
        hi_idx = np.maximum(counts.astype(np.int32) // 2, 0)
        lo = np.take_along_axis(values, lo_idx[None, :, :], axis=0)[0]
        hi = np.take_along_axis(values, hi_idx[None, :, :], axis=0)[0]
        median = (
            (lo.astype(np.uint32) + hi.astype(np.uint32)) // 2
        ).clip(0, 255).astype(np.uint8)

        deviations = np.abs(
            frames.astype(np.int16)
            - median.astype(np.int16)[None, :, :]
        ).astype(np.uint16)
        deviations[~valid] = 65535
        deviations.sort(axis=0)
        mad_lo = np.take_along_axis(
            deviations, lo_idx[None, :, :], axis=0
        )[0]
        mad_hi = np.take_along_axis(
            deviations, hi_idx[None, :, :], axis=0
        )[0]
        mad = (
            (mad_lo.astype(np.uint32) + mad_hi.astype(np.uint32)) // 2
        ).clip(0, 255).astype(np.uint8)

        if old_reference is not None:
            candidate = old_reference.copy()
            candidate_mad = (
                old_mad.copy()
                if old_mad is not None
                else np.zeros_like(candidate)
            )
        else:
            candidate = np.zeros(frames.shape[1:], dtype=np.uint8)
            candidate_mad = np.zeros_like(candidate)

        update = enough & (roi_mask > 0)
        candidate[update] = median[update]
        candidate_mad[update] = mad[update]
        candidate[roi_mask == 0] = 0
        candidate_mad[roi_mask == 0] = 0
        return candidate, candidate_mad, counts, update

    @staticmethod
    def _cleanup_obsolete_files():
        """Remove superseded full-frame references and old on-disk sample sessions."""
        if REFERENCE_PATH.exists():
            try:
                REFERENCE_PATH.unlink()
                print(f"[BG] Removed obsolete full-frame reference: {REFERENCE_PATH}")
            except OSError as exc:
                print(f"[BG] Could not remove {REFERENCE_PATH}: {exc}")

        if LEGACY_REFERENCES_DIR.exists():
            for path in LEGACY_REFERENCES_DIR.glob("reference_*.png"):
                try:
                    path.unlink()
                    print(f"[BG] Removed obsolete reference image: {path}")
                except OSError as exc:
                    print(f"[BG] Could not remove {path}: {exc}")

        if SAMPLE_ROOT.exists():
            for child in SAMPLE_ROOT.iterdir():
                if child.is_dir():
                    shutil.rmtree(child, ignore_errors=True)

        if ROAD_REFERENCES_DIR.exists():
            for pattern in ("*.backup_*.npz", "*.tmp.npz", ".refresh_*.npz"):
                for path in ROAD_REFERENCES_DIR.glob(pattern):
                    try:
                        path.unlink()
                    except OSError:
                        pass

    def _reconstruct_one_road(self, name, frames, valid, old, sample_count, updated_at, manual_fresh_relearn):
        """Reconstruct, validate and stage one road independently of other ROIs."""
        temp_path = None
        try:
            mask = self.roi_geometry[name]["mask"]
            old_ref = old["reference"] if old is not None else None
            old_mad = old["mad"] if old is not None else None
            candidate, candidate_mad, counts, update = self._masked_median_and_mad(
                frames, valid, old_ref, old_mad, mask
            )
            required_observations = min(
                frames.shape[0],
                max(
                    REFRESH_MIN_VALID_OBSERVATIONS,
                    2,
                    int(np.ceil(frames.shape[0] * REFRESH_MIN_VALID_FRACTION)),
                ),
            )
            road_pixels = mask > 0
            road_area = int(np.count_nonzero(road_pixels))
            updated_count = int(np.count_nonzero(update & road_pixels))
            coverage_pct = 100.0 * updated_count / road_area if road_area else 0.0

            if updated_count:
                updated_mad = candidate_mad[update & road_pixels]
                median_mad = float(np.median(updated_mad))
                p90_mad = float(np.percentile(updated_mad, 90))
            else:
                median_mad = p90_mad = 255.0

            if coverage_pct < REFRESH_MIN_COVERAGE_PERCENT:
                raise RuntimeError(
                    f"{name}: only {coverage_pct:.1f}% of ROI pixels had at least "
                    f"{required_observations}/{frames.shape[0]} valid samples; keeping old reference."
                )
            if p90_mad > REFRESH_MAX_P90_MAD:
                raise RuntimeError(
                    f"{name}: candidate p90 MAD={p90_mad:.1f} is too unstable; keeping old reference."
                )

            x, y, w, h = self.roi_geometry[name]["bbox"]
            output_path = ROAD_REFERENCES_DIR / f"{name}.npz"
            temp_path = ROAD_REFERENCES_DIR / f".refresh_{name}_{time.time_ns()}.npz"
            bank, selected_index, decision = merge_reference_candidate(
                name, candidate, candidate_mad, sample_count, old, mask
            )
            bank_references = np.stack([entry["reference"] for entry in bank], axis=0)
            bank_mads = np.stack([entry["mad"] for entry in bank], axis=0)
            bank_sample_counts = np.asarray([entry["sample_count"] for entry in bank], dtype=np.int32)
            bank_created_at = np.asarray([entry["created_at"] for entry in bank], dtype="U40")

            np.savez_compressed(
                temp_path,
                reference=candidate,
                mad=candidate_mad,
                sample_count=np.asarray(sample_count, dtype=np.int32),
                bank_references=bank_references,
                bank_mads=bank_mads,
                bank_sample_counts=bank_sample_counts,
                bank_created_at=bank_created_at,
                active_bank_index=np.asarray(selected_index, dtype=np.int32),
                bbox=np.asarray([x, y, w, h], dtype=np.int32),
                roi_mask_hash=np.asarray(roi_mask_digest(self.roi_geometry[name]["mask"])),
                source=np.asarray("rolling_auto"),
                updated_at=np.asarray(updated_at),
                valid_coverage_percent=np.asarray(coverage_pct, dtype=np.float32),
            )

            with np.load(temp_path, allow_pickle=False) as check:
                if check["reference"].shape != candidate.shape:
                    raise RuntimeError(f"Staged reference validation failed for {name}")
                if check["bank_references"].shape != bank_references.shape:
                    raise RuntimeError(f"Staged reference-bank validation failed for {name}")
                if tuple(check["bbox"].tolist()) != tuple(self.roi_geometry[name]["bbox"]):
                    raise RuntimeError(f"Staged ROI metadata validation failed for {name}")
                expected_mask_hash = roi_mask_digest(self.roi_geometry[name]["mask"])
                if str(check["roi_mask_hash"].item()) != expected_mask_hash:
                    raise RuntimeError(f"Staged ROI mask fingerprint validation failed for {name}")

            road_summary = {
                "samples": sample_count,
                "valid_coverage_percent": round(coverage_pct, 2),
                "median_mad": round(median_mad, 2),
                "p90_mad": round(p90_mad, 2),
                "updated_pixels": updated_count,
                "roi_pixels": road_area,
                "updated_pixel_percent": round(100.0 * updated_count / max(road_area, 1), 2),
                "old_reference_pixel_gate": not bool(manual_fresh_relearn),
                "reference_file": output_path.name,
                "reference_bank_action": decision["action"],
                "reference_bank_similarity": round(float(decision["similarity"]), 5),
                "reference_bank_size": int(decision["bank_size"]),
                "active_reference_index": int(selected_index),
            }
            candidate_item = {
                "reference": candidate,
                "mad": candidate_mad,
                "sample_count": sample_count,
                "source": "rolling_auto",
                "bank": bank,
                "selected_index": selected_index,
                "decision": decision,
            }
            return name, (temp_path, output_path), candidate_item, road_summary
        except Exception:
            if temp_path is not None:
                try:
                    temp_path.unlink(missing_ok=True)
                except OSError:
                    pass
            raise

    def _reconstruct_and_commit(
        self, snapshots, base, master_frames, base_master, sentinel_mask,
        sample_count, reason, selected_roads, update_master,
        manual_fresh_relearn=False,
        allow_illumination_adaptation=False,
        road_trigger_reasons=None,
    ):
        staged = []
        candidates = {}
        summary = {
            "updated_at": datetime.now().isoformat(timespec="seconds"),
            "method": (
                "fresh_temporal_median_no_old_reference_pixel_gate"
                if manual_fresh_relearn
                else "automatic_illumination_adaptive_temporal_median"
                if allow_illumination_adaptation
                else "rolling_conservative_foreground_filtered_temporal_median"
            ),
            "reason": reason,
            "manual_fresh_relearn": bool(manual_fresh_relearn),
            "allow_illumination_adaptation": bool(allow_illumination_adaptation),
            "samples": sample_count,
            "target_roads": list(selected_roads),
            "road_trigger_reasons": road_trigger_reasons or {},
            "parallel_workers": min(ROAD_BAKE_WORKERS, max(1, len(selected_roads))),
            "roads": {},
        }

        try:
            ROAD_REFERENCES_DIR.mkdir(parents=True, exist_ok=True)

            # Each road ROI is independent. Reconstruct, validate and stage the
            # candidate banks concurrently; only the final os.replace commit is
            # serialized so the result remains all-or-nothing for the batch.
            worker_count = min(ROAD_BAKE_WORKERS, max(1, len(selected_roads)))
            print(
                f"[BG-PARALLEL] Reconstructing {len(selected_roads)} road(s) "
                f"using {worker_count} worker(s): {', '.join(selected_roads)}"
            )
            with ThreadPoolExecutor(
                max_workers=worker_count,
                thread_name_prefix="RoadBake",
            ) as pool:
                futures = {
                    pool.submit(
                        self._reconstruct_one_road,
                        name, snapshots[name][0], snapshots[name][1],
                        base.get(name), sample_count, summary["updated_at"],
                        manual_fresh_relearn,
                    ): name
                    for name in selected_roads
                }
                worker_errors = []
                for future in as_completed(futures):
                    name = futures[future]
                    try:
                        staged_result = future.result()
                        result_name, staged_pair, candidate_item, road_summary = staged_result
                        if result_name != name:
                            raise RuntimeError(
                                f"Parallel road worker returned {result_name} for task {name}"
                            )
                        staged.append(staged_pair)
                        candidates[name] = candidate_item
                        summary["roads"][name] = road_summary
                        print(
                            f"[BG-PARALLEL] {name} reconstructed and validated "
                            f"({len(summary['roads'])}/{len(selected_roads)} complete; "
                            f"updated={road_summary['updated_pixel_percent']:.1f}%)."
                        )
                    except Exception as worker_exc:
                        worker_errors.append(f"{name}: {worker_exc}")
                if worker_errors:
                    raise RuntimeError(
                        "One or more parallel road reconstructions failed: "
                        + " | ".join(worker_errors)
                    )

            master_candidate = None
            if update_master:
                if master_frames is None or sentinel_mask is None:
                    raise RuntimeError("Full refresh is missing master-reference samples")

                master_median = np.median(master_frames, axis=0).astype(np.uint8)
                master_deviation = np.abs(
                    master_frames.astype(np.int16)
                    - master_median.astype(np.int16)[None, :, :]
                )
                master_mad = np.median(master_deviation, axis=0).astype(np.uint8)

                master_candidate = (
                    base_master.copy()
                    if base_master is not None
                    else master_median.copy()
                )

                sentinel_bool = sentinel_mask > 0
                master_update = sentinel_bool & (master_mad <= MASTER_MAX_PIXEL_MAD)
                sentinel_area = int(np.count_nonzero(sentinel_bool))
                master_coverage = (
                    100.0 * np.count_nonzero(master_update) / sentinel_area
                    if sentinel_area else 0.0
                )
                if master_coverage < MASTER_MIN_SENTINEL_COVERAGE_PERCENT:
                    raise RuntimeError(
                        f"Master reference has only {master_coverage:.1f}% stable "
                        "unmasked coverage; keeping all old references."
                    )

                master_candidate[master_update] = master_median[master_update]
                master_temp = MASTER_REFERENCE_PATH.with_name(
                    f".master_refresh_{time.time_ns()}.tmp.npz"
                )
                np.savez_compressed(
                    master_temp,
                    reference=master_candidate,
                    sentinel_mask=sentinel_mask.astype(np.uint8),
                    mad=master_mad,
                    sample_count=np.asarray(sample_count, dtype=np.int32),
                    updated_at=np.asarray(summary["updated_at"]),
                    sentinel_coverage_percent=np.asarray(master_coverage, dtype=np.float32),
                )
                with np.load(master_temp, allow_pickle=False) as check:
                    if check["reference"].shape != (HEIGHT, WIDTH):
                        raise RuntimeError("Staged master reference has an invalid shape")
                staged.append((master_temp, MASTER_REFERENCE_PATH))
                summary["master_reference"] = {
                    "file": MASTER_REFERENCE_PATH.name,
                    "sentinel_coverage_percent": round(master_coverage, 2),
                    "p90_mad": float(np.percentile(master_mad[sentinel_bool], 90)),
                }

            # Only selected road NPZ files are committed. Unselected road banks
            # remain untouched; the master file is committed only for full refreshes.
            for temp_path, output_path in staged:
                os.replace(temp_path, output_path)

            summary_path = ROAD_REFERENCES_DIR / "reconstruction_summary.json"
            summary_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")

            if update_master and set(selected_roads) == set(ROAD_NAMES):
                self._cleanup_obsolete_files()

            self.result_queue.put({
                "ok": True,
                "references": candidates,
                "summary": summary,
                "master_reference": master_candidate,
                "updated_roads": list(selected_roads),
                "updated_master": update_master,
                "reason": reason,
                "road_trigger_reasons": road_trigger_reasons or {},
            })
            print(
                f"[BG] Successfully refreshed {', '.join(selected_roads)}"
                + (" and master reference." if update_master else "; all other references untouched.")
            )

        except Exception as exc:
            for temp_path, _ in staged:
                try:
                    temp_path.unlink(missing_ok=True)
                except OSError:
                    pass
            self.result_queue.put({
                "ok": False,
                "error": str(exc),
                "reason": reason,
                "updated_roads": list(selected_roads),
                "road_trigger_reasons": road_trigger_reasons or {},
            })
            print(f"[BG] Reference refresh rejected: {exc}")

    def poll_result(self, references):
        try:
            result = self.result_queue.get_nowait()
        except queue.Empty:
            return references

        self.busy = False
        self.worker = None
        self.last_completed_roads = []
        self.last_completed_reason = ""
        self.last_completed_road_reasons = {}
        self.last_failed_roads = []
        self.last_failed_reason = ""
        now = time.monotonic()

        if result.get("ok"):
            updated_roads = list(result.get("updated_roads", []))
            committed_references = {}
            try:
                for road in updated_roads:
                    path = ROAD_REFERENCES_DIR / f"{road}.npz"
                    if not path.exists():
                        raise FileNotFoundError(f"Committed reference is missing: {path}")

                    with np.load(path, allow_pickle=False) as data:
                        disk_reference = data["reference"].astype(np.uint8, copy=True)
                        disk_mad = data["mad"].astype(np.uint8, copy=True)
                        disk_bbox = tuple(int(v) for v in data["bbox"].tolist())
                        disk_mask_hash = str(data["roi_mask_hash"].item()) if "roi_mask_hash" in data.files else ""
                        if "bank_references" in data.files:
                            disk_bank_refs = data["bank_references"].astype(np.uint8, copy=True)
                            disk_bank_mads = data["bank_mads"].astype(np.uint8, copy=True)
                            disk_bank_samples = data["bank_sample_counts"].astype(np.int32, copy=True)
                            disk_bank_created = data["bank_created_at"].astype(str).tolist()
                            active_index = int(data["active_bank_index"].item())
                        else:
                            disk_bank_refs = disk_reference[None, :, :]
                            disk_bank_mads = disk_mad[None, :, :]
                            disk_bank_samples = np.asarray([int(data["sample_count"].item())], dtype=np.int32)
                            disk_bank_created = [datetime.now().isoformat(timespec="seconds")]
                            active_index = 0

                    expected_bbox = self.roi_geometry[road]["bbox"]
                    if disk_bbox != expected_bbox:
                        raise RuntimeError(
                            f"{road}: committed bbox {disk_bbox} != active ROI {expected_bbox}"
                        )
                    expected_mask_hash = roi_mask_digest(self.roi_geometry[road]["mask"])
                    if disk_mask_hash != expected_mask_hash:
                        raise RuntimeError(
                            f"{road}: committed ROI mask fingerprint {disk_mask_hash[:10]} "
                            f"!= active mask {expected_mask_hash[:10]}"
                        )
                    expected = result["references"][road]
                    if disk_reference.shape != expected["reference"].shape or not np.array_equal(
                        disk_reference, expected["reference"]
                    ):
                        raise RuntimeError(f"{road}: committed latest reference does not match candidate")
                    if disk_mad.shape != disk_reference.shape:
                        raise RuntimeError(f"{road}: committed MAD map has an invalid shape")
                    if not np.array_equal(disk_bank_refs, np.stack([
                        entry["reference"] for entry in expected["bank"]
                    ], axis=0)):
                        raise RuntimeError(f"{road}: committed reference bank does not match candidate bank")
                    if not (1 <= len(disk_bank_refs) <= MAX_REFERENCES_PER_ROAD):
                        raise RuntimeError(f"{road}: committed bank has invalid size {len(disk_bank_refs)}")
                    if disk_bank_mads.shape != disk_bank_refs.shape or len(disk_bank_samples) != len(disk_bank_refs):
                        raise RuntimeError(f"{road}: committed bank metadata has invalid dimensions")
                    if not (0 <= active_index < len(disk_bank_refs)):
                        raise RuntimeError(f"{road}: invalid active bank index {active_index}")

                    bank = []
                    now_mono = time.monotonic()
                    for index in range(len(disk_bank_refs)):
                        created = disk_bank_created[index] if index < len(disk_bank_created) else ""
                        bank.append(make_reference_entry(
                            disk_bank_refs[index], disk_bank_mads[index],
                            disk_bank_samples[index], "rolling_auto",
                            self.roi_geometry[road]["mask"],
                            created_at=created or datetime.now().isoformat(timespec="seconds"),
                            last_used=now_mono - (len(disk_bank_refs) - index) * 60.0,
                        ))

                    committed_item = {
                        "bank": bank,
                        "active_index": active_index,
                        "active_lock_until": time.monotonic() + REFERENCE_POST_REFRESH_HOLD_SECONDS,
                        "active_lock_reason": str(result.get("reason", "refresh_installed")),
                        "pending_switch_index": None,
                        "pending_switch_since": None,
                    }
                    set_active_bank_entry(committed_item, active_index)
                    committed_references[road] = committed_item

                # These are the exact files just committed by the worker. They
                # become the bank used by process_road_rois() on the next frame.
                references.update(committed_references)

                if self.master_sentinel is not None and result.get("master_reference") is not None:
                    self.master_sentinel.install_reference(result["master_reference"])

                self.last_completed_roads = updated_roads
                self.last_completed_reason = str(result.get("reason", "unknown"))
                self.last_completed_road_reasons = {
                    road: tuple(reasons) if not isinstance(reasons, str) else (reasons,)
                    for road, reasons in (result.get("road_trigger_reasons") or {}).items()
                }
                if result.get("reason") in (
                    "initial_roi_reference_bootstrap",
                    "forced_initial_reference_bootstrap",
                ):
                    self.initial_bootstrap_attempts = 0
                    self.initial_bootstrap_retry_at = 0.0
                    print(
                        f"[BOOTSTRAP] Initial reference installation complete: "
                        f"{len(updated_roads)} road bank(s) installed and live."
                    )
                self.status = f"ACTIVE ROI REFERENCE BANK INSTALLED: {', '.join(updated_roads)}"
                self.last_refresh_time = now
                if result.get("updated_master"):
                    self.next_auto_refresh = now + AUTO_REFRESH_INTERVAL_SECONDS

                for road in updated_roads:
                    item = committed_references[road]
                    decision = result["references"][road]["decision"]
                    installed_path = ROAD_REFERENCES_DIR / (road + ".npz")
                    installed_entry = item["bank"][item["active_index"]]
                    installed_stat = installed_path.stat()
                    print(
                        f"[BG] ACTIVE reference bank installed: {road} | "
                        f"variants={len(item['bank'])}/{MAX_REFERENCES_PER_ROAD} | "
                        f"active={item['active_index'] + 1} | "
                        f"hold={REFERENCE_POST_REFRESH_HOLD_SECONDS:.0f}s | "
                        f"reason={result.get('reason', 'unknown')} | "
                        f"id={installed_entry['reference_id']} | "
                        f"mean={float(np.mean(installed_entry['reference'])):.2f} | "
                        f"action={decision['action']} | "
                        f"cosine={decision['similarity']:.4f} | "
                        f"modified={datetime.fromtimestamp(installed_stat.st_mtime).isoformat(timespec='seconds')} | "
                        f"file={installed_path.resolve()}"
                    )

            except Exception as exc:
                self.last_failed_roads = updated_roads
                self.status = f"Refresh saved but active bank install failed: {exc}"
                self.next_auto_refresh = now + AUTO_REFRESH_RETRY_SECONDS
                if result.get("reason") in (
                    "initial_roi_reference_bootstrap",
                    "forced_initial_reference_bootstrap",
                ):
                    self.initial_bootstrap_retry_at = now + INITIAL_BOOTSTRAP_RETRY_SECONDS
                    print(
                        f"[BOOTSTRAP] Live installation failed. Missing banks will be retried "
                        f"in {INITIAL_BOOTSTRAP_RETRY_SECONDS:.0f}s."
                    )
                print(f"[BG] ERROR installing committed reference bank into live pipeline: {exc}")
                print("[BG] Previous in-memory reference banks remain active; check the reference directory and ROI calibration.")

        else:
            self.last_failed_roads = list(result.get("updated_roads", []))
            self.last_failed_reason = str(result.get("reason", "unknown"))
            self.status = f"Refresh rejected: {result.get('error', 'unknown error')}"
            self.next_auto_refresh = now + AUTO_REFRESH_RETRY_SECONDS
            if result.get("reason") in (
                "initial_roi_reference_bootstrap",
                "forced_initial_reference_bootstrap",
            ):
                self.initial_bootstrap_retry_at = now + INITIAL_BOOTSTRAP_RETRY_SECONDS
                print(
                    f"[BOOTSTRAP] Initial bake failed. Will retry in "
                    f"{INITIAL_BOOTSTRAP_RETRY_SECONDS:.0f}s; error={result.get('error', 'unknown error')}"
                )
            if (
                self.master_sentinel is not None
                and result.get("reason") == "emergency_illumination_change"
            ):
                self.master_sentinel.refresh_failed()
            print(f"[BG] Reference refresh rejected: {result.get('error', 'unknown error')}")
            print("[BG] Existing active reference banks remain in use.")

        return references


    def start_automatic(
        self,
        references,
        reason,
        roads_to_refresh=None,
        update_master=None,
        restart=False,
        road_trigger_reasons=None,
    ):
        """Start every automatic refresh in the same illumination-adaptive mode.

        Keeping this policy in one method prevents the density, local-lighting,
        master-sentinel and periodic triggers from accidentally falling back to
        the conservative legacy pixel gate used by ordinary refreshes.
        """
        started = self.start(
            references,
            reason=reason,
            restart=restart,
            roads_to_refresh=roads_to_refresh,
            update_master=update_master,
            # Crucial fix: automatic candidates now use the identical fresh
            # temporal-median capture path as the proven B-key manual bake.
            # The old reference is NOT used as a pixel validity gate, so the
            # new lighting cannot leave old pixels behind in the candidate.
            allow_illumination_adaptation=True,
            manual_fresh_relearn=True,
            road_trigger_reasons=road_trigger_reasons,
        )
        if started:
            print(
                f"[BG] AUTOMATIC FRESH-MEDIAN MODE confirmed: reason={reason} | "
                f"roads={','.join(roads_to_refresh) if roads_to_refresh else 'all four'} | "
                f"old_reference_pixel_gate=OFF | "
                f"minimum_valid_frames={min(self.target_sample_count, max(REFRESH_MIN_VALID_OBSERVATIONS, 2, int(np.ceil(self.target_sample_count * REFRESH_MIN_VALID_FRACTION))))}/{self.target_sample_count}"
            )
        else:
            print(
                f"[BG] Automatic refresh request deferred: reason={reason} | "
                f"active={self.active} | busy={self.busy}"
            )
        return started

    def maybe_start_automatic(self, references):
        """Bootstrap any missing/incompatible inbound ROI banks before traffic control.

        This first-run path is mandatory even when periodic maintenance refreshes
        are disabled. It also uses a retry backoff so an invalid/unstable sample
        window cannot cause a rapid repeated bake loop.
        """
        if self.active or self.busy:
            return

        if not AUTO_INITIAL_BAKE_ENABLED:
            return

        missing_roads = [road for road in ROAD_NAMES if road not in references]
        if missing_roads:
            now = time.monotonic()
            if now < self.initial_bootstrap_retry_at:
                if now - self.last_bootstrap_retry_log >= 5.0:
                    retry_in = self.initial_bootstrap_retry_at - now
                    self.status = f"Initial bake retry in {retry_in:.0f}s"
                    print(
                        f"[BOOTSTRAP] Waiting {retry_in:.1f}s before retrying missing banks: "
                        f"{', '.join(missing_roads)}"
                    )
                    self.last_bootstrap_retry_log = now
                return

            reason = (
                "forced_initial_reference_bootstrap"
                if FORCE_INITIAL_BAKE else "initial_roi_reference_bootstrap"
            )
            if FORCE_INITIAL_BAKE:
                # Do not merge the old bank back into the new baseline. A forced
                # initial bake intentionally starts fresh while leaving the old
                # files on disk until each new bank is atomically committed.
                for road in ROAD_NAMES:
                    references.pop(road, None)
                missing_roads = list(ROAD_NAMES)

            print(
                "[BOOTSTRAP] Missing/incompatible inbound ROI reference banks: "
                f"{', '.join(missing_roads)}. Starting automatic fresh-median bake."
            )
            started = self.start_automatic(
                references,
                reason=reason,
                roads_to_refresh=tuple(missing_roads),
                update_master=False,
                road_trigger_reasons={road: (reason,) for road in missing_roads},
            )
            if started:
                self.initial_bootstrap_attempts += 1
                print(
                    f"[BOOTSTRAP] Attempt {self.initial_bootstrap_attempts} | "
                    f"roads={','.join(missing_roads)} | "
                    f"samples={INITIAL_BOOTSTRAP_SAMPLE_COUNT} x "
                    f"{INITIAL_BOOTSTRAP_SAMPLE_INTERVAL_SECONDS:.1f}s | "
                    f"parallel_workers={min(ROAD_BAKE_WORKERS, len(missing_roads))}"
                )
            return

        if not AUTO_REFRESH_ENABLED:
            return
        now = time.monotonic()
        if now >= self.next_auto_refresh:
            self.start_automatic(references, reason="periodic_automatic")

    def toggle_manual(self, references):
        """Start/stop a fresh manual relearn from the current camera scene.

        Unlike an automatic refresh, the B-key path does not use the old
        reference to decide which pixels are valid. It takes a temporal median
        of the live ROI samples, then merges that candidate into the lighting
        bank. If the on-disk bank was deleted while the program was running,
        the stale in-memory bank for that road is discarded rather than saved
        back to disk.

        Keep the miniature intersection clear during a manual B-key bake.
        Moving objects are suppressed by the temporal median; objects that
        remain in the same location for most samples can enter the reference.
        """
        if self.busy:
            self.status = "BG refresh is reconstructing; please wait"
            print("[BG] Reconstruction is in progress; manual start ignored.")
        elif self.active:
            self.stop_early()
        else:
            started = self.start(
                references,
                reason="manual_fresh_relearn",
                allow_illumination_adaptation=True,
                manual_fresh_relearn=True,
            )
            if started:
                print(
                    "[BG] MANUAL FRESH RELEARN: old reference pixels are NOT used "
                    "as a foreground filter. A temporal median will learn the "
                    "current lighting. Keep the roads clear during sampling."
                )


def create_video_writer():
    writer = cv2.VideoWriter(
        str(VIDEO_PATH),
        cv2.VideoWriter_fourcc(*"mp4v"),
        DISPLAY_FPS,
        (WIDTH, HEIGHT),
        True,
    )
    if not writer.isOpened():
        writer.release()
        raise RuntimeError("Could not open annotated video writer")
    return writer


def draw_signal_overlay(display, signal_state, road_results):
    if display is None:
        raise ValueError("draw_signal_overlay received display=None")
    if signal_state is None:
        cv2.putText(display, "SIGNALS: REFERENCE NOT READY", (10, 85),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)
        return display

    phase = signal_state.get("phase", "ALL_RED")
    green_road = signal_state.get("green_road")
    yellow_road = signal_state.get("yellow_road")
    pending_road = signal_state.get("pending_road")

    green = (0, 220, 0)
    yellow = (0, 220, 255)
    red = (0, 0, 255)
    white = (255, 255, 255)

    cv2.rectangle(display, (5, 75), (WIDTH - 5, 125), (25, 25, 25), -1)
    if phase == "GREEN":
        status, status_colour = f"GREEN: {green_road}", green
    elif phase == "YELLOW":
        status, status_colour = f"YELLOW: {yellow_road}", yellow
    else:
        status, status_colour = "ALL RED - CLEARANCE", red

    cv2.putText(display, status, (15, 96), cv2.FONT_HERSHEY_SIMPLEX, 0.55, status_colour, 2)
    cv2.putText(display, f"Next: {pending_road or 'Selecting'}", (15, 116),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42, white, 1)

    for road in ROAD_NAMES:
        x, y = LABEL_POSITIONS[road]
        if road == green_road and phase == "GREEN":
            colour, state_text = green, "GREEN"
        elif road == yellow_road and phase == "YELLOW":
            colour, state_text = yellow, "YELLOW"
        else:
            colour, state_text = red, "RED"
        occupancy = road_results.get(road, {}).get("occupancy_percent", 0.0)
        cv2.circle(display, (x + 5, y - 5), 7, colour, -1)
        cv2.putText(display, f"{road}: {occupancy:.1f}% {state_text}",
                    (x + 17, y), cv2.FONT_HERSHEY_SIMPLEX, 0.42, colour, 2)
    return display


def main():
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    # `polygons` are the full road corridors and remain the camera-registration
    # geometry. Traffic occupancy uses only the derived inbound half-lanes.
    polygons = load_road_polygons()
    inbound_lane_settings = load_inbound_lane_settings()
    traffic_polygons, lane_diagnostics = derive_inbound_lane_polygons(
        polygons, inbound_lane_settings
    )
    corridor_geometry = create_roi_geometry(polygons)
    roi_geometry = create_roi_geometry(traffic_polygons)
    references = load_road_references(roi_geometry)
    if FORCE_INITIAL_BAKE:
        print(
            "[BOOTSTRAP] FORCE_INITIAL_BAKE=1: all four roads will receive a "
            "fresh baseline. Existing banks are backed up first."
        )
        archive_reference_banks_for_forced_initial_bake()
        references.clear()

    controller = TrafficSignalController()
    camera = Picamera2()
    camera_started = False
    writer = None
    # Exclude full road corridors from the master illumination sentinel, even
    # though occupancy is measured only on inbound lane halves. Outbound traffic
    # must not be mistaken for a broad lighting change.
    master_sentinel = MasterIlluminationSentinel(corridor_geometry)
    refresher = RollingBackgroundRefresher(roi_geometry, master_sentinel)
    density_stability = RoadDensityStabilityMonitor(ROAD_NAMES)
    road_lighting_monitor = RoadLightingChangeMonitor(ROAD_NAMES)
    camera_movement_tracker = CameraMovementROITracker()
    pending_camera_recalibration = None
    camera_recalibration_error = None
    # Manual vertex editor drafts a complete four-road configuration separately
    # from the live polygons. Nothing is persisted until the operator presses S.
    manual_roi_editor = {
        "active": False,
        "selected_index": 0,
        "working_polygons": {
            name: np.asarray(polygons[name], dtype=np.int32).copy()
            for name in ROAD_NAMES
        },
        "edit_points": [],
        "editing": False,
        "edited_roads": set(),
        "status": "",
        "lane_settings": {
            "enabled": bool(inbound_lane_settings.get("enabled", True)),
            "divider_gap_fraction": float(inbound_lane_settings.get("divider_gap_fraction", 0.03)),
            "inbound_side_by_road": dict(inbound_lane_settings.get("inbound_side_by_road", {})),
        },
    }
    latest_densities = {}
    emergency_waiting_for_worker = False

    frame_number = 0
    start_time = time.perf_counter()
    fps_start = start_time
    fps_frames = 0
    measured_fps = 0.0
    processing_ms = 0.0
    cleaned = np.zeros((HEIGHT, WIDTH), dtype=np.uint8)

    try:
        config = camera.create_preview_configuration(
            main={"size": (WIDTH, HEIGHT), "format": CAMERA_FORMAT}
        )
        camera.configure(config)
        camera.start()
        camera_started = True
        time.sleep(1)
        master_sentinel.initialize(camera)
        registration_frame = camera_frame(camera)
        registration_gray = preprocess(registration_frame)
        camera_movement_tracker.initialize(registration_gray, polygons)

        # Start in an all-red state until the controller has valid ROI references
        # and has computed its first density-based decision.
        try:
            send_signal_state_to_esp32(
                {"phase": "ALL_RED", "green_road": None},
                force=True,
            )
        except Exception as exc:
            print(f"Could not request startup all-red state: {exc}")

        # If any reference is absent, start learning almost immediately.
        # Otherwise allow a short warm-up, then periodically refresh.
        if len(references) < len(ROAD_NAMES):
            refresher.next_auto_refresh = time.monotonic() + 3.0
        else:
            refresher.next_auto_refresh = (
                time.monotonic() + AUTO_REFRESH_INITIAL_DELAY_SECONDS
            )

        cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_AUTOSIZE)

        def manual_roi_mouse_callback(event, x, y, flags, userdata):
            if not manual_roi_editor["active"] or not manual_roi_editor["editing"]:
                return
            points = manual_roi_editor["edit_points"]
            road_name = ROAD_NAMES[manual_roi_editor["selected_index"]]
            if event == cv2.EVENT_LBUTTONDOWN:
                if len(points) < 4:
                    points.append([int(x), int(y)])
                    manual_roi_editor["status"] = (
                        f"{road_name}: added vertex {len(points)}/4 at ({x},{y})"
                    )
                else:
                    manual_roi_editor["status"] = "Four vertices already placed; press Enter or right-click to undo."
            elif event == cv2.EVENT_RBUTTONDOWN and points:
                removed = points.pop()
                manual_roi_editor["status"] = f"Removed vertex {removed}; {len(points)}/4 remain."

        cv2.setMouseCallback(WINDOW_NAME, manual_roi_mouse_callback)
        print(f"\nROI-based traffic monitoring with rolling background refresh — V{REFERENCE_BANK_VERSION}")
        print(f"[PATH] Running script: {Path(__file__).resolve()}")
        print(f"[PATH] Current working directory: {Path.cwd()}")
        print(f"[PATH] Active output directory: {OUTPUT_DIR.resolve()}")
        print(f"[PATH] Active road-reference directory: {ROAD_REFERENCES_DIR.resolve()}")
        for road_name in ROAD_NAMES:
            bank_path = ROAD_REFERENCES_DIR / f"{road_name}.npz"
            if bank_path.exists():
                stat = bank_path.stat()
                print(
                    f"[PATH] {road_name}: {bank_path.resolve()} | "
                    f"{stat.st_size} bytes | modified="
                    f"{datetime.fromtimestamp(stat.st_mtime).isoformat(timespec='seconds')}"
                )
            else:
                print(f"[PATH] {road_name}: NO DISK BANK (will bootstrap if refreshed)")
        print("Controls: M=manual vertex ROI editor | B=reference-only fresh bake | G=automatic ROI refit + rebake | Q=quit")
        print("Manual vertex editor: 1-4 select road | E edit road | left-click 4 corners | right-click/U undo | Enter accept road | L/R inbound side | [/] gap | C clear all drafts | S save all ROIs + parallel rebake | Q cancel editor")
        print("Master illumination sentinel monitors all pixels outside the four road ROIs.")
        print("Road-local lighting monitor checks all four inbound lane ROIs and can trigger a targeted lighting re-bake.")
        print(
            "[ROI-LANE] Occupancy is measured on the inbound half of each road corridor; "
            f"default driver side={INBOUND_LANE_DEFAULT_SIDE}, "
            f"divider gap={inbound_lane_settings['divider_gap_fraction']:.2f}."
        )
        print(
            "[CAMERA] Homography features are extracted from road corridors only; "
            f"the central non-planar junction zone is excluded (radius="
            f"{CAMERA_REGISTRATION_JUNCTION_EXCLUSION_RADIUS_PX}px)."
        )
        print("Persistent broad change triggers emergency re-baking; old references remain active until validation.")
        print(
            f"Automatic refresh: {'ON' if AUTO_REFRESH_ENABLED else 'OFF'} | "
            f"interval={AUTO_REFRESH_INTERVAL_SECONDS / 60:.1f} min | "
            f"maintenance_samples={REFRESH_SAMPLE_COUNT} | "
            f"initial_samples={INITIAL_BOOTSTRAP_SAMPLE_COUNT}"
        )
        print(
            "The reduced traffic-light illumination is treated as negligible; "
            "no signal-state-specific references are used."
        )
        print(
            f"Road stability TEST trigger: {ROAD_DENSITY_STABLE_SECONDS:.1f}s of EMA-smoothed "
            f"occupancy within {ROAD_DENSITY_CHANGE_EPSILON_PP:.2f} percentage points; "
            f"EMA alpha={ROAD_DENSITY_EMA_ALPHA:.2f}; "
            f"per-road retry cooldown={ROAD_STABILITY_REFRESH_COOLDOWN_SECONDS:.0f}s."
        )
        print(f"Loaded road reference banks: {len(references)}/{len(ROAD_NAMES)}")
        print(f"[BG-PARALLEL] Per-road reconstruction workers: {ROAD_BAKE_WORKERS} (override with ROAD_BAKE_WORKERS=1..4).")
        print("Eligible density/lighting roads are captured in one shared sample window and reconstructed concurrently.")
        print(f"Reference-bank policy: max {MAX_REFERENCES_PER_ROAD} per road; "
              f"cosine similarity >= {REFERENCE_BANK_COSINE_THRESHOLD:.3f} replaces a similar variant.")
        print(f"Reference directory: {ROAD_REFERENCES_DIR.resolve()}")
        print("Samples are held in RAM; each committed reference bank is reloaded and verified before becoming active.")
        print("[MANUAL] B rebakes references for current ROIs. G regenerates all four road corridors from current pixels, updates camera_config.json, and then rebakes all four references.")
        print("Manual AND automatic candidates use fresh temporal medians; old references are retained only as separate bank variants, never blended pixelwise.")
        print(
            f"Automatic initial bake: {'ON' if AUTO_INITIAL_BAKE_ENABLED else 'OFF'} | "
            f"first-run window={INITIAL_BOOTSTRAP_SAMPLE_COUNT} samples x "
            f"{INITIAL_BOOTSTRAP_SAMPLE_INTERVAL_SECONDS:.1f}s | "
            f"retry={INITIAL_BOOTSTRAP_RETRY_SECONDS:.0f}s | "
            f"force={FORCE_INITIAL_BAKE}"
        )
        print("If an inbound ROI bank is missing or its mask fingerprint is incompatible, the system automatically fresh-bakes it while keeping ESP32 signals ALL_RED.")
        print("Legacy empty_reference.png is ignored for directional ROI bootstrapping; it cannot suppress first-run learning.")
        print(
            f"Live-reference policy: restored active index is preserved; newly installed variant is "
            f"held for {REFERENCE_POST_REFRESH_HOLD_SECONDS:.0f}s; later variant switches require "
            f"a {REFERENCE_SWITCH_MARGIN:.3f} cosine margin for "
            f"{REFERENCE_SWITCH_PERSISTENCE_SECONDS:.1f}s."
        )
        print("All automatic refreshes (periodic, density-stable, road-lighting, master-sentinel) use illumination-adaptive capture.")
        print(f"[TEST] Density stability threshold={ROAD_DENSITY_STABLE_SECONDS:.1f}s using EMA-smoothed occupancy. Set ROAD_DENSITY_STABLE_SECONDS=30 after testing.")
        print(f"[TEST] Density trigger only applies when EMA occupancy >= {ROAD_DENSITY_MIN_OCCUPANCY_PERCENT:.2f}%; empty roads remain IDLE and are not baked by the density trigger.")
        print(f"[TEST] Road lighting detector: tile shift>={ROAD_LIGHTING_TILE_SHIFT_THRESHOLD:.1f}, tiles>={ROAD_LIGHTING_MIN_CHANGED_TILE_RATIO*100:.0f}%, changed-tile mean>={ROAD_LIGHTING_MIN_ABS_SHIFT:.1f}, persistence={ROAD_LIGHTING_PERSISTENCE_SECONDS:.1f}s.")
        print(f"Maintenance pixel validation: at least {min(REFRESH_SAMPLE_COUNT, max(REFRESH_MIN_VALID_OBSERVATIONS, 2, int(np.ceil(REFRESH_SAMPLE_COUNT * REFRESH_MIN_VALID_FRACTION))))}/{REFRESH_SAMPLE_COUNT} valid samples per pixel.")
        print(f"Initial bootstrap pixel validation: at least {min(INITIAL_BOOTSTRAP_SAMPLE_COUNT, max(REFRESH_MIN_VALID_OBSERVATIONS, 2, int(np.ceil(INITIAL_BOOTSTRAP_SAMPLE_COUNT * REFRESH_MIN_VALID_FRACTION))))}/{INITIAL_BOOTSTRAP_SAMPLE_COUNT} valid samples per pixel.")
        print("Density stability is monitored every valid frame, including while another road is baking.")
        print(f"Density-trigger minimum occupancy: {ROAD_DENSITY_MIN_OCCUPANCY_PERCENT:.2f}% (set ROAD_DENSITY_MIN_OCCUPANCY_PERCENT to override).")
        print("Only a density_stable bake latches the density trigger; lighting/manual/periodic bakes do not consume it.")
        print("Preview bottom line shows per-road DENSITY timer state and road-lighting (RL) metrics.")
        print(
            "Camera movement recovery: "
            f"{'ON' if CAMERA_REGISTRATION_ENABLED else 'OFF'} | "
            "ORB feature matching + RANSAC homography, followed by automatic road-pixel "
            "corridor regeneration and fresh inbound ROI derivation | "
            f"requires {CAMERA_REGISTRATION_STABLE_CHECKS} consistent detections."
        )
        print(
            "[CAMERA] Rejected-geometry auto-ROI fallback: "
            f"{'ON' if CAMERA_AUTO_ROI_ON_GEOMETRY_REJECT else 'OFF'} | "
            f"max guide overshoot={CAMERA_AUTO_ROI_MAX_GUIDE_OVERSHOOT_PX:.0f}px | "
            f"requires {CAMERA_REGISTRATION_STABLE_CHECKS} consistent high-confidence estimates."
        )
        print(f"[CAMERA] Registration anchor: {CAMERA_REGISTRATION_PATH.resolve()}")
        print(
            "[CAMERA] Recovery profile: "
            f"features={CAMERA_REGISTRATION_FEATURES}, "
            f"matches>={CAMERA_REGISTRATION_MIN_MATCHES}, "
            f"inliers>={CAMERA_REGISTRATION_MIN_INLIERS}, "
            f"road_support>={CAMERA_REGISTRATION_MIN_SUPPORTED_ROADS} roads x "
            f"{CAMERA_REGISTRATION_MIN_INLIERS_PER_ROAD} inliers, "
            f"inlier_ratio>={CAMERA_REGISTRATION_MIN_INLIER_RATIO:.2f}, "
            f"reproj<={CAMERA_REGISTRATION_MAX_MEDIAN_REPROJECTION_PX:.1f}px, "
            f"ROI_shift>={CAMERA_REGISTRATION_MIN_ROI_SHIFT_PX:.1f}px median "
            f"or {CAMERA_REGISTRATION_MIN_MAX_SHIFT_PX:.1f}px max (deadband), "
            f"stable_checks={CAMERA_REGISTRATION_STABLE_CHECKS}, "
            f"frame_margin={CAMERA_REGISTRATION_FRAME_MARGIN_PX:.0f}px, "
            f"area_ratio=[{CAMERA_REGISTRATION_MIN_AREA_RATIO:.2f},"
            f"{CAMERA_REGISTRATION_MAX_AREA_RATIO:.2f}], "
            f"CLAHE={'ON' if CAMERA_REGISTRATION_CLAHE_ENABLED else 'OFF'}, "
            f"auto_roi_on_geometry_reject={CAMERA_AUTO_ROI_ON_GEOMETRY_REJECT}"
        )

        with LOG_PATH.open("w", newline="") as logfile:
            log = csv.writer(logfile)
            log.writerow([
                "timestamp", "frame",
                "approach_1_occupancy_percent",
                "approach_2_occupancy_percent",
                "approach_3_occupancy_percent",
                "approach_4_occupancy_percent",
                "approach_1_reference_variant", "approach_2_reference_variant",
                "approach_3_reference_variant", "approach_4_reference_variant",
                "fps", "processing_ms",
            ])
            logfile.flush()

            # Keep the last written density snapshot. Reset it after an empty
            # interval so the next detection is always recorded immediately.
            last_logged_densities = None
            last_density_log_time = 0.0

            while True:
                frame_start = time.perf_counter()
                frame = camera_frame(camera)
                gray = preprocess(frame)
                frame_number += 1
                fps_frames += 1

                # Pick up completed background reconstruction without blocking.
                references = refresher.poll_result(references)
                if refresher.last_completed_roads:
                    completed_reason = refresher.last_completed_reason
                    for completed_road in refresher.last_completed_roads:
                        road_reasons = refresher.last_completed_road_reasons.get(
                            completed_road, (completed_reason,)
                        )
                        density_triggered = any(
                            "density_stable" in str(item) for item in road_reasons
                        )
                        if density_triggered:
                            density_stability.mark_refresh_completed(
                                completed_road, latest_densities.get(completed_road)
                            )
                        else:
                            density_stability.mark_other_refresh_completed(
                                completed_road, latest_densities.get(completed_road)
                            )
                        print(
                            f"[BG] Completion classified: road={completed_road} | "
                            f"reasons={road_reasons} | density_trigger_latched={density_triggered}"
                        )
                    refresher.last_completed_roads.clear()
                    refresher.last_completed_reason = ""
                    refresher.last_completed_road_reasons = {}

                if refresher.last_failed_roads:
                    failed_reason = refresher.last_failed_reason
                    for failed_road in refresher.last_failed_roads:
                        density_stability.mark_refresh_failed(
                            failed_road,
                            latest_densities.get(failed_road),
                        )
                    print(f"[BG] Failed refresh bookkeeping: reason={failed_reason}")
                    refresher.last_failed_roads.clear()
                    refresher.last_failed_reason = ""

                # Detect camera movement against a persistent anchor image. A
                # confident, repeated homography transforms all four calibrated
                # polygons. If another reference batch is running, defer the
                # geometry change until that worker has completed.
                camera_recalibrated_this_frame = False
                if pending_camera_recalibration is None and not manual_roi_editor["active"]:
                    detected_movement = camera_movement_tracker.observe(gray)
                    if detected_movement is not None:
                        pending_camera_recalibration = detected_movement
                        print(
                            "[CAMERA] CONFIRMED VIEW MOVEMENT: "
                            f"median ROI shift={detected_movement['median_roi_shift_px']:.1f}px, "
                            f"max={detected_movement['max_roi_shift_px']:.1f}px, "
                            f"inliers={detected_movement['inliers']}/{detected_movement['matches']}."
                        )
                        print("[CAMERA] Holding traffic outputs at ALL_RED while ROIs are recalibrated.")
                        if detected_movement.get("requires_auto_roi_refit"):
                            print(
                                "[CAMERA] Geometry-reject fallback confirmed. "
                                "The current image will be used to generate a fresh camera_config.json."
                            )
                        try:
                            send_signal_state_to_esp32(
                                {"phase": "ALL_RED", "green_road": None}, force=True
                            )
                        except Exception as exc:
                            print(f"[CAMERA] Could not request ALL_RED during recalibration: {exc}")

                if (
                    pending_camera_recalibration is not None
                    and not refresher.active
                    and not refresher.busy
                ):
                    movement = pending_camera_recalibration
                    homography_polygons = movement["polygons"]
                    if movement.get("manual_geometry_refresh"):
                        print(
                            "[MANUAL-ROI] Starting operator-requested full geometry regeneration. "
                            "Current polygons are temporary guides only; all four roads must be "
                            "re-detected from current camera pixels."
                        )
                    try:
                        if movement.get("manual_vertex_roi_edit"):
                            # Manual vertex mode: use the exact clicked corners.
                            # No automatic image refit is applied to operator input.
                            new_polygons = {
                                name: np.asarray(movement["polygons"][name], dtype=np.int32).copy()
                                for name in ROAD_NAMES
                            }
                            new_lane_settings = movement["inbound_lane_settings"]
                            for road_name in ROAD_NAMES:
                                points = new_polygons[road_name]
                                if points.shape != (4, 2) or not cv2.isContourConvex(points):
                                    raise ValueError(f"{road_name}: manually drawn polygon failed quadrilateral validation")
                                if abs(float(cv2.contourArea(points))) < 150:
                                    raise ValueError(f"{road_name}: manually drawn corridor is too small")
                            print("[MANUAL-ROI] Applying the four operator-drawn corridor polygons exactly as clicked.")
                            auto_roi_diagnostics = {"method": "manual_vertices", "roads": {}}
                        else:
                            new_lane_settings = inbound_lane_settings
                            # A normal, high-confidence camera movement must preserve
                            # the operator's carefully placed corridor geometry. The
                            # validated homography is sufficient: transform the four
                            # vertices directly and do NOT run image-based refitting.
                            # Only explicit G/manual geometry refreshes or a rejected
                            # strict transform are allowed to regenerate boundaries.
                            needs_image_refit = should_regenerate_roi_geometry_from_image(movement)
                            refit_frame = None
                            if needs_image_refit:
                                # Seven frames are median-combined for explicit or
                                # fallback image-based road-boundary regeneration.
                                refit_frames = [frame.copy()]
                                for _ in range(6):
                                    time.sleep(0.06)
                                    refit_frames.append(camera_frame(camera))
                                refit_frame = np.median(
                                    np.stack(refit_frames, axis=0), axis=0
                                ).astype(np.uint8)
                            else:
                                print(
                                    "[CAMERA] Strict homography passed. Preserving the "
                                    "manually defined corridor shape; applying only the "
                                    "measured four-vertex perspective transform. No "
                                    "automatic image-based ROI refit will be performed."
                                )
                                new_polygons = {
                                    name: np.asarray(homography_polygons[name], dtype=np.int32).copy()
                                    for name in ROAD_NAMES
                                }
                                auto_roi_diagnostics = {
                                    "method": "validated_homography_preserve_manual_geometry",
                                    "roads": {},
                                }
                        if movement.get("manual_geometry_refresh"):
                            print(
                                "[MANUAL-ROI] Re-fitting all four corridors from the live image; "
                                "the existing polygons are used only as search guides."
                            )
                            # Use the refitter's normal, stricter overlap/area checks for a
                            # same-view manual re-fit. A manually requested operation should
                            # improve geometry, not accept a weak, highly displaced fit.
                            refit_options = None
                        elif movement.get("requires_auto_roi_refit"):
                            print(
                                "[CAMERA] Direct homography ROI transform was rejected: "
                                f"{movement.get('strict_validation_error', 'geometry validation failed')}."
                            )
                            print(
                                "[CAMERA] Starting automatic image-based ROI regeneration "
                                "from clipped homography guides; guide polygons will NOT be saved."
                            )
                            refit_options = {
                                "allow_clipped_guides": True,
                                "minimum_guide_iou": 0.05,
                                "minimum_guide_area_ratio": 0.18,
                                "maximum_guide_area_ratio": 4.0,
                                "seed_fractions": (0.62, 0.82, 1.00, 1.18),
                            }
                        else:
                            refit_options = None

                        should_image_refit = should_regenerate_roi_geometry_from_image(movement)
                        if not movement.get("manual_vertex_roi_edit") and should_image_refit:
                            new_polygons, auto_roi_diagnostics = automatic_refit_corridors(
                                refit_frame, homography_polygons, options=refit_options
                            )
                            for road_name in ROAD_NAMES:
                                info = auto_roi_diagnostics["roads"][road_name]
                                print(
                                    f"[AUTO-ROI] {road_name}: corridor regenerated from current road pixels | "
                                    f"IoU={info['overlap_with_homography_corridor']:.2f} | "
                                    f"area_ratio={info['area_ratio_vs_homography_corridor']:.2f} | "
                                    f"width={info['median_width_px']:.1f}px | "
                                    f"bins={info['valid_bins']}"
                                )
                        elif not movement.get("manual_vertex_roi_edit"):
                            # This is a valid ordinary camera transform. Keep the
                            # exact operator-authored corridor shape; do not replace
                            # it with a newly fitted image-segmentation polygon.
                            new_polygons = {
                                name: np.asarray(homography_polygons[name], dtype=np.int32).copy()
                                for name in ROAD_NAMES
                            }
                            auto_roi_diagnostics = {
                                "method": "validated_homography_preserve_manual_geometry",
                                "roads": {},
                            }

                        # Validate full-road corridors and derive inbound-only masks.
                        new_corridor_geometry = create_roi_geometry(new_polygons)
                        new_traffic_polygons, new_lane_diagnostics = derive_inbound_lane_polygons(
                            new_polygons, new_lane_settings
                        )
                        new_geometry = create_roi_geometry(new_traffic_polygons)
                        save_road_polygons(new_polygons, lane_settings=new_lane_settings)
                        inbound_lane_settings = new_lane_settings

                        polygons = {
                            name: np.asarray(new_polygons[name], dtype=np.int32).copy()
                            for name in ROAD_NAMES
                        }
                        corridor_geometry.clear()
                        corridor_geometry.update(new_corridor_geometry)
                        roi_geometry.clear()
                        roi_geometry.update(new_geometry)
                        lane_diagnostics = new_lane_diagnostics

                        # Existing ROI banks belong to the previous image
                        # coordinates. Do NOT warp or blend them into the new
                        # geometry. Clear them from RAM and fresh-relearn all four
                        # roads in one parallel batch. The old NPZs are atomically
                        # replaced by the new geometry's banks after validation.
                        references.clear()
                        archive_obsolete_road_reference_banks()

                        # Rebuild the master sentinel mask for the moved ROIs and
                        # establish a new current-view master reference baseline.
                        anchor_frames = []
                        for _ in range(CAMERA_REGISTRATION_ANCHOR_FRAMES):
                            anchor_frames.append(preprocess(camera_frame(camera)))
                            time.sleep(0.03)
                        new_anchor_gray = np.median(
                            np.stack(anchor_frames, axis=0), axis=0
                        ).astype(np.uint8)

                        master_sentinel = MasterIlluminationSentinel(corridor_geometry)
                        master_sentinel.reference = new_anchor_gray.copy()
                        master_sentinel._save(
                            new_anchor_gray,
                            len(anchor_frames),
                            mad=np.zeros_like(new_anchor_gray, dtype=np.uint8),
                        )
                        master_sentinel.last_metrics["status"] = "master reference reset after camera movement"
                        refresher.master_sentinel = master_sentinel

                        # Refresh monitor timers because their previous ROI
                        # coordinates no longer describe the current frame.
                        density_stability = RoadDensityStabilityMonitor(ROAD_NAMES)
                        road_lighting_monitor = RoadLightingChangeMonitor(ROAD_NAMES)
                        controller = TrafficSignalController()
                        latest_densities = {}

                        camera_movement_tracker.reanchor(
                            new_anchor_gray, polygons, save=True
                        )
                        if movement.get("manual_vertex_roi_edit"):
                            print(
                                "[MANUAL-ROI] Saved the exact operator-drawn four corridors and inbound sides. "
                                "Old-coordinate reference banks archived."
                            )
                        elif movement.get("manual_geometry_refresh"):
                            print(
                                "[MANUAL-ROI] Updated all four road corridors and inbound lanes "
                                "in camera_config.json. Old-coordinate reference banks archived."
                            )
                        else:
                            print(
                                "[CAMERA] Updated four ROIs and camera_config.json. "
                                "Old-coordinate reference banks cleared from live memory."
                            )
                        rebake_reason = (
                            "manual_vertex_roi_rebake"
                            if movement.get("manual_vertex_roi_edit") else
                            "manual_roi_geometry_rebake"
                            if movement.get("manual_geometry_refresh")
                            else "camera_movement_recalibration"
                        )
                        started = refresher.start_automatic(
                            references,
                            reason=rebake_reason,
                            roads_to_refresh=ROAD_NAMES,
                            update_master=True,
                            road_trigger_reasons={
                                road: (rebake_reason,)
                                for road in ROAD_NAMES
                            },
                        )
                        if not started:
                            raise RuntimeError(
                                "Could not start the mandatory four-road fresh reference bake after ROI movement"
                            )
                        print(
                            f"[CAMERA] PARALLEL RELEARN STARTED for all four roads | "
                            f"workers={ROAD_BAKE_WORKERS} | "
                            f"median ROI shift={movement['median_roi_shift_px']:.1f}px."
                        )
                        pending_camera_recalibration = None
                        camera_recalibration_error = None
                        camera_recalibrated_this_frame = True
                    except Exception as exc:
                        camera_recalibration_error = str(exc)
                        print(
                            f"[CAMERA] ROI recalibration was NOT applied: {exc}. "
                            "The system remains ALL_RED; inspect the config/reference paths before resuming."
                        )
                        pending_camera_recalibration = None
                        camera_movement_tracker.status = "RECALIBRATION FAILED"
                        # Do not silently continue controlling signals with an
                        # uncertain ROI after a camera movement event.
                        try:
                            send_signal_state_to_esp32(
                                {"phase": "ALL_RED", "green_road": None}, force=True
                            )
                        except Exception:
                            pass

                # Monitor non-road pixels against the full-frame master reference.
                # A persistent broad change requests an emergency ROI re-bake.
                sentinel_metrics = (
                    master_sentinel.last_metrics
                    if camera_recalibrated_this_frame or manual_roi_editor["active"]
                    else master_sentinel.evaluate(gray)
                )
                if not manual_roi_editor["active"] and master_sentinel.pending and refresher.busy:
                    # The worker has already frozen its sample window. Let it
                    # finish, then run a clean emergency collection under the
                    # new lighting so pre-change and post-change frames are not mixed.
                    emergency_waiting_for_worker = True

                if (
                    not manual_roi_editor["active"]
                    and master_sentinel.pending
                    and not refresher.busy
                ) or (
                    not manual_roi_editor["active"]
                    and emergency_waiting_for_worker
                    and not refresher.busy
                ):
                    started = refresher.start_automatic(
                        references,
                        reason="emergency_illumination_change",
                        restart=refresher.active,
                    )
                    if started:
                        emergency_waiting_for_worker = False
                        master_sentinel.mark_triggered()
                        print(
                            "[LIGHT] Emergency refresh triggered by master sentinel: "
                            f"shift={sentinel_metrics.get('median_shift', 0.0):.1f}, "
                            f"changed={sentinel_metrics.get('changed_ratio', 0.0) * 100:.1f}%, "
                            f"tiles={sentinel_metrics.get('changed_tile_ratio', 0.0) * 100:.1f}%"
                        )
                else:
                    # Start periodic collection automatically when due.
                    refresher.maybe_start_automatic(references)

                # Capture a small ROI-only sample set at a low rate. Foreground
                # pixels are excluded against the current reference snapshot.
                if not camera_recalibrated_this_frame and not manual_roi_editor["active"]:
                    refresher.maybe_capture(gray)

                road_results = {}
                signal_state = None
                cleaned = np.zeros((HEIGHT, WIDTH), dtype=np.uint8)

                if (len(references) == len(ROAD_NAMES)
                        and pending_camera_recalibration is None
                        and camera_recalibration_error is None
                        and not manual_roi_editor["active"]):
                    road_results, cleaned = process_road_rois(
                        gray, roi_geometry, references
                    )
                    densities = {
                        road: road_results[road]["occupancy_percent"]
                        for road in ROADS
                    }
                    signal_state = controller.update(densities)
                    send_signal_state_to_esp32(
                        signal_state
                    )
                    latest_densities = densities.copy()

                    # Collect ALL roads whose lighting or density trigger is
                    # eligible on this frame. Roads that become eligible while
                    # another batch is running remain eligible and are batched
                    # together after that batch completes.
                    lighting_events = road_lighting_monitor.observe_all(
                        gray, roi_geometry, references
                    ) or []

                    if refresher.active or refresher.busy:
                        blocked_roads = (
                            ROAD_NAMES if refresher.update_master
                            else tuple(refresher.roads_to_refresh)
                        )
                    else:
                        blocked_roads = ()

                    stable_roads = density_stability.observe_all(
                        densities, blocked_roads=blocked_roads
                    )

                    if not refresher.active and not refresher.busy:
                        reasons_by_road = {}
                        lighting_by_road = {event["road"]: event for event in lighting_events}
                        for road in lighting_by_road:
                            reasons_by_road.setdefault(road, []).append("road_lighting_shift")
                        for road in stable_roads:
                            reasons_by_road.setdefault(road, []).append("density_stable")

                        selected_roads = tuple(
                            road for road in ROAD_NAMES if road in reasons_by_road
                        )
                        if selected_roads:
                            road_reason_details = {
                                road: tuple(reasons_by_road[road]) for road in selected_roads
                            }
                            trigger_kinds = sorted({
                                kind for values in road_reason_details.values() for kind in values
                            })
                            batch_reason = "automatic_multi_road_batch:" + "+".join(trigger_kinds)
                            started = refresher.start_automatic(
                                references,
                                reason=batch_reason,
                                roads_to_refresh=selected_roads,
                                update_master=False,
                                road_trigger_reasons=road_reason_details,
                            )
                            if started:
                                print(
                                    f"[BG] PARALLEL ROAD BATCH STARTED: "
                                    f"{', '.join(selected_roads)} | "
                                    f"workers={min(ROAD_BAKE_WORKERS, len(selected_roads))} | "
                                    f"reasons={road_reason_details}"
                                )
                                for road, event in lighting_by_road.items():
                                    road_lighting_monitor.mark_triggered(road)
                                    print(
                                        f"[LIGHT] Batched road lighting trigger: {road} | "
                                        f"changed_tiles={event['tile_ratio'] * 100:.1f}% | "
                                        f"changed_tile_mean={event['mean_abs_shift']:.1f}."
                                    )
                                for road in stable_roads:
                                    density_stability.mark_refresh_started(
                                        road, densities.get(road)
                                    )
                                    metrics = density_stability.last_metrics.get(road, {})
                                    print(
                                        f"[BG] DENSITY STABILITY TRIGGER FIRED: {road} | "
                                        f"stable_for={metrics.get('stable_seconds', 0.0):.2f}s | "
                                        f"raw={metrics.get('raw', 0.0):.3f}% | "
                                        f"ema={metrics.get('ema', 0.0):.3f}%"
                                    )

                display = frame.copy()

                if road_results:
                    changed = cleaned > 0
                    if np.any(changed):
                        red_overlay = display.copy()
                        red_overlay[changed] = (0, 0, 255)
                        display = cv2.addWeighted(
                            display, 0.55, red_overlay, 0.45, 0
                        )

                    # Full road corridor (grey) plus the inbound occupancy
                    # half-lane (cyan). The highlighted region is what contributes
                    # to density; the opposite/outbound half is excluded.
                    for name, item in corridor_geometry.items():
                        cv2.polylines(
                            display, [item["polygon"]], True,
                            (130, 130, 130), 1
                        )
                    lane_overlay = display.copy()
                    for name, item in roi_geometry.items():
                        cv2.fillPoly(lane_overlay, [item["polygon"]], (255, 180, 0))
                    display = cv2.addWeighted(display, 0.90, lane_overlay, 0.10, 0)
                    for name, item in roi_geometry.items():
                        cv2.polylines(
                            display, [item["polygon"]], True,
                            (255, 220, 0), 2
                        )

                    display = draw_signal_overlay(
                        display, signal_state, road_results
                    )
                else:
                    if pending_camera_recalibration is not None:
                        message = "CAMERA MOVEMENT DETECTED - WAITING FOR SAFE RECALIBRATION"
                    elif refresher.reason == "camera_movement_recalibration" and (refresher.active or refresher.busy):
                        message = "CAMERA MOVED - RELEARNING ALL FOUR ROADS"
                    elif camera_recalibration_error:
                        message = "CAMERA ROI RECALIBRATION FAILED - ALL RED"
                    elif refresher.active and refresher.reason in (
                        "initial_roi_reference_bootstrap",
                        "forced_initial_reference_bootstrap",
                    ):
                        message = "INITIAL REFERENCE BAKING - KEEP ALL INBOUND LANES CLEAR"
                    elif refresher.busy and refresher.reason in (
                        "initial_roi_reference_bootstrap",
                        "forced_initial_reference_bootstrap",
                    ):
                        message = "VALIDATING INITIAL REFERENCES - SIGNALS ALL RED"
                    elif len(references) < len(ROAD_NAMES):
                        message = "INITIAL REFERENCES REQUIRED - KEEP CAMERA STILL AND LANES CLEAR"
                    else:
                        message = "NO ROI REFERENCES - BACKGROUND LEARNING STARTING"
                    cv2.putText(
                        display,
                        message,
                        (10, 35), cv2.FONT_HERSHEY_SIMPLEX,
                        0.36, (0, 255, 255), 1
                    )

                if manual_roi_editor["active"]:
                    # Draft geometry preview: existing/current draft corridors
                    # are thin grey; the selected road is green; clicked points
                    # and its temporary polyline are yellow.
                    draft_polygons = manual_roi_editor["working_polygons"]
                    if all(draft_polygons.get(name) is not None for name in ROAD_NAMES):
                        try:
                            draft_lanes, _ = derive_inbound_lane_polygons(
                                draft_polygons, manual_roi_editor["lane_settings"]
                            )
                            lane_tint = display.copy()
                            for road_name in ROAD_NAMES:
                                cv2.fillPoly(
                                    lane_tint,
                                    [np.asarray(draft_lanes[road_name], dtype=np.int32)],
                                    (255, 180, 0),
                                )
                            display = cv2.addWeighted(display, 0.88, lane_tint, 0.12, 0)
                            for road_name in ROAD_NAMES:
                                cv2.polylines(
                                    display,
                                    [np.asarray(draft_lanes[road_name], dtype=np.int32)],
                                    True, (255, 220, 0), 2, cv2.LINE_AA,
                                )
                        except (ValueError, KeyError) as exc:
                            manual_roi_editor["status"] = f"Lane preview: {exc}"[:90]
                    for road_index, road_name in enumerate(ROAD_NAMES):
                        draft_poly = draft_polygons.get(road_name)
                        if draft_poly is None:
                            continue
                        draft_poly = np.asarray(draft_poly, dtype=np.int32)
                        colour = (0, 220, 0) if road_index == manual_roi_editor["selected_index"] else (150, 150, 150)
                        cv2.polylines(display, [draft_poly], True, colour, 2, cv2.LINE_AA)
                        center = np.mean(draft_poly, axis=0).astype(int)
                        cv2.putText(
                            display, road_name, (int(center[0]) + 4, int(center[1]) - 4),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.36, colour, 1, cv2.LINE_AA,
                        )
                        for vertex_index, point in enumerate(draft_poly):
                            cv2.circle(display, tuple(point), 3, colour, -1, cv2.LINE_AA)
                    points = manual_roi_editor["edit_points"]
                    if points:
                        pts = np.asarray(points, dtype=np.int32)
                        for vertex_index, point in enumerate(points):
                            cv2.circle(display, tuple(point), 6, (0, 255, 255), -1, cv2.LINE_AA)
                            cv2.putText(display, str(vertex_index + 1), (point[0] + 7, point[1] - 6),
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 255, 255), 1, cv2.LINE_AA)
                        if len(pts) >= 2:
                            cv2.polylines(display, [pts], False, (0, 255, 255), 2, cv2.LINE_AA)
                        if len(pts) == 4:
                            cv2.polylines(display, [pts], True, (0, 255, 255), 2, cv2.LINE_AA)
                    road_name = ROAD_NAMES[manual_roi_editor["selected_index"]]
                    side = manual_roi_editor["lane_settings"]["inbound_side_by_road"].get(road_name, "left")
                    editor_lines = [
                        f"MANUAL ROI VERTEX EDITOR | {road_name} | inbound={side.upper()} | gap={manual_roi_editor['lane_settings']['divider_gap_fraction']:.3f}",
                        "1-4 select road | E edit | click 4 outer corners in perimeter order (clockwise or anticlockwise)",
                        "right-click/U undo | ENTER accept | L/R inbound | [/] gap | C clear | S save + rebake | Q cancel",
                        manual_roi_editor["status"][:90],
                    ]
                    panel_h = 78
                    cv2.rectangle(display, (0, 0), (WIDTH, panel_h), (20, 20, 20), -1)
                    for line_index, text_line in enumerate(editor_lines):
                        cv2.putText(display, text_line, (7, 17 + line_index * 19),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.36,
                                    (0, 255, 255) if line_index == 3 else (255, 255, 255),
                                    1, cv2.LINE_AA)

                processing_ms = (
                    time.perf_counter() - frame_start
                ) * 1000.0

                status = (
                    f"FPS: {measured_fps:.1f} | "
                    f"Process: {processing_ms:.1f} ms | "
                    f"Frame: {frame_number}"
                )
                cv2.putText(
                    display, status, (10, 60),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.48,
                    (0, 255, 255), 1
                )

                # Show actual road-local lighting metrics, not just the master
                # sentinel. The master sentinel intentionally excludes road ROIs,
                # so displaying only its status can misleadingly say "lighting
                # stable" while a road-local lighting detector sees a change.
                camera_status = camera_movement_tracker.status[:22]
                if pending_camera_recalibration is not None:
                    camera_status = "MOVE DETECTED / WAITING"
                elif camera_recalibration_error:
                    camera_status = "ROI RECALIBRATION ERROR"
                bg_status = f"CAM:{camera_status} | {refresher.status}"[:95]
                density_parts = []
                for road_name in ROAD_NAMES:
                    dm = density_stability.last_metrics.get(road_name, {})
                    stable = float(dm.get("stable_seconds", 0.0))
                    ready = bool(dm.get("ready", False))
                    latched = bool(dm.get("latched", False))
                    blocked = bool(dm.get("blocked", False))
                    active_density = bool(dm.get("active", True))
                    if not active_density:
                        state = "IDLE"
                    elif ready:
                        state = "READY"
                    elif latched:
                        state = "LATCH"
                    elif blocked:
                        state = "BUSY"
                    else:
                        state = f"{stable:.0f}/{ROAD_DENSITY_STABLE_SECONDS:.0f}s"
                    density_parts.append(f"D{road_name[-1]}:{state}")
                density_status = "DENSITY " + " ".join(density_parts)

                road_light_parts = []
                for road_name in ROAD_NAMES:
                    metric = road_lighting_monitor.last_metrics.get(road_name, {})
                    ratio = float(metric.get("tile_ratio", 0.0)) * 100.0
                    hit_shift = float(metric.get("changed_tile_mean_abs_shift", 0.0))
                    candidate = bool(metric.get("candidate", False))
                    road_light_parts.append(
                        f"{road_name[-1]}:{ratio:.0f}%/{hit_shift:.0f}{'!' if candidate else ''}"
                    )
                road_light_status = "RL " + " ".join(road_light_parts)
                cv2.putText(
                    display,
                    bg_status,
                    (10, HEIGHT - 22),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.32,
                    (0, 255, 255),
                    1,
                )
                cv2.putText(
                    display,
                    (density_status + " | " + road_light_status)[:115],
                    (10, HEIGHT - 7),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.30,
                    (0, 255, 255),
                    1,
                )

                if ENABLE_VIDEO_RECORDING:
                    if writer is None:
                        writer = create_video_writer()
                    writer.write(np.ascontiguousarray(display))

                cv2.imshow(WINDOW_NAME, display)

                if frame_number % MASK_SAVE_INTERVAL == 0:
                    cv2.imwrite(str(MASK_PATH), cleaned)

                if road_results:
                    current_densities = {
                        road: float(road_results.get(road, {}).get("occupancy_percent", 0.0))
                        for road in ROAD_NAMES
                    }
                    has_detection = any(
                        value > LOG_MIN_DETECTION_PERCENT
                        for value in current_densities.values()
                    )
                    now_mono = time.monotonic()
                    should_write_density_log = False

                    if not has_detection:
                        # Do not write empty-road frames. Reset the comparison
                        # baseline so the next vehicle detection is logged first.
                        last_logged_densities = None
                    elif last_logged_densities is None:
                        should_write_density_log = True
                    else:
                        # A newly occupied approach is worth logging even when
                        # its first measured percentage is smaller than the
                        # normal change threshold.
                        newly_detected_road = any(
                            current_densities[road] > LOG_MIN_DETECTION_PERCENT
                            and last_logged_densities[road] <= LOG_MIN_DETECTION_PERCENT
                            for road in ROAD_NAMES
                        )
                        enough_time_elapsed = (
                            now_mono - last_density_log_time >= LOG_MIN_INTERVAL_SECONDS
                        )
                        if newly_detected_road and enough_time_elapsed:
                            should_write_density_log = True
                        elif enough_time_elapsed:
                            largest_change = max(
                                abs(current_densities[road] - last_logged_densities[road])
                                for road in ROAD_NAMES
                            )
                            should_write_density_log = (
                                largest_change >= LOG_DENSITY_CHANGE_THRESHOLD_PP
                            )

                    if should_write_density_log:
                        timestamp = datetime.now().isoformat(timespec="milliseconds")
                        log.writerow([
                            timestamp,
                            frame_number,
                            round(current_densities["approach_1"], 2),
                            round(current_densities["approach_2"], 2),
                            round(current_densities["approach_3"], 2),
                            round(current_densities["approach_4"], 2),
                            road_results["approach_1"].get("active_reference_index", 0) + 1,
                            road_results["approach_2"].get("active_reference_index", 0) + 1,
                            road_results["approach_3"].get("active_reference_index", 0) + 1,
                            road_results["approach_4"].get("active_reference_index", 0) + 1,
                            round(measured_fps, 2),
                            round(processing_ms, 2),
                        ])
                        logfile.flush()
                        last_logged_densities = current_densities.copy()
                        last_density_log_time = now_mono

                        scores = " | ".join(
                            f"{name}={current_densities[name]:.2f}%"
                            for name in ROAD_NAMES
                        )
                        ref_summary = " | ".join(
                            f"{road}:v{road_results[road].get('active_reference_index', 0) + 1}/"
                            f"{road_results[road].get('reference_bank_size', 1)}"
                            f"#{road_results[road].get('reference_id', 'unknown')}"
                            for road in ROAD_NAMES
                        )
                        print(
                            f"[DENSITY-LOG] {timestamp} | {scores} | {ref_summary} | "
                            f"FPS={measured_fps:.1f} | "
                            f"Processing={processing_ms:.1f} ms | "
                            f"BG={refresher.status} | "
                            f"LIGHT_SHIFT={master_sentinel.last_metrics.get('median_shift', 0.0):.1f} | "
                            f"LIGHT_CHANGED={master_sentinel.last_metrics.get('changed_ratio', 0.0) * 100:.1f}%"
                        )

                        scores = " | ".join(
                            f"{name}={road_results[name]['occupancy_percent']:.1f}%"
                            for name in ROAD_NAMES
                        )
                        ref_summary = " | ".join(
                            f"{road}:v{road_results[road].get('active_reference_index', 0) + 1}/"
                            f"{road_results[road].get('reference_bank_size', 1)}"
                            f"#{road_results[road].get('reference_id', 'unknown')}"
                            for road in ROAD_NAMES
                        )
                        print(
                            f"{timestamp} | {scores} | {ref_summary} | "
                            f"FPS={measured_fps:.1f} | "
                            f"Processing={processing_ms:.1f} ms | "
                            f"BG={refresher.status} | "
                            f"LIGHT_SHIFT={master_sentinel.last_metrics.get('median_shift', 0.0):.1f} | "
                            f"LIGHT_CHANGED={master_sentinel.last_metrics.get('changed_ratio', 0.0) * 100:.1f}%"
                        )

                key = cv2.waitKey(1) & 0xFF

                # End-to-end FPS includes rendering and GUI wait.
                fps_elapsed = time.perf_counter() - fps_start
                if fps_elapsed >= 1.0:
                    measured_fps = fps_frames / fps_elapsed
                    fps_frames = 0
                    fps_start = time.perf_counter()

                if manual_roi_editor["active"]:
                    selected_name = ROAD_NAMES[manual_roi_editor["selected_index"]]
                    if key in (ord("1"), ord("2"), ord("3"), ord("4")) and not manual_roi_editor["editing"]:
                        manual_roi_editor["selected_index"] = int(chr(key)) - 1
                        manual_roi_editor["status"] = f"Selected {ROAD_NAMES[manual_roi_editor['selected_index']]}. Press E to place four vertices."
                    elif key in (ord("e"), ord("E")):
                        manual_roi_editor["editing"] = True
                        manual_roi_editor["edit_points"] = []
                        manual_roi_editor["status"] = f"{selected_name}: click four corners in order around the road corridor."
                    elif key in (10, 13) and manual_roi_editor["editing"]:
                        points = manual_roi_editor["edit_points"]
                        if len(points) != 4:
                            manual_roi_editor["status"] = f"Need exactly four vertices; currently {len(points)}."
                        else:
                            poly = np.asarray(points, dtype=np.int32)
                            if not cv2.isContourConvex(poly):
                                manual_roi_editor["status"] = "Rejected: vertices must form a convex, non-crossing quadrilateral. Undo/redraw."
                            elif abs(float(cv2.contourArea(poly))) < 150:
                                manual_roi_editor["status"] = "Rejected: polygon too small. Redraw the four corners."
                            else:
                                manual_roi_editor["working_polygons"][selected_name] = poly.copy()
                                manual_roi_editor["edited_roads"].add(selected_name)
                                manual_roi_editor["editing"] = False
                                manual_roi_editor["edit_points"] = []
                                manual_roi_editor["status"] = f"Accepted {selected_name}. Select another approach and press E."
                                print(f"[MANUAL-ROI] {selected_name}: accepted four manually placed vertices.")
                    elif key in (ord("u"), ord("U")) and manual_roi_editor["editing"] and manual_roi_editor["edit_points"]:
                        removed = manual_roi_editor["edit_points"].pop()
                        manual_roi_editor["status"] = f"Removed last vertex {removed}; {len(manual_roi_editor['edit_points'])}/4 remain."
                    elif key in (ord("l"), ord("L")):
                        manual_roi_editor["lane_settings"]["inbound_side_by_road"][selected_name] = "left"
                        manual_roi_editor["status"] = f"{selected_name}: inbound half set to driver's LEFT."
                    elif key in (ord("r"), ord("R")):
                        manual_roi_editor["lane_settings"]["inbound_side_by_road"][selected_name] = "right"
                        manual_roi_editor["status"] = f"{selected_name}: inbound half set to driver's RIGHT."
                    elif key == ord("["):
                        manual_roi_editor["lane_settings"]["divider_gap_fraction"] = max(
                            0.0, manual_roi_editor["lane_settings"]["divider_gap_fraction"] - 0.005
                        )
                        manual_roi_editor["status"] = f"Divider gap={manual_roi_editor['lane_settings']['divider_gap_fraction']:.3f}"
                    elif key == ord("]"):
                        manual_roi_editor["lane_settings"]["divider_gap_fraction"] = min(
                            0.20, manual_roi_editor["lane_settings"]["divider_gap_fraction"] + 0.005
                        )
                        manual_roi_editor["status"] = f"Divider gap={manual_roi_editor['lane_settings']['divider_gap_fraction']:.3f}"
                    elif key in (ord("c"), ord("C")) and not manual_roi_editor["editing"]:
                        manual_roi_editor["working_polygons"] = {name: None for name in ROAD_NAMES}
                        manual_roi_editor["edited_roads"] = set()
                        manual_roi_editor["status"] = "All four drafts cleared. Select road 1-4, press E, and click four vertices for each."
                    elif key in (ord("s"), ord("S")) and not manual_roi_editor["editing"]:
                        try:
                            event = make_manual_vertex_roi_event(
                                manual_roi_editor["working_polygons"],
                                manual_roi_editor["lane_settings"],
                            )
                            pending_camera_recalibration = event
                            manual_roi_editor["active"] = False
                            camera_movement_tracker.status = "MANUAL VERTEX ROI PENDING"
                            camera_recalibration_error = None
                            print(
                                "[MANUAL-ROI] S pressed: all four manually drawn corridors and inbound lanes validated. "
                                "Saving geometry and starting the parallel fresh reference bake."
                            )
                            try:
                                send_signal_state_to_esp32(
                                    {"phase": "ALL_RED", "green_road": None}, force=True
                                )
                            except Exception as exc:
                                print(f"[MANUAL-ROI] Could not request ALL_RED before manual ROI bake: {exc}")
                        except Exception as exc:
                            manual_roi_editor["status"] = f"Save rejected: {exc}"
                            print(f"[MANUAL-ROI] Save rejected: {exc}")
                    elif key in (ord("q"), ord("Q"), 27):
                        manual_roi_editor["active"] = False
                        manual_roi_editor["editing"] = False
                        manual_roi_editor["edit_points"] = []
                        manual_roi_editor["status"] = "Manual ROI edits cancelled; live configuration unchanged."
                        print("[MANUAL-ROI] Editor cancelled; no configuration changes were saved.")
                else:
                    if key in (ord("m"), ord("M")):
                        if pending_camera_recalibration is not None or refresher.active or refresher.busy:
                            print("[MANUAL-ROI] Cannot enter vertex editor while a camera recalibration or reference bake is active.")
                        else:
                            manual_roi_editor["working_polygons"] = {
                                name: np.asarray(polygons[name], dtype=np.int32).copy()
                                for name in ROAD_NAMES
                            }
                            manual_roi_editor["edit_points"] = []
                            manual_roi_editor["editing"] = False
                            manual_roi_editor["edited_roads"] = set()
                            manual_roi_editor["active"] = True
                            manual_roi_editor["status"] = "Drafts copied from current config. Select road 1-4, press E, click four corners."
                            try:
                                send_signal_state_to_esp32(
                                    {"phase": "ALL_RED", "green_road": None}, force=True
                                )
                            except Exception as exc:
                                print(f"[MANUAL-ROI] Could not request ALL_RED while entering editor: {exc}")
                            print("[MANUAL-ROI] Vertex editor active. Drafts are not saved until S is pressed.")
                    elif key in (ord("b"), ord("B")):
                        if pending_camera_recalibration is not None:
                            print("[MANUAL] Reference-only bake ignored: an ROI recalibration is already pending.")
                        else:
                            refresher.toggle_manual(references)
                    elif key in (ord("g"), ord("G")):
                        if pending_camera_recalibration is not None:
                            print("[MANUAL-ROI] Request ignored: another camera/ROI recalibration is already pending.")
                        else:
                            try:
                                pending_camera_recalibration = make_manual_roi_regeneration_event(polygons)
                                camera_movement_tracker.status = "MANUAL ROI REGEN PENDING"
                                camera_recalibration_error = None
                                print(
                                    "[MANUAL-ROI] G pressed: queued automatic image-based geometry regeneration. "
                                    "Current polygons are search guides only."
                                )
                                try:
                                    send_signal_state_to_esp32(
                                        {"phase": "ALL_RED", "green_road": None}, force=True
                                    )
                                except Exception as exc:
                                    print(f"[MANUAL-ROI] Could not request ALL_RED before geometry regeneration: {exc}")
                            except Exception as exc:
                                print(f"[MANUAL-ROI] Request rejected before starting: {exc}")
                    elif key in (ord("q"), ord("Q"), 27):
                        break

    except KeyboardInterrupt:
        print("\nStopped by keyboard.")
    finally:
        if refresher.active:
            refresher.stop_early()
        if refresher.busy and refresher.worker is not None:
            print("Waiting for background reference writer to finish...")
            refresher.worker.join(timeout=10.0)
        try:
            send_signal_state_to_esp32(
                {"phase": "ALL_RED", "green_road": None},
                force=True
            )
        except Exception as exc:
            print(f"Could not request final all-red state: {exc}")

        cv2.imwrite(str(MASK_PATH), cleaned)
        if camera_started:
            camera.stop()
            camera.close()
        if writer is not None:
            writer.release()
        cv2.destroyAllWindows()

        print("\nProcessing stopped.")
        print(f"Runtime: {time.perf_counter() - start_time:.1f} seconds")
        print(f"Occupancy log: {LOG_PATH.resolve()}")
        print(f"Latest difference mask: {MASK_PATH.resolve()}")
        if ENABLE_VIDEO_RECORDING:
            print(f"Annotated video: {VIDEO_PATH.resolve()}")
        print(f"Road ROI references: {ROAD_REFERENCES_DIR.resolve()}")
        print(f"Master illumination reference: {MASTER_REFERENCE_PATH.resolve()}")
        print(f"Camera registration anchor: {CAMERA_REGISTRATION_PATH.resolve()}")


if __name__ == "__main__":
    main()
