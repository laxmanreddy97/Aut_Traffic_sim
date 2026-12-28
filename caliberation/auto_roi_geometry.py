#!/usr/bin/env python3
"""Guided automatic four-road ROI geometry generator for the Raspberry Pi 5 setup.

This utility deliberately starts from an EMPTY calibration. It never reads or
migrates an existing camera_config.json. The operator supplies only five points:
1) the approximate centre of the junction, and
2) one seed point on the asphalt of each approach.

For each approach, a Lab-colour model from the seed patch is used to segment the
road surface inside a directional wedge. A connected component is selected,
road-edge samples are measured in longitudinal bins, robust lines are fitted,
and a convex full-road corridor quadrilateral is generated. The familiar
traffic_lane_roi settings are saved alongside the corridors. The main traffic
script then performs its normal automatic fresh-median reference bootstrap.

This is guided automatic geometry generation, not an unverified zero-click road
semantic segmentation model. Always inspect the coloured preview before saving.
"""

from __future__ import annotations

import argparse
import json
import math
import shutil
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Dict, Tuple

import cv2
import numpy as np

WIDTH = 640
HEIGHT = 480
CAMERA_FORMAT = "RGB888"
ROAD_NAMES = ("approach_1", "approach_2", "approach_3", "approach_4")
WINDOW_NAME = "Automatic Road ROI Geometry"

ROAD_COLORS = {
    "approach_1": (0, 220, 255),
    "approach_2": (255, 160, 0),
    "approach_3": (255, 0, 220),
    "approach_4": (0, 220, 0),
}
LANE_COLOR = (255, 255, 0)

# Segmentation/generation defaults. Exposed through CLI for tuning.
SEED_PATCH_RADIUS = 7
LAB_L_SCALE_MIN = 30.0
LAB_A_SCALE_MIN = 10.0
LAB_B_SCALE_MIN = 10.0
LAB_DISTANCE_LIMIT = 3.0
WEDGE_HALF_ANGLE_DEG = 24.0
WEDGE_MIN_HALF_WIDTH_PX = 20.0
MORPH_CLOSE_SIZE = 9
LONGITUDINAL_BIN_PX = 8
MIN_PIXELS_PER_BIN = 10
MIN_VALID_BINS = 8
MIN_CORRIDOR_AREA = 500
MIN_CORRIDOR_WIDTH = 22.0
MAX_CORRIDOR_WIDTH = 260.0
DIVIDER_GAP_DEFAULT = 0.03


def camera_frame(camera):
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
    return np.ascontiguousarray(frame)


def robust_line_fit(s_values: np.ndarray, t_values: np.ndarray):
    """Fit t = m*s + c and reject large residual outliers once."""
    s = np.asarray(s_values, np.float32)
    t = np.asarray(t_values, np.float32)
    if len(s) < MIN_VALID_BINS:
        raise ValueError("Not enough road-edge bins to fit corridor edges")
    m, c = np.polyfit(s, t, 1)
    residual = np.abs(t - (m * s + c))
    med = float(np.median(residual))
    mad = float(np.median(np.abs(residual - med)))
    limit = max(5.0, med + 3.5 * 1.4826 * mad)
    keep = residual <= limit
    if int(np.count_nonzero(keep)) >= MIN_VALID_BINS:
        m, c = np.polyfit(s[keep], t[keep], 1)
    return float(m), float(c), int(np.count_nonzero(keep))


def validate_quad(points, name="road"):
    pts = np.asarray(points, dtype=np.float32).reshape(-1, 2)
    if pts.shape != (4, 2) or not np.isfinite(pts).all():
        return False, f"{name}: expected four finite corners"
    if (pts[:, 0] < 0).any() or (pts[:, 0] >= WIDTH).any() or (pts[:, 1] < 0).any() or (pts[:, 1] >= HEIGHT).any():
        return False, f"{name}: one or more corners are outside the frame"
    poly = np.round(pts).astype(np.int32)
    if not cv2.isContourConvex(poly):
        return False, f"{name}: generated corridor is not convex"
    area = abs(float(cv2.contourArea(pts)))
    if area < MIN_CORRIDOR_AREA:
        return False, f"{name}: generated corridor is too small ({area:.0f}px)"
    edges = np.linalg.norm(np.roll(pts, -1, axis=0) - pts, axis=1)
    pair0, pair1 = float(edges[0] + edges[2]), float(edges[1] + edges[3])
    if min(pair0, pair1) < 15 or max(pair0, pair1) / max(min(pair0, pair1), 1e-6) < 1.12:
        return False, f"{name}: ambiguous corridor axis"
    return True, ""


def derive_inbound_lane_polygons(corridors: Dict[str, np.ndarray], side_map: Dict[str, str], gap: float):
    """Generate driver's-left/right half-lane polygons using the V5.3.9 convention."""
    quads = {name: np.asarray(corridors[name], np.float32).reshape(4, 2) for name in ROAD_NAMES}
    end_pairs = {}
    end_midpoints = {}
    for name, quad in quads.items():
        edge_lengths = np.linalg.norm(np.roll(quad, -1, axis=0) - quad, axis=1)
        pair_a = float(edge_lengths[0] + edge_lengths[2])
        pair_b = float(edge_lengths[1] + edge_lengths[3])
        short_edge = 0 if pair_a < pair_b else 1
        opposite_edge = (short_edge + 2) % 4
        end_pairs[name] = (short_edge, opposite_edge)
        end_midpoints[name] = (
            (quad[short_edge] + quad[(short_edge + 1) % 4]) / 2.0,
            (quad[opposite_edge] + quad[(opposite_edge + 1) % 4]) / 2.0,
        )

    import itertools
    best_choice, best_cost = None, float("inf")
    for choices in itertools.product((0, 1), repeat=4):
        points = np.stack([end_midpoints[name][choices[i]] for i, name in enumerate(ROAD_NAMES)])
        center = points.mean(axis=0)
        cost = float(np.mean(np.sum((points - center) ** 2, axis=1)))
        if cost < best_cost:
            best_choice, best_cost = choices, cost

    lanes = {}
    gap = float(np.clip(gap, 0.0, 0.20))
    for index, name in enumerate(ROAD_NAMES):
        quad = quads[name]
        inner_edge, outer_edge = end_pairs[name]
        if best_choice[index] == 1:
            inner_edge, outer_edge = outer_edge, inner_edge
        inner_mid = (quad[inner_edge] + quad[(inner_edge + 1) % 4]) / 2.0
        outer_mid = (quad[outer_edge] + quad[(outer_edge + 1) % 4]) / 2.0
        travel = inner_mid - outer_mid
        norm = float(np.linalg.norm(travel))
        if norm < 10:
            raise ValueError(f"{name}: cannot determine inbound direction")
        left_normal = np.asarray([travel[1], -travel[0]], np.float32) / norm
        inner_a = quad[(inner_edge + 1) % 4]
        outer_a = quad[(inner_edge + 2) % 4]
        inner_b = quad[inner_edge]
        outer_b = quad[(inner_edge + 3) % 4]
        mid_mid = (inner_mid + outer_mid) / 2.0
        score_a = float(np.dot((inner_a + outer_a) / 2.0 - mid_mid, left_normal))
        score_b = float(np.dot((inner_b + outer_b) / 2.0 - mid_mid, left_normal))
        side = side_map.get(name, "left")
        choose_a = score_a >= score_b if side == "left" else score_a < score_b
        if choose_a:
            inner_boundary, outer_boundary = inner_a, outer_a
        else:
            inner_boundary, outer_boundary = inner_b, outer_b
        inner_divider = inner_mid + gap * (inner_boundary - inner_mid)
        outer_divider = outer_mid + gap * (outer_boundary - outer_mid)
        lane = np.round(np.stack([inner_divider, inner_boundary, outer_boundary, outer_divider])).astype(np.int32)
        lane_area = abs(float(cv2.contourArea(lane.astype(np.float32))))
        full_area = abs(float(cv2.contourArea(quad)))
        ratio = lane_area / max(full_area, 1.0)
        if not 0.25 <= ratio <= 0.75 or not cv2.isContourConvex(lane):
            raise ValueError(f"{name}: inbound half-lane failed validation (area ratio={ratio:.2f})")
        lanes[name] = lane
    return lanes


def generate_corridor(frame_bgr, junction_center, seed_point, road_name, options=None):
    """Infer a full-road convex quadrilateral from a centre and one asphalt seed.

    The method is deliberately local: the seed's robust Lab colour model is
    applied only inside an angular wedge pointing from the junction to the seed.
    The connected road component supplies cross-road samples; robust linear fits
    to the two lateral boundaries produce the four corridor corners.
    """
    cfg = options or {}
    cx, cy = map(float, junction_center)
    sx, sy = map(float, seed_point)
    direction = np.asarray([sx - cx, sy - cy], np.float32)
    seed_distance = float(np.linalg.norm(direction))
    if seed_distance < 35:
        raise ValueError(f"{road_name}: seed is too close to junction centre; choose a point on the road arm")
    direction /= seed_distance
    normal = np.asarray([-direction[1], direction[0]], np.float32)

    lab = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
    radius = int(cfg.get("seed_patch_radius", SEED_PATCH_RADIUS))
    x0, x1 = max(0, int(sx) - radius), min(WIDTH, int(sx) + radius + 1)
    y0, y1 = max(0, int(sy) - radius), min(HEIGHT, int(sy) + radius + 1)
    patch = lab[y0:y1, x0:x1].reshape(-1, 3)
    if len(patch) < 25:
        raise ValueError(f"{road_name}: seed patch is too close to the image edge")
    median = np.median(patch, axis=0)
    mad = np.median(np.abs(patch - median), axis=0) * 1.4826
    scales = np.maximum(mad * 2.5, np.asarray([
        float(cfg.get("lab_l_scale_min", LAB_L_SCALE_MIN)),
        float(cfg.get("lab_a_scale_min", LAB_A_SCALE_MIN)),
        float(cfg.get("lab_b_scale_min", LAB_B_SCALE_MIN)),
    ], np.float32))

    diff = (lab - median) / scales
    colour_distance = np.sqrt(np.sum(diff * diff, axis=2))

    yy, xx = np.mgrid[0:HEIGHT, 0:WIDTH].astype(np.float32)
    dx, dy = xx - cx, yy - cy
    longitudinal = dx * direction[0] + dy * direction[1]
    lateral = dx * normal[0] + dy * normal[1]
    half_angle = math.radians(float(cfg.get("wedge_half_angle_deg", WEDGE_HALF_ANGLE_DEG)))
    half_width = np.maximum(float(cfg.get("wedge_min_half_width_px", WEDGE_MIN_HALF_WIDTH_PX)),
                            np.maximum(longitudinal, 0) * math.tan(half_angle))
    wedge = (longitudinal >= 8) & (np.abs(lateral) <= half_width)
    threshold = float(cfg.get("lab_distance_limit", LAB_DISTANCE_LIMIT))
    raw_mask = ((colour_distance <= threshold) & wedge).astype(np.uint8) * 255

    close_size = int(cfg.get("morph_close_size", MORPH_CLOSE_SIZE))
    close_size = max(3, close_size | 1)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (close_size, close_size))
    mask = cv2.morphologyEx(raw_mask, cv2.MORPH_CLOSE, kernel, iterations=2)

    # Select the connected component containing the clicked seed, or the closest
    # component within a small neighbourhood if its exact pixel is a marking.
    seed_x, seed_y = int(round(sx)), int(round(sy))
    count, labels, stats, centroids = cv2.connectedComponentsWithStats(mask, 8)
    label = int(labels[seed_y, seed_x])
    if label == 0:
        candidates = []
        for idx in range(1, count):
            px, py = centroids[idx]
            distance = math.hypot(float(px) - sx, float(py) - sy)
            if distance <= 28:
                candidates.append((distance, idx))
        if not candidates:
            raise ValueError(f"{road_name}: seed did not connect to a road-coloured region; click on the asphalt, not a marking")
        label = min(candidates)[1]

    component = (labels == label).astype(np.uint8) * 255
    # Re-apply wedge to prevent the selected blob from leaking across the central junction.
    component[~wedge] = 0
    ys, xs = np.where(component > 0)
    if len(xs) < 500:
        raise ValueError(f"{road_name}: segmented road area is too small ({len(xs)} pixels)")

    s_values = longitudinal[ys, xs]
    t_values = lateral[ys, xs]
    s_min = max(8.0, float(np.percentile(s_values, 1)))
    s_max = float(np.percentile(s_values, 99.5))
    if s_max - s_min < 90:
        raise ValueError(f"{road_name}: detected road arm is too short ({s_max - s_min:.1f}px)")

    bin_px = int(cfg.get("longitudinal_bin_px", LONGITUDINAL_BIN_PX))
    centers, lows, highs = [], [], []
    for start in np.arange(s_min, s_max, bin_px):
        in_bin = (s_values >= start) & (s_values < start + bin_px)
        vals = t_values[in_bin]
        if len(vals) < int(cfg.get("min_pixels_per_bin", MIN_PIXELS_PER_BIN)):
            continue
        centers.append(float(start + bin_px / 2))
        lows.append(float(np.percentile(vals, 3)))
        highs.append(float(np.percentile(vals, 97)))

    if len(centers) < int(cfg.get("min_valid_bins", MIN_VALID_BINS)):
        raise ValueError(f"{road_name}: only {len(centers)} useful road-width slices were found")

    centers = np.asarray(centers, np.float32)
    lows = np.asarray(lows, np.float32)
    highs = np.asarray(highs, np.float32)
    widths = highs - lows
    median_width = float(np.median(widths))
    min_w = float(cfg.get("min_corridor_width", MIN_CORRIDOR_WIDTH))
    max_w = float(cfg.get("max_corridor_width", MAX_CORRIDOR_WIDTH))
    if not min_w <= median_width <= max_w:
        raise ValueError(f"{road_name}: estimated median road width {median_width:.1f}px is implausible")

    # Reject bins that are likely clutter/seed-colour objects, while retaining
    # perspective width variation along the arm.
    width_keep = (widths >= max(min_w * 0.55, median_width * 0.32)) & \
                 (widths <= min(max_w, median_width * 2.4))
    centers, lows, highs = centers[width_keep], lows[width_keep], highs[width_keep]
    if len(centers) < int(cfg.get("min_valid_bins", MIN_VALID_BINS)):
        raise ValueError(f"{road_name}: road-width slices are too inconsistent; choose a cleaner seed or tune segmentation")

    m_lo, c_lo, kept_lo = robust_line_fit(centers, lows)
    m_hi, c_hi, kept_hi = robust_line_fit(centers, highs)
    s0 = float(centers.min() - bin_px / 2)

    def to_image(s, t):
        point = np.asarray([cx, cy], np.float32) + direction * s + normal * t
        return point

    def edge_pair_inside(s_value, margin=1.0):
        lo = m_lo * s_value + c_lo
        hi = m_hi * s_value + c_hi
        points = np.stack([to_image(s_value, lo), to_image(s_value, hi)])
        return bool(
            (points[:, 0] >= margin).all() and (points[:, 0] <= WIDTH - 1 - margin).all()
            and (points[:, 1] >= margin).all() and (points[:, 1] <= HEIGHT - 1 - margin).all()
        )

    # Roads often continue beyond the camera frame. Instead of rejecting an
    # otherwise good road, terminate the visible corridor at the furthest
    # longitudinal slice where BOTH fitted road edges remain inside the image.
    valid_outer = [float(s) for s in centers[::-1] if edge_pair_inside(float(s), margin=1.0)]
    if not valid_outer:
        raise ValueError(f"{road_name}: no complete road-width cross-section remains inside the camera frame")
    s1 = max(valid_outer) + bin_px / 2
    s1 = min(s1, float(centers.max() + bin_px / 2))
    if s1 - s0 < 70:
        raise ValueError(f"{road_name}: visible road corridor is too short after frame clipping")

    t0_lo, t1_lo = m_lo * s0 + c_lo, m_lo * s1 + c_lo
    t0_hi, t1_hi = m_hi * s0 + c_hi, m_hi * s1 + c_hi
    quad = np.stack([
        to_image(s0, t0_lo),
        to_image(s1, t1_lo),
        to_image(s1, t1_hi),
        to_image(s0, t0_hi),
    ])
    # Numerical rounding at the image border is clipped only after the complete
    # cross-sections have been proven to be visible.
    quad[:, 0] = np.clip(quad[:, 0], 0, WIDTH - 1)
    quad[:, 1] = np.clip(quad[:, 1], 0, HEIGHT - 1)
    quad = np.round(quad).astype(np.int32)
    ok, reason = validate_quad(quad, road_name)
    if not ok:
        raise ValueError(reason)

    diagnostics = {
        "segmented_pixels": int(len(xs)),
        "valid_bins": int(len(centers)),
        "median_width_px": round(median_width, 2),
        "edge_fit_bins": [kept_lo, kept_hi],
        "lab_seed_median": [round(float(v), 2) for v in median],
        "lab_scales": [round(float(v), 2) for v in scales],
        "s_range_px": [round(s0, 1), round(s1, 1)],
    }
    return quad, component, diagnostics


def validate_config_geometry(corridors, sides, gap):
    for road in ROAD_NAMES:
        ok, reason = validate_quad(corridors[road], road)
        if not ok:
            raise ValueError(reason)
    lanes = derive_inbound_lane_polygons(corridors, sides, gap)
    return lanes


def archive_previous_roi_state(output_dir: Path):
    """Back up and remove ROI-dependent runtime files so main starts a fresh bake."""
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    backup_dir = output_dir / "auto_roi_previous_state" / timestamp
    moved = []
    bank_dir = output_dir / "road_references"
    if bank_dir.exists():
        for source in sorted(bank_dir.glob("approach_*.npz")):
            backup_dir.mkdir(parents=True, exist_ok=True)
            destination = backup_dir / "road_references" / source.name
            destination.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, destination)
            source.unlink()
            moved.append(str(destination))
    for filename in ("master_reference.npz", "camera_registration.npz"):
        source = output_dir / filename
        if source.exists():
            backup_dir.mkdir(parents=True, exist_ok=True)
            destination = backup_dir / filename
            shutil.copy2(source, destination)
            source.unlink()
            moved.append(str(destination))
    if moved:
        print(f"[SAVE] Archived {len(moved)} ROI-dependent runtime file(s) to {backup_dir.resolve()}")
    return backup_dir if moved else None


def save_fresh_config(output_dir: Path, corridors, sides, gap, center, seeds, diagnostics):
    output_dir.mkdir(parents=True, exist_ok=True)
    config_path = output_dir / "camera_config.json"
    timestamp = datetime.now().isoformat(timespec="seconds")
    payload = {
        "camera_id": "junction_camera_01",
        "frame_width": WIDTH,
        "frame_height": HEIGHT,
        "coordinate_system": "pixel_xy_origin_top_left",
        "updated_at": timestamp,
        "roi_generation": {
            "method": "guided_lab_seed_segmentation_robust_corridor_fit",
            "created_at": timestamp,
            "junction_center": [int(center[0]), int(center[1])],
            "road_seeds": {name: [int(seeds[name][0]), int(seeds[name][1])] for name in ROAD_NAMES},
            "diagnostics": diagnostics,
        },
        "roads": {name: np.asarray(corridors[name], np.int32).tolist() for name in ROAD_NAMES},
        "traffic_lane_roi": {
            "enabled": True,
            "divider_gap_fraction": float(gap),
            "inbound_side_by_road": {name: sides[name] for name in ROAD_NAMES},
            "side_reference": "left/right from the perspective of a driver travelling from the outer road end toward the central junction",
        },
    }

    if config_path.exists():
        backup = config_path.with_name(f"camera_config.json.backup_{datetime.now().strftime('%Y%m%d_%H%M%S')}")
        shutil.copy2(config_path, backup)
        print(f"[SAVE] Previous config backed up to {backup}")
    temp = config_path.with_suffix(".tmp.json")
    temp.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    temp.replace(config_path)
    print(f"[SAVE] Fresh config written: {config_path.resolve()}")
    # The new geometry is a new measurement coordinate system. Archive the old
    # banks and camera anchors so the main runtime is guaranteed to fresh-bake.
    archive_previous_roi_state(output_dir)
    return config_path


def draw_overlay(frame, center, seeds, selected, corridors, lane_polygons, message, placement_mode):
    display = frame.copy()
    overlay = display.copy()
    for road in ROAD_NAMES:
        if road in corridors:
            cv2.fillPoly(overlay, [np.asarray(corridors[road], np.int32)], ROAD_COLORS[road])
            cv2.polylines(display, [np.asarray(corridors[road], np.int32)], True, ROAD_COLORS[road], 2, cv2.LINE_AA)
    display = cv2.addWeighted(display, 0.85, overlay, 0.15, 0)

    for road, lane in lane_polygons.items():
        lane_overlay = display.copy()
        cv2.fillPoly(lane_overlay, [np.asarray(lane, np.int32)], LANE_COLOR)
        display = cv2.addWeighted(display, 0.72, lane_overlay, 0.28, 0)
        cv2.polylines(display, [np.asarray(lane, np.int32)], True, LANE_COLOR, 2, cv2.LINE_AA)

    if center is not None:
        p = tuple(map(int, center))
        cv2.drawMarker(display, p, (255, 255, 255), cv2.MARKER_CROSS, 18, 2)
        cv2.putText(display, "JUNCTION", (p[0] + 7, p[1] - 7), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (255, 255, 255), 1)
    for i, road in enumerate(ROAD_NAMES):
        if road in seeds:
            p = tuple(map(int, seeds[road]))
            cv2.circle(display, p, 6, ROAD_COLORS[road], -1, cv2.LINE_AA)
            cv2.putText(display, str(i + 1), (p[0] + 6, p[1] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, ROAD_COLORS[road], 2)

    lines = [
        f"Selected: {ROAD_NAMES[selected]} | mode={placement_mode} | corridors={len(corridors)}/4",
        "J then click junction | 1-4 then click ONE asphalt seed per road",
        "G generate all (7-frame median) | L/R inbound | [ ] divider | M show mask",
        "X clear generated | S save fresh camera_config.json | Q quit",
        message[:82],
    ]
    y = 17
    for line in lines:
        cv2.putText(display, line, (7, y), cv2.FONT_HERSHEY_SIMPLEX, 0.37, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(display, line, (7, y), cv2.FONT_HERSHEY_SIMPLEX, 0.37, (255, 255, 255), 1, cv2.LINE_AA)
        y += 18
    return display


def run_camera_wizard(output_dir: Path, options=None):
    try:
        from picamera2 import Picamera2
    except ImportError as exc:
        raise RuntimeError("Picamera2 is required on the Raspberry Pi. Install/run this tool on the Pi.") from exc

    camera = Picamera2()
    started = False
    center = None
    seeds = {}
    corridors = {}
    diagnostics = {}
    components = {}
    selected = 0
    sides = {name: "left" for name in ROAD_NAMES}
    gap = DIVIDER_GAP_DEFAULT
    placement_mode = "none"
    message = "Fresh setup: click J then click the junction centre; select 1-4 and click asphalt seeds."
    latest_frame = None
    lane_polygons = {}
    show_component_masks = False

    def mouse_callback(event, x, y, flags, userdata):
        nonlocal center, message, placement_mode
        if event != cv2.EVENT_LBUTTONDOWN:
            return
        if placement_mode == "junction":
            center = (int(x), int(y))
            placement_mode = "none"
            message = f"Junction centre set at ({x},{y}). Now click one asphalt seed for each approach."
        elif placement_mode == "seed":
            road = ROAD_NAMES[selected]
            seeds[road] = (int(x), int(y))
            corridors.pop(road, None)
            diagnostics.pop(road, None)
            components.pop(road, None)
            message = f"Seed set for {road} at ({x},{y}). Press G after all four seeds are placed."
            placement_mode = "none"

    try:
        config = camera.create_preview_configuration(main={"size": (WIDTH, HEIGHT), "format": CAMERA_FORMAT})
        camera.configure(config)
        camera.start()
        started = True
        time.sleep(1.0)
        cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_AUTOSIZE)
        cv2.setMouseCallback(WINDOW_NAME, mouse_callback)
        print("\n[FRESH-ROI] Guided automatic road geometry generator")
        print(f"[FRESH-ROI] Output directory: {output_dir.resolve()}")
        print("[FRESH-ROI] Existing camera_config.json is NOT read. A new config is generated on S.")
        print("[FRESH-ROI] Saving also archives old ROI banks/master/registration anchors so the main script fresh-bakes.")
        print("[FRESH-ROI] Five clicks only: one junction centre + one asphalt seed per road.")

        while True:
            latest_frame = camera_frame(camera)
            try:
                lane_polygons = derive_inbound_lane_polygons(corridors, sides, gap) if len(corridors) == 4 else {}
            except ValueError as exc:
                lane_polygons = {}
                message = f"Lane preview failed: {exc}"
            display = draw_overlay(latest_frame, center, seeds, selected, corridors, lane_polygons, message, placement_mode)
            if show_component_masks and ROAD_NAMES[selected] in components:
                component = components[ROAD_NAMES[selected]]
                active = component > 0
                tint = display.copy()
                tint[active] = (40, 40, 255)
                display = cv2.addWeighted(display, 0.72, tint, 0.28, 0)
            cv2.imshow(WINDOW_NAME, display)
            key = cv2.waitKey(1) & 0xFF

            if key in (ord("q"), 27):
                print("[FRESH-ROI] Exiting without saving.")
                break
            elif key == ord("j"):
                placement_mode = "junction"
                message = "Click once near the visual centre of the four-road junction."
            elif key in (ord("1"), ord("2"), ord("3"), ord("4")):
                selected = int(chr(key)) - 1
                placement_mode = "seed"
                message = f"Click once on clear asphalt of {ROAD_NAMES[selected]} (avoid white markings, wires and shadows)."
            elif key in (ord("l"), ord("L")):
                sides[ROAD_NAMES[selected]] = "left"
                message = f"{ROAD_NAMES[selected]} inbound half = DRIVER LEFT"
            elif key in (ord("r"), ord("R")):
                sides[ROAD_NAMES[selected]] = "right"
                message = f"{ROAD_NAMES[selected]} inbound half = DRIVER RIGHT"
            elif key in (ord("["), ord("]")):
                gap = float(np.clip(gap + (-0.005 if key == ord("[") else 0.005), 0.0, 0.20))
                message = f"Divider safety gap = {gap:.3f}"
            elif key in (ord("x"), ord("X")):
                corridors.clear(); diagnostics.clear(); components.clear()
                message = "Generated corridors cleared. Seeds retained; press G to regenerate."
            elif key in (ord("m"), ord("M")):
                show_component_masks = not show_component_masks
                message = f"Selected-road segmentation mask display {'ON' if show_component_masks else 'OFF'}."
            elif key in (ord("g"), ord("G")):
                if center is None or len(seeds) != 4:
                    message = f"Need junction centre and four road seeds ({len(seeds)}/4 seeds currently set)."
                    continue
                # Use a short temporal median so transient vehicles and frame noise
                # are less likely to contaminate the road-surface segmentation.
                message = "Capturing 7 frames for stable segmentation... keep the junction clear."
                cv2.waitKey(1)
                sample_frames = [latest_frame.copy()]
                for _ in range(6):
                    time.sleep(0.08)
                    sample_frames.append(camera_frame(camera))
                segmentation_frame = np.median(np.stack(sample_frames, axis=0), axis=0).astype(np.uint8)
                corridors.clear(); diagnostics.clear(); components.clear()
                errors = []
                for road in ROAD_NAMES:
                    try:
                        quad, component, diag = generate_corridor(segmentation_frame, center, seeds[road], road, options)
                        corridors[road] = quad
                        components[road] = component
                        diagnostics[road] = diag
                        print(f"[FRESH-ROI] {road}: generated corridor | {diag}")
                    except Exception as exc:
                        errors.append(f"{road}: {exc}")
                if errors:
                    corridors.clear(); diagnostics.clear(); components.clear()
                    message = "Generation failed: " + " | ".join(errors)[:150]
                else:
                    try:
                        lane_polygons = derive_inbound_lane_polygons(corridors, sides, gap)
                        message = "All four corridors generated. Inspect outlines/cyan lanes; adjust L/R then press S."
                    except Exception as exc:
                        corridors.clear(); diagnostics.clear(); components.clear()
                        message = f"Inbound lane validation failed: {exc}"
            elif key in (ord("s"), ord("S")):
                if len(corridors) != 4 or center is None or len(seeds) != 4:
                    message = "Cannot save: generate all four corridors first."
                    continue
                try:
                    derive_inbound_lane_polygons(corridors, sides, gap)
                    path = save_fresh_config(output_dir, corridors, sides, gap, center, seeds, diagnostics)
                    message = f"Saved fresh geometry: {path.name}. Start main script for automatic reference baking."
                    print("[FRESH-ROI] Geometry saved and old ROI-dependent banks/anchors archived.")
                    print("[FRESH-ROI] Run the main traffic script; its initial-bootstrap path will fresh-bake all four inbound ROIs.")
                except Exception as exc:
                    message = f"Save failed: {exc}"

            if key in (ord("1"), ord("2"), ord("3"), ord("4")):
                # Selection key also arms a single seed click; after clicking it
                # returns to neutral placement mode.
                pass
    finally:
        if started:
            camera.stop()
            camera.close()
        cv2.destroyAllWindows()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=Path(__file__).resolve().parent / "output_difference",
                        help="Directory in which a NEW camera_config.json will be written")
    parser.add_argument("--lab-distance", type=float, default=LAB_DISTANCE_LIMIT,
                        help="Seed Lab distance threshold (default: %(default)s)")
    parser.add_argument("--wedge-angle", type=float, default=WEDGE_HALF_ANGLE_DEG,
                        help="Half-angle of each road search wedge in degrees")
    parser.add_argument("--divider-gap", type=float, default=DIVIDER_GAP_DEFAULT,
                        help="Inbound/outbound separation safety gap, 0..0.20")
    args = parser.parse_args()
    if not 0.5 <= args.lab_distance <= 8.0:
        parser.error("--lab-distance must be between 0.5 and 8")
    if not 8 <= args.wedge_angle <= 45:
        parser.error("--wedge-angle must be between 8 and 45 degrees")
    options = {"lab_distance_limit": args.lab_distance, "wedge_half_angle_deg": args.wedge_angle}
    run_camera_wizard(args.output_dir.expanduser().resolve(), options)


if __name__ == "__main__":
    main()


def estimate_junction_center_from_corridors(corridors: Dict[str, np.ndarray]) -> np.ndarray:
    """Estimate the common inner endpoint from four candidate corridor quads."""
    import itertools
    end_midpoints = {}
    for name in ROAD_NAMES:
        quad = np.asarray(corridors[name], np.float32).reshape(4, 2)
        lengths = np.linalg.norm(np.roll(quad, -1, axis=0) - quad, axis=1)
        short_edge = 0 if (lengths[0] + lengths[2]) <= (lengths[1] + lengths[3]) else 1
        opposite = (short_edge + 2) % 4
        end_midpoints[name] = (
            (quad[short_edge] + quad[(short_edge + 1) % 4]) / 2.0,
            (quad[opposite] + quad[(opposite + 1) % 4]) / 2.0,
        )
    best, best_cost = None, float("inf")
    for choices in itertools.product((0, 1), repeat=4):
        points = np.stack([end_midpoints[name][choices[i]] for i, name in enumerate(ROAD_NAMES)])
        mean = points.mean(axis=0)
        cost = float(np.mean(np.sum((points - mean) ** 2, axis=1)))
        if cost < best_cost:
            best, best_cost = points, cost
    return np.mean(best, axis=0).astype(np.float32)


def polygon_iou(poly_a, poly_b):
    mask_a = np.zeros((HEIGHT, WIDTH), np.uint8)
    mask_b = np.zeros((HEIGHT, WIDTH), np.uint8)
    cv2.fillPoly(mask_a, [np.asarray(poly_a, np.int32)], 255)
    cv2.fillPoly(mask_b, [np.asarray(poly_b, np.int32)], 255)
    intersection = cv2.countNonZero(cv2.bitwise_and(mask_a, mask_b))
    union = cv2.countNonZero(cv2.bitwise_or(mask_a, mask_b))
    return float(intersection / union) if union else 0.0


def automatic_refit_corridors(frame_bgr, transformed_corridors, options=None):
    """Re-fit all four corridors from the current image after camera movement.

    The homography-transformed quadrilaterals are used only to estimate the
    junction centre and seed locations. The returned geometry is re-derived from
    current road pixels via the same Lab-segmentation/robust-edge-fit method as
    the fresh setup wizard. If any arm cannot be re-fitted confidently, this
    raises rather than installing a partly incorrect set of ROIs.
    """
    if set(transformed_corridors) != set(ROAD_NAMES):
        raise ValueError("Automatic ROI refit requires all four transformed road corridors")
    center = estimate_junction_center_from_corridors(transformed_corridors)
    if not (0 <= center[0] < WIDTH and 0 <= center[1] < HEIGHT):
        raise ValueError(f"Estimated junction centre is outside frame: {center.tolist()}")

    cfg = options or {}
    regenerated = {}
    diagnostics = {
        "junction_center": [round(float(v), 2) for v in center],
        "roads": {},
        "guide_mode": "clipped_homography" if cfg.get("allow_clipped_guides") else "normal_homography",
    }
    minimum_iou = float(cfg.get("minimum_guide_iou", 0.18))
    minimum_area_ratio = float(cfg.get("minimum_guide_area_ratio", 0.35))
    maximum_area_ratio = float(cfg.get("maximum_guide_area_ratio", 2.4))
    seed_fractions = tuple(cfg.get("seed_fractions", (0.82, 1.00, 1.18)))
    for road in ROAD_NAMES:
        prior = np.asarray(transformed_corridors[road], np.float32).reshape(4, 2)
        centroid = prior.mean(axis=0)
        best = None
        failures = []
        # Try a few points along the transformed road centreline. This avoids
        # depending on one seed landing on a lane marking or a small obstruction.
        for fraction in seed_fractions:
            seed = center + (centroid - center) * fraction
            if not (8 <= seed[0] < WIDTH - 8 and 8 <= seed[1] < HEIGHT - 8):
                failures.append(f"seed fraction {fraction:.2f} is outside frame")
                continue
            try:
                candidate, component, detail = generate_corridor(
                    frame_bgr, center, seed, road, options
                )
                iou = polygon_iou(candidate, prior)
                prior_area = abs(float(cv2.contourArea(prior)))
                candidate_area = abs(float(cv2.contourArea(candidate.astype(np.float32))))
                area_ratio = candidate_area / max(prior_area, 1.0)
                if not minimum_iou <= iou <= 1.0:
                    failures.append(f"seed {fraction:.2f}: overlap={iou:.2f} below {minimum_iou:.2f}")
                    continue
                if not minimum_area_ratio <= area_ratio <= maximum_area_ratio:
                    failures.append(
                        f"seed {fraction:.2f}: area ratio={area_ratio:.2f} outside "
                        f"[{minimum_area_ratio:.2f},{maximum_area_ratio:.2f}]"
                    )
                    continue
                score = iou - 0.08 * abs(math.log(max(area_ratio, 1e-6)))
                if best is None or score > best[0]:
                    best = (score, candidate, detail, iou, area_ratio, seed)
            except Exception as exc:
                failures.append(f"seed {fraction:.2f}: {exc}")

        if best is None:
            raise ValueError(
                f"{road}: automatic road-edge re-fit failed. "
                + " | ".join(failures[:3])
            )
        _, candidate, detail, iou, area_ratio, seed = best
        regenerated[road] = candidate
        diagnostics["roads"][road] = {
            **detail,
            "seed": [round(float(seed[0]), 1), round(float(seed[1]), 1)],
            "overlap_with_homography_corridor": round(float(iou), 3),
            "area_ratio_vs_homography_corridor": round(float(area_ratio), 3),
        }

    # Confirm the generated full corridors form one consistent four-arm junction
    # and that every inbound half-lane can be derived before the caller commits.
    derive_inbound_lane_polygons(regenerated, {name: "left" for name in ROAD_NAMES}, 0.03)
    return regenerated, diagnostics
