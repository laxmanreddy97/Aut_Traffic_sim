#!/usr/bin/env python3
"""Automatic four-approach road calibration (v2).

Strategy:
  1. Capture a median image of the empty, fixed-camera junction.
  2. Estimate asphalt colour from a small patch around the junction centre.
  3. Segment pixels with a similar CIELAB chroma/lightness and low HSV saturation.
  4. Morphologically close the mask, fill enclosed lane-marking holes, and keep
     the connected component associated with the junction.
  5. Estimate four dominant radial directions and partition the road surface
     into four approach masks.
  6. Save four polygons in the same {"roads": {...}} format consumed by the
     existing camera_difference_quadrants_adaptive.py.

This is a classical, seed-colour segmentation method, not semantic road
recognition. Calibrate with the junction empty and inspect the masks carefully.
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
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

try:
    from picamera2 import Picamera2
except ImportError:  # Allows --image testing on a laptop without Picamera2.
    Picamera2 = None


# ---------------------------------------------------------------------------
# Configuration (matches the current traffic-monitoring script)
# ---------------------------------------------------------------------------
WIDTH = 640
HEIGHT = 480
ROAD_NAMES = ("approach_1", "approach_2", "approach_3", "approach_4")
OUTPUT_DIR = Path("output_difference")
CONFIG_PATH = OUTPUT_DIR / "camera_config.json"
WINDOW_NAME = "Automatic Four-Road Calibration v2"

DEFAULT_CAPTURE_FRAMES = 20
DEFAULT_CENTER = (335, 235)
PANEL_HEIGHT = 67
DEFAULT_AB_TOLERANCE = 18.0
DEFAULT_LIGHTNESS_MARGIN = 110.0
DEFAULT_MAX_SATURATION = 70
DEFAULT_CLOSE_SIZE = 11
DEFAULT_INNER_RADIUS = 45
MIN_APPROACH_AREA = 250
MIN_PEAK_SEPARATION_DEG = 58

# Overlay colours are BGR.
APPROACH_COLOURS = {
    "approach_1": (255, 80, 30),
    "approach_2": (0, 220, 255),
    "approach_3": (60, 220, 0),
    "approach_4": (220, 0, 220),
}


class CalibrationState:
    def __init__(self, frame: np.ndarray, center: Tuple[int, int]):
        self.frame = frame
        self.center = center
        self.ab_tolerance = DEFAULT_AB_TOLERANCE
        self.lightness_margin = DEFAULT_LIGHTNESS_MARGIN
        self.max_saturation = DEFAULT_MAX_SATURATION
        self.close_size = DEFAULT_CLOSE_SIZE
        self.inner_radius = DEFAULT_INNER_RADIUS
        self.show_direction_lines = True
        self.view_mode = 0  # 0 overlay, 1 road mask, 2 labelled masks, 3 candidate mask
        self.result = None
        self.message = "Press R to run segmentation; click to move junction centre"


# ---------------------------------------------------------------------------
# Image acquisition
# ---------------------------------------------------------------------------
def normalize_frame(frame: np.ndarray) -> np.ndarray:
    if frame is None:
        raise RuntimeError("Camera returned an empty frame")
    if frame.ndim == 2:
        frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
    elif frame.ndim == 3 and frame.shape[2] == 4:
        frame = frame[:, :, :3]
    elif frame.ndim != 3 or frame.shape[2] != 3:
        raise RuntimeError(f"Unexpected image shape: {frame.shape}")
    if frame.shape[:2] != (HEIGHT, WIDTH):
        frame = cv2.resize(frame, (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA)
    return np.ascontiguousarray(frame)


def capture_median_frame(num_frames: int) -> np.ndarray:
    if Picamera2 is None:
        raise RuntimeError(
            "Picamera2 is unavailable. Run this script on the Raspberry Pi, "
            "or use --image PATH to test with a saved image."
        )

    camera = Picamera2()
    started = False
    frames = []
    try:
        config = camera.create_preview_configuration(
            main={"size": (WIDTH, HEIGHT), "format": "RGB888"}
        )
        camera.configure(config)
        camera.start()
        started = True
        time.sleep(1.0)
        print(f"Capturing {num_frames} frames. Keep the junction EMPTY and camera STILL.")
        for index in range(num_frames):
            frames.append(normalize_frame(camera.capture_array()))
            print(f"\rCaptured {index + 1}/{num_frames}", end="", flush=True)
            time.sleep(0.04)
        print()
    finally:
        if started:
            camera.stop()
        camera.close()

    # Pixel-wise median suppresses transient noise and small moving objects.
    stack = np.stack(frames, axis=0)
    return np.median(stack, axis=0).astype(np.uint8)


def load_test_image(path: Path) -> np.ndarray:
    image = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if image is None:
        raise FileNotFoundError(f"Could not read image: {path}")
    return normalize_frame(image)


# ---------------------------------------------------------------------------
# Segmentation and connected road-surface extraction
# ---------------------------------------------------------------------------
def estimate_seed_colour(lab: np.ndarray, hsv: np.ndarray,
                         center: Tuple[int, int]) -> np.ndarray:
    cx, cy = center
    radius = 14
    y0, y1 = max(0, cy - radius), min(HEIGHT, cy + radius + 1)
    x0, x1 = max(0, cx - radius), min(WIDTH, cx + radius + 1)
    patch_lab = lab[y0:y1, x0:x1]
    patch_hsv = hsv[y0:y1, x0:x1]

    yy, xx = np.ogrid[y0:y1, x0:x1]
    disk = (xx - cx) ** 2 + (yy - cy) ** 2 <= radius ** 2
    # Prefer neutral/dark pixels in the seed patch; road asphalt is usually
    # low-chroma. Fall back to the full disk if the patch is obstructed.
    saturation = patch_hsv[:, :, 1]
    lightness = patch_lab[:, :, 0]
    preferred = disk & (saturation < 115) & (lightness < 175)
    samples = patch_lab[preferred]
    if samples.shape[0] < 20:
        samples = patch_lab[disk]
    if samples.size == 0:
        raise ValueError("Junction centre is outside the image; click inside the frame.")
    return np.median(samples.astype(np.float32), axis=0)


def fill_small_holes(mask: np.ndarray, max_hole_area: int = 1800) -> np.ndarray:
    """Fill small enclosed gaps (e.g. lane paint), not large enclosed objects.

    A full hole-fill can incorrectly paint an entire tabletop/prop as road if
    fences or road edges form a closed contour around it. Limit filling to
    small enclosed components only.
    """
    inverse = cv2.bitwise_not(mask)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(inverse, connectivity=8)
    if count <= 1:
        return mask

    touches_border = set(np.unique(np.concatenate([
        labels[0, :], labels[-1, :], labels[:, 0], labels[:, -1]
    ])).tolist())
    result = mask.copy()
    for label in range(1, count):
        if label in touches_border:
            continue
        area = int(stats[label, cv2.CC_STAT_AREA])
        if area <= max_hole_area:
            result[labels == label] = 255
    return result


def choose_junction_component(mask: np.ndarray,
                              center: Tuple[int, int]) -> np.ndarray:
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    if count <= 1:
        raise RuntimeError("No connected road region found. Adjust the centre or segmentation tolerance.")

    cx, cy = center
    yy, xx = np.ogrid[:HEIGHT, :WIDTH]
    disk = (xx - cx) ** 2 + (yy - cy) ** 2 <= 42 ** 2
    local_labels = labels[disk]
    local_labels = local_labels[local_labels > 0]

    if local_labels.size:
        counts = np.bincount(local_labels, minlength=count)
        counts[0] = 0
        chosen = int(np.argmax(counts))
    else:
        # If the exact centre is on a marking/object, choose the nearest
        # component within a wider neighbourhood.
        ys, xs = np.where(labels > 0)
        if len(xs) == 0:
            raise RuntimeError("No candidate road pixels remain after segmentation.")
        nearest = int(np.argmin((xs - cx) ** 2 + (ys - cy) ** 2))
        chosen = int(labels[ys[nearest], xs[nearest]])
        if (xs[nearest] - cx) ** 2 + (ys[nearest] - cy) ** 2 > 90 ** 2:
            raise RuntimeError(
                "No road-like component near the selected centre. Move the centre onto the asphalt."
            )

    component = np.zeros_like(mask)
    component[labels == chosen] = 255
    area = int(stats[chosen, cv2.CC_STAT_AREA])
    if area < 1500:
        raise RuntimeError(
            f"The central road component is too small ({area} px). "
            "Increase colour tolerance or check the centre point."
        )
    return component


def segment_road_surface(frame: np.ndarray, center: Tuple[int, int],
                         ab_tolerance: float, lightness_margin: float,
                         max_saturation: int, close_size: int) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    blurred = cv2.GaussianBlur(frame, (5, 5), 0)
    lab = cv2.cvtColor(blurred, cv2.COLOR_BGR2LAB)
    hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
    seed = estimate_seed_colour(lab, hsv, center)

    lab_f = lab.astype(np.float32)
    # Asphalt can have light/shadow variation, so weight chroma more strongly
    # than absolute lightness. Saturation rejects the green tabletop/soil.
    ab_distance = np.sqrt(
        (lab_f[:, :, 1] - seed[1]) ** 2 +
        (lab_f[:, :, 2] - seed[2]) ** 2
    )
    lightness_ok = (
        (lab_f[:, :, 0] >= max(0.0, seed[0] - 65.0)) &
        (lab_f[:, :, 0] <= min(255.0, seed[0] + lightness_margin))
    )
    low_saturation = hsv[:, :, 1] <= max_saturation
    candidate = ((ab_distance <= ab_tolerance) & lightness_ok & low_saturation).astype(np.uint8) * 255

    # Morphological closing reconnects cracks and narrow gaps; opening removes
    # isolated speckles. Hole filling restores white dashed road markings.
    kernel_size = max(3, int(close_size) | 1)
    close_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kernel_size, kernel_size))
    open_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    cleaned = cv2.morphologyEx(candidate, cv2.MORPH_CLOSE, close_kernel, iterations=2)
    cleaned = cv2.morphologyEx(cleaned, cv2.MORPH_OPEN, open_kernel, iterations=1)
    cleaned = fill_small_holes(cleaned)
    road_component = choose_junction_component(cleaned, center)
    return candidate, cleaned, road_component


# ---------------------------------------------------------------------------
# Four-branch direction estimation and approach partitioning
# ---------------------------------------------------------------------------
def circular_distance_deg(a: float, b: float) -> float:
    return abs((a - b + 180.0) % 360.0 - 180.0)


def estimate_four_directions(road_mask: np.ndarray,
                              center: Tuple[int, int]) -> List[float]:
    ys, xs = np.where(road_mask > 0)
    cx, cy = center
    dx = xs.astype(np.float32) - cx
    dy = ys.astype(np.float32) - cy
    radii = np.sqrt(dx * dx + dy * dy)
    # Ignore the immediate central intersection when estimating arm directions.
    keep = radii >= 38.0
    if int(np.count_nonzero(keep)) < 500:
        raise RuntimeError("Not enough segmented road pixels outside the junction centre.")
    angles = (np.degrees(np.arctan2(dy[keep], dx[keep])) + 360.0) % 360.0
    radial_weights = np.sqrt(np.maximum(radii[keep], 1.0))

    hist = np.zeros(360, dtype=np.float32)
    bins = np.floor(angles).astype(np.int32) % 360
    np.add.at(hist, bins, radial_weights)
    # Smooth circularly to reduce sensitivity to individual pixels.
    padded = np.concatenate([hist[-20:], hist, hist[:20]])
    smooth = cv2.GaussianBlur(padded.reshape(1, -1), (0, 0), sigmaX=5.0).ravel()[20:-20]

    candidates = np.argsort(smooth)[::-1]
    peaks: List[int] = []
    for candidate in candidates:
        angle = float(candidate)
        if all(circular_distance_deg(angle, existing) >= MIN_PEAK_SEPARATION_DEG for existing in peaks):
            peaks.append(int(candidate))
        if len(peaks) == 4:
            break
    if len(peaks) != 4:
        raise RuntimeError("Could not identify four distinct road directions.")

    # Require each selected direction to have a meaningful amount of support.
    sorted_strength = sorted((float(smooth[p]) for p in peaks), reverse=True)
    if sorted_strength[-1] < max(1.0, sorted_strength[0] * 0.12):
        raise RuntimeError(
            "One or more road branches are weakly segmented. Adjust the colour tolerance or centre."
        )
    return sorted(float(p) for p in peaks)


def order_directions_for_existing_labels(directions: List[float]) -> List[float]:
    """Keep the project's previous label convention for this fixed camera.

    The earlier camera calibration labelled the upper-left arm as approach_1,
    then proceeded clockwise: upper-right, lower-right, lower-left. In image
    coordinates (y grows downward), angles increase clockwise.
    """
    if len(directions) != 4:
        raise ValueError("Exactly four approach directions are required.")
    sorted_angles = sorted(float(value) for value in directions)
    start_angle = min(sorted_angles, key=lambda value: circular_distance_deg(value, 225.0))
    ordered = [value for value in sorted_angles if value >= start_angle]
    ordered.extend(value for value in sorted_angles if value < start_angle)
    return ordered


def _median_smooth(values: List[float], window: int = 5) -> np.ndarray:
    arr = np.asarray(values, dtype=np.float32)
    if len(arr) < 3:
        return arr
    radius = window // 2
    padded = np.pad(arr, (radius, radius), mode="edge")
    return np.asarray([
        np.median(padded[i:i + window])
        for i in range(len(arr))
    ], dtype=np.float32)


def _find_road_cross_section(mask: np.ndarray, base_x: float, base_y: float,
                             perp_x: float, perp_y: float,
                             half_span: int = 110,
                             max_center_offset: int = 24) -> Optional[Tuple[float, float]]:
    """Return left/right offsets of the road run nearest the radial centreline."""
    offsets = np.arange(-half_span, half_span + 1, dtype=np.float32)
    xs = np.rint(base_x + offsets * perp_x).astype(np.int32)
    ys = np.rint(base_y + offsets * perp_y).astype(np.int32)
    valid = (xs >= 0) & (xs < WIDTH) & (ys >= 0) & (ys < HEIGHT)
    samples = np.zeros(offsets.shape, dtype=np.uint8)
    samples[valid] = (mask[ys[valid], xs[valid]] > 0).astype(np.uint8)

    # Close short gaps caused by dashed paint or small segmentation holes.
    line = (samples * 255).reshape(1, -1)
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (1, 15))
    line = cv2.morphologyEx(line, cv2.MORPH_CLOSE, kernel).ravel() > 0
    padded = np.concatenate(([False], line, [False]))
    changes = np.diff(padded.astype(np.int8))
    starts = np.where(changes == 1)[0]
    ends = np.where(changes == -1)[0] - 1

    best = None
    best_score = -1e9
    for first, last in zip(starts, ends):
        left = float(offsets[first])
        right = float(offsets[last])
        width = right - left + 1.0
        midpoint = (left + right) / 2.0
        if width < 18 or width > 145:
            continue
        if abs(midpoint) > max_center_offset:
            continue
        score = width - 0.75 * abs(midpoint)
        if score > best_score:
            best_score = score
            best = (left, right)
    return best


def build_radial_approach_masks(road_mask: np.ndarray,
                                center: Tuple[int, int],
                                directions: List[float],
                                inner_radius: int) -> Dict[str, np.ndarray]:
    """Build each road polygon from repeated perpendicular road-width samples.

    This avoids broad 90-degree wedges. Each arm follows the observed asphalt
    width along its own radial direction, so nearby furniture/tabletop pixels
    are less likely to enter the approach polygon.
    """
    cx, cy = center
    masks: Dict[str, np.ndarray] = {}
    for name, angle in zip(ROAD_NAMES, directions):
        theta = math.radians(angle)
        dir_x, dir_y = math.cos(theta), math.sin(theta)
        perp_x, perp_y = -dir_y, dir_x

        max_radius = int(math.hypot(WIDTH, HEIGHT))
        radii: List[float] = []
        left_offsets: List[float] = []
        right_offsets: List[float] = []

        for radius in range(max(24, inner_radius + 12), max_radius, 5):
            base_x = cx + radius * dir_x
            base_y = cy + radius * dir_y
            # Stop shortly after the ray leaves the image.
            if base_x < -8 or base_x >= WIDTH + 8 or base_y < -8 or base_y >= HEIGHT + 8:
                break
            section = _find_road_cross_section(
                road_mask, base_x, base_y, perp_x, perp_y
            )
            if section is None:
                continue
            left, right = section
            radii.append(float(radius))
            left_offsets.append(left)
            right_offsets.append(right)

        if len(radii) < 7:
            raise RuntimeError(
                f"Could not trace {name}: only {len(radii)} valid road-width samples. "
                "Check the centre, road visibility, and colour tolerance."
            )

        # Median smoothing suppresses single-slice jumps from markings/props.
        left_smooth = _median_smooth(left_offsets, 5)
        right_smooth = _median_smooth(right_offsets, 5)
        left_points = []
        right_points = []
        for radius, left, right in zip(radii, left_smooth, right_smooth):
            bx = cx + radius * dir_x
            by = cy + radius * dir_y
            lp = (int(round(bx + left * perp_x)), int(round(by + left * perp_y)))
            rp = (int(round(bx + right * perp_x)), int(round(by + right * perp_y)))
            left_points.append((int(np.clip(lp[0], 0, WIDTH - 1)), int(np.clip(lp[1], 0, HEIGHT - 1))))
            right_points.append((int(np.clip(rp[0], 0, WIDTH - 1)), int(np.clip(rp[1], 0, HEIGHT - 1))))

        polygon = np.asarray(left_points + right_points[::-1], dtype=np.int32)
        if len(polygon) < 6:
            raise RuntimeError(f"Could not construct a stable polygon for {name}.")
        mask = np.zeros((HEIGHT, WIDTH), dtype=np.uint8)
        cv2.fillPoly(mask, [polygon], 255)
        # Keep a small continuous shape and remove isolated speckles.
        mask = cv2.morphologyEx(
            mask, cv2.MORPH_CLOSE,
            cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)),
            iterations=1,
        )
        area = cv2.countNonZero(mask)
        if area < MIN_APPROACH_AREA:
            raise RuntimeError(f"Generated {name} mask is too small ({area} px).")
        masks[name] = mask
    return masks

def mask_to_polygon(mask: np.ndarray) -> List[List[int]]:
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        raise RuntimeError("An approach mask has no contour.")
    contour = max(contours, key=cv2.contourArea)
    perimeter = cv2.arcLength(contour, True)
    epsilon = max(1.5, 0.004 * perimeter)
    polygon = cv2.approxPolyDP(contour, epsilon, True)
    while len(polygon) > 32:
        epsilon *= 1.35
        polygon = cv2.approxPolyDP(contour, epsilon, True)
    points = polygon.reshape(-1, 2)
    if len(points) < 3:
        raise RuntimeError("Could not construct a valid polygon for an approach.")
    return [[int(x), int(y)] for x, y in points]


def run_calibration(state: CalibrationState) -> None:
    candidate, cleaned, road = segment_road_surface(
        state.frame,
        state.center,
        state.ab_tolerance,
        state.lightness_margin,
        state.max_saturation,
        state.close_size,
    )
    directions = order_directions_for_existing_labels(estimate_four_directions(road, state.center))
    masks = build_radial_approach_masks(road, state.center, directions, state.inner_radius)
    polygons = {name: mask_to_polygon(masks[name]) for name in ROAD_NAMES}

    state.result = {
        "candidate": candidate,
        "cleaned": cleaned,
        "road": road,
        "directions": directions,
        "masks": masks,
        "polygons": polygons,
    }
    state.message = "Segmentation ready. Inspect all four masks; press S only if they are correct."
    print("Detected approach directions (clockwise image coordinates):")
    for name, angle in zip(ROAD_NAMES, directions):
        print(f"  {name}: {angle:.1f} degrees")


# ---------------------------------------------------------------------------
# Preview and interaction
# ---------------------------------------------------------------------------
def draw_preview(state: CalibrationState) -> np.ndarray:
    frame = state.frame.copy()
    cx, cy = state.center

    if state.result is not None:
        result = state.result
        if state.view_mode == 1:
            frame = cv2.cvtColor(result["road"], cv2.COLOR_GRAY2BGR)
        elif state.view_mode == 2:
            frame = np.zeros_like(frame)
            for name in ROAD_NAMES:
                frame[result["masks"][name] > 0] = APPROACH_COLOURS[name]
        elif state.view_mode == 3:
            frame = cv2.cvtColor(result["candidate"], cv2.COLOR_GRAY2BGR)
        else:
            overlay = frame.copy()
            for name in ROAD_NAMES:
                overlay[result["masks"][name] > 0] = APPROACH_COLOURS[name]
            frame = cv2.addWeighted(frame, 0.58, overlay, 0.42, 0)
            for name in ROAD_NAMES:
                cv2.polylines(frame, [np.asarray(result["polygons"][name], np.int32)], True,
                              APPROACH_COLOURS[name], 2)
                ys, xs = np.where(result["masks"][name] > 0)
                if len(xs):
                    lx, ly = int(np.mean(xs)), int(np.mean(ys))
                    cv2.putText(frame, name, (max(4, min(WIDTH - 125, lx - 35)),
                                              max(18, min(HEIGHT - 8, ly))),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.43,
                                APPROACH_COLOURS[name], 2, cv2.LINE_AA)

            if state.show_direction_lines:
                for name, angle in zip(ROAD_NAMES, result["directions"]):
                    rad = math.radians(angle)
                    end = (int(cx + 500 * math.cos(rad)), int(cy + 500 * math.sin(rad)))
                    cv2.line(frame, (cx, cy), end, APPROACH_COLOURS[name], 1, cv2.LINE_AA)

    # Centre marker and status panel.
    cv2.circle(frame, (cx, cy), 6, (255, 255, 255), -1)
    cv2.circle(frame, (cx, cy), 13, (0, 0, 0), 2)
    panel = np.zeros((67, WIDTH, 3), dtype=np.uint8)
    cv2.putText(panel, f"Center: ({cx}, {cy}) | LAB a/b: {state.ab_tolerance:.0f} | L margin: {state.lightness_margin:.0f} | inner radius: {state.inner_radius}px",
                (8, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (245, 245, 245), 1, cv2.LINE_AA)
    cv2.putText(panel, "R: segment  S: save  V: view  click: centre  [ ]: colour  -/+: L  ,/.: inner radius  Q/ESC: quit",
                (8, 49), cv2.FONT_HERSHEY_SIMPLEX, 0.39, (220, 220, 220), 1, cv2.LINE_AA)
    if state.result is None:
        cv2.putText(frame, "NO RESULT - press R to run segmentation", (10, HEIGHT - 15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2, cv2.LINE_AA)
    display = np.vstack([panel, frame])
    cv2.putText(display, state.message[:105], (8, HEIGHT + 62),
                cv2.FONT_HERSHEY_SIMPLEX, 0.38, (0, 255, 255), 1, cv2.LINE_AA)
    return display


def save_config(state: CalibrationState) -> None:
    if state.result is None:
        raise RuntimeError("Run segmentation first (press R) before saving.")
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    if CONFIG_PATH.exists():
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        backup = CONFIG_PATH.with_name(f"camera_config.backup_{timestamp}.json")
        shutil.copy2(CONFIG_PATH, backup)
        print(f"Previous calibration backed up to: {backup}")

    data = {
        "auto_calibrated": True,
        "calibration_method": "LAB_seeded_connected_road_surface_v2",
        "image_size": [WIDTH, HEIGHT],
        "junction_center": [int(state.center[0]), int(state.center[1])],
        "segmentation": {
            "lab_ab_tolerance": float(state.ab_tolerance),
            "lightness_margin": float(state.lightness_margin),
            "max_hsv_saturation": int(state.max_saturation),
            "morphology_close_size": int(state.close_size),
            "inner_radius_px": int(state.inner_radius),
        },
        "approach_directions_degrees": {
            name: float(angle)
            for name, angle in zip(ROAD_NAMES, state.result["directions"])
        },
        "roads": state.result["polygons"],
    }

    temp_path = CONFIG_PATH.with_suffix(".json.tmp")
    with temp_path.open("w", encoding="utf-8") as file:
        json.dump(data, file, indent=2)
    temp_path.replace(CONFIG_PATH)
    print(f"\nCalibration saved: {CONFIG_PATH.resolve()}")
    for name, polygon in state.result["polygons"].items():
        print(f"  {name}: {len(polygon)} polygon vertices")


def on_mouse(event, x, y, flags, state: CalibrationState):
    image_y = y - PANEL_HEIGHT
    if event == cv2.EVENT_LBUTTONDOWN and PANEL_HEIGHT <= y < PANEL_HEIGHT + HEIGHT:
        state.center = (int(np.clip(x, 0, WIDTH - 1)),
                        int(np.clip(image_y, 0, HEIGHT - 1)))
        state.result = None
        state.message = "Centre moved. Press R to rerun segmentation."


def parse_args():
    parser = argparse.ArgumentParser(description="Automatic four-road calibration v2")
    parser.add_argument("--image", type=Path, help="Use a saved image instead of Picamera2")
    parser.add_argument("--frames", type=int, default=DEFAULT_CAPTURE_FRAMES,
                        help="Number of frames used for median capture (default: 20)")
    parser.add_argument("--center", nargs=2, type=int, metavar=("X", "Y"),
                        default=DEFAULT_CENTER,
                        help="Initial junction centre in 640x480 coordinates")
    return parser.parse_args()


def main():
    args = parse_args()
    if args.image:
        frame = load_test_image(args.image)
    else:
        frame = capture_median_frame(max(1, args.frames))

    center = (int(np.clip(args.center[0], 0, WIDTH - 1)),
              int(np.clip(args.center[1], 0, HEIGHT - 1)))
    state = CalibrationState(frame, center)

    cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(WINDOW_NAME, on_mouse, state)
    print("\nAutomatic road calibration v2")
    print("1. Ensure the junction is empty.")
    print("2. Click the centre of the intersection (on asphalt, if possible).")
    print("3. Press R; inspect V views 0-3.")
    print("4. Adjust [ ] colour tolerance, -/+ lightness, ,/. inner radius; press R again.")
    print("5. Press S only when all four masks follow the actual road surfaces.\n")

    try:
        while True:
            cv2.imshow(WINDOW_NAME, draw_preview(state))
            key = cv2.waitKey(30) & 0xFF
            if key in (ord('q'), 27):
                print("Exited without saving.")
                break
            elif key in (ord('r'), ord('R')):
                try:
                    run_calibration(state)
                except Exception as exc:
                    state.result = None
                    state.message = f"Calibration failed: {exc}"
                    print(f"Calibration failed: {exc}")
            elif key in (ord('s'), ord('S')):
                try:
                    save_config(state)
                    state.message = f"Saved: {CONFIG_PATH}"
                except Exception as exc:
                    state.message = f"Save failed: {exc}"
                    print(f"Save failed: {exc}")
            elif key in (ord('v'), ord('V')):
                state.view_mode = (state.view_mode + 1) % 4
                state.message = ["Overlay view", "Road mask view", "Approach masks view", "Candidate colour mask view"][state.view_mode]
            elif key == ord('['):
                state.ab_tolerance = max(8.0, state.ab_tolerance - 2.0)
                state.result = None
                state.message = "Tighter colour tolerance; press R to rerun."
            elif key == ord(']'):
                state.ab_tolerance = min(80.0, state.ab_tolerance + 2.0)
                state.result = None
                state.message = "Looser colour tolerance; press R to rerun."
            elif key in (ord('-'), ord('_')):
                state.lightness_margin = max(20.0, state.lightness_margin - 5.0)
                state.result = None
                state.message = "Lower lightness range; press R to rerun."
            elif key in (ord('='), ord('+')):
                state.lightness_margin = min(150.0, state.lightness_margin + 5.0)
                state.result = None
                state.message = "Higher lightness range; press R to rerun."
            elif key == ord(','):
                state.inner_radius = max(0, state.inner_radius - 5)
                state.result = None
                state.message = "Smaller central exclusion radius; press R to rerun."
            elif key == ord('.'):
                state.inner_radius = min(130, state.inner_radius + 5)
                state.result = None
                state.message = "Larger central exclusion radius; press R to rerun."
    finally:
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
