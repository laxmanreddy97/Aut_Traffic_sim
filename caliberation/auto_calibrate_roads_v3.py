#!/usr/bin/env python3
"""Automatic four-approach road calibration (v3): marker-guided boundary tracing.

Core idea
---------
1. Detect bright, low-saturation road markings (typically white dashed markings).
2. Use Hough line segments from those markings as directional markers. Their
   position relative to the clicked junction centre votes for one of four arms.
3. Draw a radial core line from the junction centre along each detected arm.
4. At regular intervals, scan perpendicular to that core. Starting just outside
   the centre marking, follow the local asphalt colour until a persistent
   colour change indicates the road edge.
5. Join the left/right boundary samples into four polygons and save the same
   camera_config.json format used by the existing traffic script.

This is a classical, fixed-camera calibration aid, not semantic road detection.
Inspect the preview before saving. Keep the junction clear of vehicles.
"""
from __future__ import annotations

import argparse
import json
import math
import shutil
import time
import traceback
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

try:
    from picamera2 import Picamera2
except ImportError:
    Picamera2 = None

WIDTH, HEIGHT = 640, 480
ROAD_NAMES = ("approach_1", "approach_2", "approach_3", "approach_4")
# Existing camera-label convention: upper-left, upper-right, lower-right, lower-left.
EXPECTED_ANGLES = (225.0, 315.0, 45.0, 135.0)
APPROACH_COLOURS = {
    "approach_1": (255, 80, 30),
    "approach_2": (0, 220, 255),
    "approach_3": (60, 220, 0),
    "approach_4": (220, 0, 220),
}
OUTPUT_DIR = Path("output_difference")
CONFIG_PATH = OUTPUT_DIR / "camera_config.json"
WINDOW_NAME = "Automatic Four-Road Calibration v3 - Core and Edge Tracing"
PANEL_HEIGHT = 72
DEFAULT_CENTER = (320, 245)
DEFAULT_WHITE_V = 155
DEFAULT_WHITE_S = 115
DEFAULT_EDGE_TOL = 23.0
DEFAULT_INNER_RADIUS = 48
DEFAULT_MIN_HALF_WIDTH = 25
DEFAULT_MAX_HALF_WIDTH = 92
DEFAULT_LINE_MIN_LENGTH = 7


def ensure_bgr_frame(frame: np.ndarray, source: str = "image") -> np.ndarray:
    """Return a uint8 HxWx3 BGR image, accepting grayscale/BGRA camera frames too."""
    if frame is None:
        raise RuntimeError(f"{source} is empty")
    frame = np.asarray(frame)

    if frame.ndim == 2:
        frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
    elif frame.ndim == 3:
        channels = frame.shape[2]
        if channels == 1:
            frame = cv2.cvtColor(frame[:, :, 0], cv2.COLOR_GRAY2BGR)
        elif channels == 4:
            frame = cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)
        elif channels != 3:
            raise RuntimeError(
                f"{source} has unsupported shape {frame.shape}; expected HxW, HxWx1, HxWx3 or HxWx4"
            )
    else:
        raise RuntimeError(
            f"{source} has unsupported {frame.ndim}-D shape {frame.shape}; expected a 2-D or 3-D image"
        )

    if frame.dtype != np.uint8:
        if np.issubdtype(frame.dtype, np.floating) and frame.size and float(np.nanmax(frame)) <= 1.0:
            frame = frame * 255.0
        frame = np.clip(np.nan_to_num(frame), 0, 255).astype(np.uint8)

    if frame.ndim != 3 or frame.shape[2] != 3:
        raise RuntimeError(f"Could not normalize {source} to BGR; got shape {frame.shape}")
    return np.ascontiguousarray(frame)


def normalize_frame(frame: np.ndarray) -> np.ndarray:
    frame = ensure_bgr_frame(frame, source="camera frame")
    if frame.shape[:2] != (HEIGHT, WIDTH):
        frame = cv2.resize(frame, (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA)
    return np.ascontiguousarray(frame)


def capture_median_frame(count: int) -> np.ndarray:
    if Picamera2 is None:
        raise RuntimeError("Picamera2 is unavailable. Use --image PATH on a computer.")
    camera = Picamera2()
    started = False
    frames = []
    try:
        cfg = camera.create_preview_configuration(
            main={"size": (WIDTH, HEIGHT), "format": "RGB888"}
        )
        camera.configure(cfg)
        camera.start()
        started = True
        time.sleep(1.0)
        print(f"Capturing {count} frames. Keep the junction EMPTY and camera STILL.")
        for i in range(count):
            frames.append(normalize_frame(camera.capture_array()))
            print(f"\rCaptured {i + 1}/{count}", end="", flush=True)
            time.sleep(0.04)
        print()
    finally:
        if started:
            camera.stop()
        camera.close()
    return np.median(np.stack(frames, axis=0), axis=0).astype(np.uint8)


def load_image(path: Path) -> np.ndarray:
    image = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if image is None:
        raise FileNotFoundError(f"Cannot read image: {path}")
    return normalize_frame(image)


def angle_delta_deg(a: float, b: float) -> float:
    return abs((a - b + 180.0) % 360.0 - 180.0)


def axial_delta_deg(a: float, b: float) -> float:
    """Smallest difference between unoriented line angles (0..180 degrees)."""
    return abs((a - b + 90.0) % 180.0 - 90.0)


class CalibrationState:
    def __init__(self, frame: np.ndarray, center: Tuple[int, int]):
        self.frame = frame
        self.center = center
        self.white_v = DEFAULT_WHITE_V
        self.white_s = DEFAULT_WHITE_S
        self.edge_tolerance = DEFAULT_EDGE_TOL
        self.inner_radius = DEFAULT_INNER_RADIUS
        self.min_half_width = DEFAULT_MIN_HALF_WIDTH
        self.max_half_width = DEFAULT_MAX_HALF_WIDTH
        self.view_mode = 0  # overlay, marker mask, edge/core view, labelled masks
        self.result: Optional[dict] = None
        self.message = "Press R to detect road markings and trace road edges"


def detect_white_markers(frame: np.ndarray, white_v: int, white_s: int) -> np.ndarray:
    """Extract bright, relatively neutral road paint while rejecting the teal base."""
    frame = ensure_bgr_frame(frame, source="marker-detection frame")
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (3, 3), 0), cv2.COLOR_BGR2HSV)
    value = hsv[:, :, 2]
    saturation = hsv[:, :, 1]
    mask = ((value >= white_v) & (saturation <= white_s)).astype(np.uint8) * 255
    # Remove isolated pixels; don't use large closing because it joins unrelated props.
    mask = cv2.morphologyEx(
        mask, cv2.MORPH_OPEN,
        cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2, 2)), iterations=1
    )
    return mask


def detect_core_directions(frame: np.ndarray, center: Tuple[int, int],
                           white_v: int, white_s: int):
    marker_mask = detect_white_markers(frame, white_v, white_s)
    edges = cv2.Canny(marker_mask, 35, 110)
    lines = cv2.HoughLinesP(
        edges, rho=1, theta=np.pi / 180.0,
        threshold=8, minLineLength=DEFAULT_LINE_MIN_LENGTH, maxLineGap=13
    )
    if lines is None:
        raise RuntimeError("No road-marking line segments detected. Adjust the white-marker threshold.")

    cx, cy = center
    votes = np.zeros(360, dtype=np.float32)
    segments = []
    for raw in lines[:, 0, :]:
        x1, y1, x2, y2 = map(int, raw)
        dx, dy = x2 - x1, y2 - y1
        length = float(math.hypot(dx, dy))
        if length < DEFAULT_LINE_MIN_LENGTH:
            continue
        mx, my = (x1 + x2) * 0.5, (y1 + y2) * 0.5
        rx, ry = mx - cx, my - cy
        radius = float(math.hypot(rx, ry))
        if radius < 28 or radius > math.hypot(WIDTH, HEIGHT):
            continue
        radial_angle = (math.degrees(math.atan2(ry, rx)) + 360.0) % 360.0
        segment_angle = (math.degrees(math.atan2(dy, dx)) + 180.0) % 180.0
        delta = axial_delta_deg(segment_angle, radial_angle)
        # Dashed lane marks can be parallel to the arm; transverse stop/dash
        # markings can be perpendicular. Both are useful position markers.
        parallel_error = delta
        perpendicular_error = abs(90.0 - delta)
        alignment_error = min(parallel_error, perpendicular_error)
        if alignment_error > 27.0:
            continue
        alignment_weight = max(0.25, 1.0 - alignment_error / 30.0)
        radial_weight = 0.55 + 0.45 * min(radius / 160.0, 1.0)
        weight = length * alignment_weight * radial_weight
        bin_index = int(round(radial_angle)) % 360
        votes[bin_index] += weight
        segments.append((x1, y1, x2, y2, radial_angle, weight, alignment_error))

    if not segments:
        raise RuntimeError(
            "White features were found, but none aligned with the four approach directions. "
            "Check the centre or lower the marker brightness threshold."
        )

    # Smooth circular vote histogram.
    kernel = cv2.getGaussianKernel(31, 6.0).ravel()
    padded = np.concatenate([votes[-15:], votes, votes[:15]])
    smooth = np.convolve(padded, kernel, mode="same")[15:-15]

    # Use the established fixed-camera quadrants to avoid assigning a chair or
    # other bright prop as an approach. Each arm gets an independent +/- 48deg search.
    directions = []
    strengths = []
    for expected in EXPECTED_ANGLES:
        candidates = [a for a in range(360) if angle_delta_deg(a, expected) <= 48.0]
        if not candidates:
            raise RuntimeError("Internal direction search failed")
        peak = max(candidates, key=lambda a: float(smooth[a]))
        peak_strength = float(smooth[peak])
        if peak_strength < 1.0:
            raise RuntimeError(
                f"No convincing lane-marking direction near {expected:.0f} degrees. "
                "Adjust the centre/white-marker threshold or inspect the empty road."
            )
        # Weighted circular mean of nearby segment radial angles refines the peak.
        nearby = [seg for seg in segments if angle_delta_deg(seg[4], peak) <= 12.0]
        if nearby:
            sx = sum(seg[5] * math.cos(math.radians(seg[4])) for seg in nearby)
            sy = sum(seg[5] * math.sin(math.radians(seg[4])) for seg in nearby)
            refined = (math.degrees(math.atan2(sy, sx)) + 360.0) % 360.0
        else:
            refined = float(peak)
        directions.append(refined)
        strengths.append(peak_strength)

    # Adjacent search windows can overlap; reject implausibly close direction peaks.
    for i in range(4):
        for j in range(i + 1, 4):
            if angle_delta_deg(directions[i], directions[j]) < 48.0:
                raise RuntimeError(
                    "Two arms produced nearly identical marker directions. "
                    "The marking evidence is ambiguous; adjust the centre or threshold."
                )
    return marker_mask, edges, lines, directions, strengths, segments


def lab_colour_distance(lab_pixels: np.ndarray, prototype: np.ndarray) -> np.ndarray:
    """Distance emphasizing chroma, while allowing moderate asphalt brightness changes."""
    diff = lab_pixels.astype(np.float32) - prototype.astype(np.float32)
    return np.sqrt((0.28 * diff[..., 0]) ** 2 + diff[..., 1] ** 2 + diff[..., 2] ** 2)


def estimate_arm_asphalt_colour(frame: np.ndarray, center: Tuple[int, int],
                                angle: float) -> np.ndarray:
    """Estimate an arm-local asphalt colour from both sides of its core line."""
    frame = ensure_bgr_frame(frame, source="asphalt-colour sampling frame")
    lab = cv2.cvtColor(cv2.GaussianBlur(frame, (3, 3), 0), cv2.COLOR_BGR2LAB)
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    cx, cy = center
    theta = math.radians(angle)
    ux, uy = math.cos(theta), math.sin(theta)
    px, py = -uy, ux
    samples = []
    # Sample asphalt away from the central white dash/marking and away from edges.
    for radius in range(58, 151, 6):
        bx, by = cx + radius * ux, cy + radius * uy
        for side in (-1, 1):
            for lateral in (10, 16, 22, 28, 34):
                x = int(round(bx + side * lateral * px))
                y = int(round(by + side * lateral * py))
                if 2 <= x < WIDTH - 2 and 2 <= y < HEIGHT - 2:
                    L = int(lab[y, x, 0])
                    S = int(hsv[y, x, 1])
                    V = int(hsv[y, x, 2])
                    # Asphalt is usually muted and darker than white paint.
                    if S <= 145 and 25 <= V <= 185 and 25 <= L <= 195:
                        samples.append(lab[y, x].astype(np.float32))
    if len(samples) < 18:
        raise RuntimeError(
            f"Insufficient asphalt samples along {angle:.1f} degrees. "
            "Move the junction centre or check that this road is unobstructed."
        )
    arr = np.stack(samples)
    # Median suppresses occasional railing/wire/marking samples.
    return np.median(arr, axis=0).astype(np.float32)


def _sample_line(lab: np.ndarray, center_xy: Tuple[float, float],
                 perp: Tuple[float, float], offsets: np.ndarray) -> np.ndarray:
    bx, by = center_xy
    px, py = perp
    xs = np.rint(bx + offsets * px).astype(np.int32)
    ys = np.rint(by + offsets * py).astype(np.int32)
    valid = (xs >= 0) & (xs < WIDTH) & (ys >= 0) & (ys < HEIGHT)
    samples = np.zeros((len(offsets), 3), dtype=np.float32)
    if np.any(valid):
        samples[valid] = lab[ys[valid], xs[valid]].astype(np.float32)
    return samples, valid


def trace_one_side(lab: np.ndarray, base: Tuple[float, float], perp: Tuple[float, float],
                   sign: int, prototype: np.ndarray, tolerance: float,
                   min_width: int, max_width: int) -> Optional[float]:
    """Trace from the core outwards; stop at a persistent non-road colour transition."""
    # Skip the central paint/marker itself, then scan one pixel at a time.
    distances = np.arange(min_width, max_width + 1, dtype=np.float32)
    signed = distances * float(sign)
    pixels, valid = _sample_line(lab, base, perp, signed)
    if not np.all(valid):
        # The frame edge may truncate the search; retain only valid samples.
        indices = np.where(valid)[0]
        if len(indices) < 10:
            return None
        last_valid = int(indices[-1])
        pixels = pixels[:last_valid + 1]
        distances = distances[:last_valid + 1]
    d = lab_colour_distance(pixels, prototype)
    # Median filter over 5 pixels to ignore tiny texture/paint variations.
    if len(d) >= 7:
        padded = np.pad(d.astype(np.float32), (3, 3), mode="edge")
        windows = np.lib.stride_tricks.sliding_window_view(padded, 7)
        d = np.median(windows, axis=1)

    # Find the first persistent mismatch. A short white dash or crack is skipped;
    # the exterior beyond the physical road edge remains dissimilar for many pixels.
    persistence = 11
    for idx in range(0, max(0, len(d) - persistence + 1)):
        window = d[idx:idx + persistence]
        if len(window) < persistence:
            break
        high_fraction = float(np.mean(window > tolerance))
        mean_distance = float(np.mean(window))
        if high_fraction >= 0.82 and mean_distance > tolerance * 1.18:
            edge_offset = float(distances[idx])
            if edge_offset >= min_width:
                return max(float(min_width), edge_offset - 2.0)
    # If the road reaches the image edge, use the last reliable point as boundary.
    if len(d) and float(np.median(d[-min(8, len(d)):])) <= tolerance:
        return float(distances[-1])
    return None


def median_smooth(values: Sequence[float], window: int = 5) -> np.ndarray:
    arr = np.asarray(values, dtype=np.float32)
    if len(arr) < 3:
        return arr
    r = window // 2
    padded = np.pad(arr, (r, r), mode="edge")
    return np.asarray([np.median(padded[i:i + window]) for i in range(len(arr))], dtype=np.float32)


def interpolate_short_gaps(values: List[Optional[float]], max_gap: int = 3) -> List[Optional[float]]:
    out = list(values)
    valid = [i for i, v in enumerate(out) if v is not None]
    for a, b in zip(valid, valid[1:]):
        gap = b - a - 1
        if 0 < gap <= max_gap:
            for k in range(1, gap + 1):
                t = k / (gap + 1)
                out[a + k] = float(out[a] * (1 - t) + out[b] * t)
    return out


def robust_offset_profile(radii: Sequence[float], values: Sequence[Optional[float]],
                          min_points: int = 7) -> Tuple[np.ndarray, dict]:
    """Reject isolated edge hits and fit a gently varying road half-width.

    A fixed overhead camera generally sees a fairly smooth road boundary. Small
    objects, shadows and rails can create abrupt false transitions. A robust
    linear profile suppresses those local spikes while retaining gradual taper.
    """
    rr = np.asarray(radii, dtype=np.float32)
    yy = np.asarray([np.nan if v is None else float(v) for v in values], dtype=np.float32)
    good = np.isfinite(yy)
    if int(good.sum()) < min_points:
        raise RuntimeError(f"Only {int(good.sum())} usable boundary samples; need at least {min_points}.")

    raw = yy[good]
    median = float(np.median(raw))
    mad = float(np.median(np.abs(raw - median)))
    # Retain the dominant width band; MAD is robust to isolated rails/objects.
    band = max(10.0, min(23.0, 2.8 * 1.4826 * mad))
    inlier = good & (np.abs(yy - median) <= band)
    if int(inlier.sum()) < min_points:
        inlier = good

    # Fit a first-order profile, limiting slope to avoid following local clutter.
    if int(inlier.sum()) >= min_points:
        slope, intercept = np.polyfit(rr[inlier], yy[inlier], 1)
        slope = float(np.clip(slope, -0.075, 0.075))
        intercept = float(np.median(yy[inlier] - slope * rr[inlier]))
    else:
        slope, intercept = 0.0, median

    fitted = intercept + slope * rr
    fitted = np.clip(fitted, 22.0, 100.0)
    residual = yy[inlier] - fitted[inlier]
    rmse = float(np.sqrt(np.mean(residual ** 2))) if len(residual) else float("inf")
    stats = {
        "samples": int(good.sum()),
        "inliers": int(inlier.sum()),
        "median_half_width": median,
        "fitted_start": float(fitted[0]),
        "fitted_end": float(fitted[-1]),
        "slope": slope,
        "rmse": rmse,
    }
    return fitted, stats


def trace_approach_boundaries(frame: np.ndarray, center: Tuple[int, int], angle: float,
                              inner_radius: int, edge_tolerance: float,
                              min_half_width: int, max_half_width: int):
    frame = ensure_bgr_frame(frame, source="boundary-tracing frame")
    lab = cv2.cvtColor(cv2.GaussianBlur(frame, (3, 3), 0), cv2.COLOR_BGR2LAB)
    prototype = estimate_arm_asphalt_colour(frame, center, angle)
    cx, cy = center
    theta = math.radians(angle)
    ux, uy = math.cos(theta), math.sin(theta)
    px, py = -uy, ux

    max_radius = int(math.hypot(WIDTH, HEIGHT))
    radii: List[float] = []
    left: List[Optional[float]] = []
    right: List[Optional[float]] = []
    # Fewer, more widely separated cross-sections reduce sensitivity to small props.
    for radius in range(max(inner_radius + 18, 68), max_radius, 8):
        bx, by = cx + radius * ux, cy + radius * uy
        if bx < -2 or bx >= WIDTH + 2 or by < -2 or by >= HEIGHT + 2:
            break
        l = trace_one_side(
            lab, (bx, by), (px, py), -1, prototype, edge_tolerance,
            min_half_width, max_half_width
        )
        r = trace_one_side(
            lab, (bx, by), (px, py), +1, prototype, edge_tolerance,
            min_half_width, max_half_width
        )
        radii.append(float(radius))
        left.append(l)
        right.append(r)

    if len(radii) < 7:
        raise RuntimeError(f"The detected core at {angle:.1f}° leaves too few cross-sections inside the image.")

    # Fill only short gaps before fitting; long gaps remain excluded as occlusions.
    left = interpolate_short_gaps(left, 3)
    right = interpolate_short_gaps(right, 3)
    left_profile, left_stats = robust_offset_profile(radii, left)
    right_profile, right_stats = robust_offset_profile(radii, right)

    left_points, right_points = [], []
    for radius, lo, ro in zip(radii, left_profile, right_profile):
        bx, by = cx + radius * ux, cy + radius * uy
        lp = (bx - lo * px, by - lo * py)
        rp = (bx + ro * px, by + ro * py)
        left_points.append((int(np.clip(round(lp[0]), 0, WIDTH - 1)),
                            int(np.clip(round(lp[1]), 0, HEIGHT - 1))))
        right_points.append((int(np.clip(round(rp[0]), 0, WIDTH - 1)),
                             int(np.clip(round(rp[1]), 0, HEIGHT - 1))))

    polygon = np.asarray(left_points + right_points[::-1], dtype=np.int32)
    # Remove repeated/degenerate geometry and reject a collapsed polygon.
    polygon = cv2.approxPolyDP(polygon.reshape(-1, 1, 2), 2.0, True).reshape(-1, 2)
    if len(polygon) < 4 or abs(float(cv2.contourArea(polygon.reshape(-1, 1, 2)))) < 1200:
        raise RuntimeError(f"Boundary polygon for {angle:.1f}° is degenerate; check centre and width limits.")
    mask = np.zeros((HEIGHT, WIDTH), dtype=np.uint8)
    cv2.fillPoly(mask, [polygon], 255)
    quality = {"left": left_stats, "right": right_stats,
               "median_road_width": left_stats["median_half_width"] + right_stats["median_half_width"]}
    return mask, polygon, (left_points, right_points), prototype, quality


def run_calibration(state: CalibrationState) -> None:
    # Normalize again here because this is the single entry point used by the UI.
    # It protects the processing functions if Picamera2 supplies grayscale/BGRA data.
    state.frame = normalize_frame(state.frame)
    marker_mask, marker_edges, lines, directions, strengths, segments = detect_core_directions(
        state.frame, state.center, state.white_v, state.white_s
    )
    results = {}
    masks: Dict[str, np.ndarray] = {}
    polygons: Dict[str, np.ndarray] = {}
    boundaries = {}
    prototypes = {}
    quality = {}
    for name, angle in zip(ROAD_NAMES, directions):
        mask, polygon, boundary, prototype, arm_quality = trace_approach_boundaries(
            state.frame, state.center, angle, state.inner_radius,
            state.edge_tolerance, state.min_half_width, state.max_half_width
        )
        masks[name] = mask
        polygons[name] = polygon
        boundaries[name] = boundary
        prototypes[name] = prototype
        quality[name] = arm_quality

    state.result = {
        "marker_mask": marker_mask,
        "marker_edges": marker_edges,
        "hough_lines": lines,
        "segments": segments,
        "directions": directions,
        "strengths": strengths,
        "masks": masks,
        "polygons": polygons,
        "boundaries": boundaries,
        "prototypes": prototypes,
        "quality": quality,
    }
    warnings = calibration_warnings(state)
    state.message = ("Review all four arms; quality warnings present (S blocked, F force-save)."
                     if warnings else "Core lines and smoothed boundaries traced. Inspect all four arms before saving.")
    print("Detected core directions (clockwise image coordinates):")
    for name, angle, strength in zip(ROAD_NAMES, directions, strengths):
        q = quality[name]
        print(f"  {name}: {angle:.1f} degrees | marker vote={strength:.1f} | "
              f"width≈{q['median_road_width']:.0f}px | "
              f"boundary RMSE L/R={q['left']['rmse']:.1f}/{q['right']['rmse']:.1f}px")


def polygon_points(poly: np.ndarray) -> List[List[int]]:
    contour = poly.reshape(-1, 1, 2).astype(np.int32)
    perimeter = cv2.arcLength(contour, True)
    approx = cv2.approxPolyDP(contour, max(1.0, 0.0025 * perimeter), True)
    pts = approx.reshape(-1, 2)
    return [[int(x), int(y)] for x, y in pts]


def draw_preview(state: CalibrationState) -> np.ndarray:
    frame = state.frame.copy()
    cx, cy = state.center
    if state.result is not None:
        res = state.result
        if state.view_mode == 1:
            frame = cv2.cvtColor(res["marker_mask"], cv2.COLOR_GRAY2BGR)
        elif state.view_mode == 2:
            # Show detected core rays and traced road edges.
            for name, angle in zip(ROAD_NAMES, res["directions"]):
                theta = math.radians(angle)
                end = (int(cx + 600 * math.cos(theta)), int(cy + 600 * math.sin(theta)))
                cv2.line(frame, (cx, cy), end, APPROACH_COLOURS[name], 2, cv2.LINE_AA)
                left_pts, right_pts = res["boundaries"][name]
                if len(left_pts) > 1:
                    cv2.polylines(frame, [np.asarray(left_pts, np.int32)], False,
                                  APPROACH_COLOURS[name], 2, cv2.LINE_AA)
                    cv2.polylines(frame, [np.asarray(right_pts, np.int32)], False,
                                  APPROACH_COLOURS[name], 2, cv2.LINE_AA)
        elif state.view_mode == 3:
            frame = np.zeros_like(frame)
            for name in ROAD_NAMES:
                frame[res["masks"][name] > 0] = APPROACH_COLOURS[name]
        else:
            overlay = frame.copy()
            for name in ROAD_NAMES:
                overlay[res["masks"][name] > 0] = APPROACH_COLOURS[name]
            frame = cv2.addWeighted(frame, 0.62, overlay, 0.38, 0)
            for name, poly in res["polygons"].items():
                cv2.polylines(frame, [poly.reshape(-1, 1, 2)], True,
                              APPROACH_COLOURS[name], 2, cv2.LINE_AA)
                # Core line.
                idx = ROAD_NAMES.index(name)
                angle = res["directions"][idx]
                theta = math.radians(angle)
                end = (int(cx + 600 * math.cos(theta)), int(cy + 600 * math.sin(theta)))
                cv2.line(frame, (cx, cy), end, APPROACH_COLOURS[name], 1, cv2.LINE_AA)
                label_radius = 180
                lx = int(np.clip(cx + label_radius * math.cos(theta), 8, WIDTH - 145))
                ly = int(np.clip(cy + label_radius * math.sin(theta), 20, HEIGHT - 8))
                q = res["quality"][name]
                cv2.putText(frame, f"{name} {q['median_road_width']:.0f}px", (lx, ly),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.42, APPROACH_COLOURS[name], 1, cv2.LINE_AA)
                pts = res["boundaries"][name]
                if pts[0]:
                    cv2.circle(frame, pts[0][0], 3, APPROACH_COLOURS[name], -1)

    cv2.circle(frame, (cx, cy), 6, (255, 255, 255), -1)
    cv2.circle(frame, (cx, cy), 12, (0, 0, 0), 2)
    panel = np.zeros((PANEL_HEIGHT, WIDTH, 3), dtype=np.uint8)
    cv2.putText(panel,
        f"Centre: ({cx},{cy}) | white V>={state.white_v} S<={state.white_s} | edge tol={state.edge_tolerance:.1f} | inner={state.inner_radius}px",
        (8, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (245, 245, 245), 1, cv2.LINE_AA)
    cv2.putText(panel,
        "R trace  S save  F force-save  V view  click centre  [ ] marker V  -/+ tol  ,/. radius  Q quit",
        (8, 49), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (220, 220, 220), 1, cv2.LINE_AA)
    display = np.vstack([panel, frame])
    cv2.putText(display, state.message[:100], (8, HEIGHT + PANEL_HEIGHT - 5),
                cv2.FONT_HERSHEY_SIMPLEX, 0.37, (0, 255, 255), 1, cv2.LINE_AA)
    return display


def on_mouse(event, x, y, flags, state: CalibrationState):
    if event == cv2.EVENT_LBUTTONDOWN and PANEL_HEIGHT <= y < PANEL_HEIGHT + HEIGHT:
        state.center = (int(np.clip(x, 0, WIDTH - 1)),
                        int(np.clip(y - PANEL_HEIGHT, 0, HEIGHT - 1)))
        state.result = None
        state.message = "Junction centre moved. Press R to rerun marker detection and edge tracing."


def calibration_warnings(state: CalibrationState) -> List[str]:
    """Return warnings for suspicious widths or unstable boundary traces."""
    warnings = []
    if state.result is None:
        return ["No calibration result is available."]
    for index, name in enumerate(ROAD_NAMES):
        q = state.result["quality"][name]
        width = float(q["median_road_width"])
        left_rmse = float(q["left"]["rmse"])
        right_rmse = float(q["right"]["rmse"])
        marker_strength = float(state.result["strengths"][index])
        angle = float(state.result["directions"][index])
        if not 55.0 <= width <= 205.0:
            warnings.append(f"{name}: estimated width {width:.0f}px is outside the expected range.")
        if max(left_rmse, right_rmse) > 20.0:
            warnings.append(
                f"{name}: boundary profile is unstable (left/right RMSE "
                f"{left_rmse:.1f}/{right_rmse:.1f}px)."
            )
        if marker_strength < 5.0:
            warnings.append(f"{name}: weak road-marking evidence ({marker_strength:.1f}).")
        if angle_delta_deg(angle, EXPECTED_ANGLES[index]) > 38.0:
            warnings.append(f"{name}: detected core direction {angle:.1f}° is far from its approach sector.")
    return warnings


def save_config(state: CalibrationState, force: bool = False) -> None:
    if state.result is None:
        raise RuntimeError("Run calibration first (press R).")
    warnings = calibration_warnings(state)
    if warnings and not force:
        raise RuntimeError("Quality check raised warnings: " + " | ".join(warnings) + " Press F to force-save only after inspecting every mask.")
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    if CONFIG_PATH.exists():
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        backup = CONFIG_PATH.with_name(f"camera_config.backup_{stamp}.json")
        shutil.copy2(CONFIG_PATH, backup)
        print(f"Previous calibration backed up to: {backup}")

    roads = {name: polygon_points(state.result["polygons"][name]) for name in ROAD_NAMES}
    data = {
        "auto_calibrated": True,
        "calibration_method": "white_road_markers_core_guided_boundary_tracing_v3",
        "image_size": [WIDTH, HEIGHT],
        "junction_center": [int(state.center[0]), int(state.center[1])],
        "marker_detection": {
            "minimum_value": int(state.white_v),
            "maximum_saturation": int(state.white_s),
        },
        "boundary_tracing": {
            "colour_distance_tolerance": float(state.edge_tolerance),
            "inner_radius_px": int(state.inner_radius),
            "minimum_half_width_px": int(state.min_half_width),
            "maximum_half_width_px": int(state.max_half_width),
        },
        "approach_directions_degrees": {
            name: float(angle)
            for name, angle in zip(ROAD_NAMES, state.result["directions"])
        },
        "boundary_quality": state.result.get("quality", {}),
        "roads": roads,
    }
    temp_path = CONFIG_PATH.with_suffix(".json.tmp")
    with temp_path.open("w", encoding="utf-8") as f:
        json.dump(data, f, indent=2)
    temp_path.replace(CONFIG_PATH)
    print(f"\nCalibration saved: {CONFIG_PATH.resolve()}")
    for name, pts in roads.items():
        print(f"  {name}: {len(pts)} polygon vertices")


def parse_args():
    parser = argparse.ArgumentParser(description="Automatic four-road calibration v3")
    parser.add_argument("--image", type=Path, help="Use a saved frame instead of Picamera2")
    parser.add_argument("--frames", type=int, default=20, help="Median capture frame count")
    parser.add_argument("--center", nargs=2, type=int, default=DEFAULT_CENTER,
                        metavar=("X", "Y"), help="Initial junction centre (640x480 coordinates)")
    return parser.parse_args()


def main():
    args = parse_args()
    frame = load_image(args.image) if args.image else capture_median_frame(max(1, args.frames))
    center = (int(np.clip(args.center[0], 0, WIDTH - 1)),
              int(np.clip(args.center[1], 0, HEIGHT - 1)))
    state = CalibrationState(frame, center)
    cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(WINDOW_NAME, on_mouse, state)
    print("\nAutomatic road calibration v3 - marker-guided boundary tracing")
    print("1. Clear all vehicles from the junction.")
    print("2. Click the intersection centre (where the four road arms meet).")
    print("3. Press R. White road markings estimate the four core directions.")
    print("4. The script scans perpendicular to each core until a persistent road-edge transition.")
    print("5. Use V to inspect marker mask, edge/core view, and final masks.")
    print("6. Press S to save when quality checks pass; F bypasses warnings only after visual inspection.\n")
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
                    state.message = f"Calibration failed: {type(exc).__name__}: {exc}"
                    print(f"\nCalibration failed: {type(exc).__name__}: {exc}")
                    print("Full traceback (share this if the error persists):")
                    traceback.print_exc()
            elif key in (ord('s'), ord('S'), ord('f'), ord('F')):
                force = key in (ord('f'), ord('F'))
                try:
                    save_config(state, force=force)
                    state.message = f"Saved: {CONFIG_PATH}"
                except Exception as exc:
                    state.message = f"Save blocked: {exc}"
                    print(f"Save blocked: {exc}")
            elif key in (ord('v'), ord('V')):
                state.view_mode = (state.view_mode + 1) % 4
                state.message = ["Overlay: traced road polygons + core lines",
                                 "Marker mask: white pixels used to estimate core lines",
                                 "Core + edge view: rays and left/right road boundaries",
                                 "Approach masks: four final regions"][state.view_mode]
            elif key == ord('['):
                state.white_v = max(90, state.white_v - 5)
                state.result = None
                state.message = "Lower white-marker brightness threshold; press R to rerun."
            elif key == ord(']'):
                state.white_v = min(245, state.white_v + 5)
                state.result = None
                state.message = "Higher white-marker brightness threshold; press R to rerun."
            elif key in (ord('-'), ord('_')):
                state.edge_tolerance = max(8.0, state.edge_tolerance - 2.0)
                state.result = None
                state.message = "Tighter road-edge colour tolerance; press R to rerun."
            elif key in (ord('='), ord('+')):
                state.edge_tolerance = min(65.0, state.edge_tolerance + 2.0)
                state.result = None
                state.message = "Looser road-edge colour tolerance; press R to rerun."
            elif key == ord(','):
                state.inner_radius = max(0, state.inner_radius - 5)
                state.result = None
                state.message = "Smaller central exclusion radius; press R to rerun."
            elif key == ord('.'):
                state.inner_radius = min(140, state.inner_radius + 5)
                state.result = None
                state.message = "Larger central exclusion radius; press R to rerun."
    finally:
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
