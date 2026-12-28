#!/usr/bin/env python3
"""Automatic four-approach road-region proposal for the Raspberry Pi traffic project.

Method:
  1. Capture a short burst and take the per-pixel median to reduce moving-object noise.
  2. Extract image edges using a Sobel-gradient-based Canny detector.
  3. Detect long line segments with the probabilistic Hough transform.
  4. Estimate one dominant road direction in each image quadrant.
  5. Generate four radial trapezoid/wedge polygons around the detected junction.
  6. Show the proposal for visual verification before saving camera_config.json.

This is intentionally a visual-review calibration tool. Edge geometry can be confused
by barriers, shadows, markings, or other structures; do not save unless the proposed
polygons follow the actual four road approaches in the preview.

Controls in preview:
  S       Save to output_difference/camera_config.json
  Q / ESC Quit without saving
  R       Re-capture and re-run (camera mode); re-run analysis (image mode)
  Mouse   Left-click to move the estimated junction centre
  [ / ]   Decrease / increase road half-angle by 1 degree
  - / =   Decrease / increase inner cut-out radius by 2 pixels
  H       Toggle detected Hough line overlay
  C       Reset junction centre to image centre

Optional offline test:
  python3 auto_calibrate_roads.py --image path/to/frame.png

Default camera mode requires Picamera2 and runs on the Raspberry Pi.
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
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

WIDTH = 640
HEIGHT = 480
CAMERA_FORMAT = "RGB888"
ROAD_NAMES = ("approach_1", "approach_2", "approach_3", "approach_4")

DEFAULT_OUTPUT = Path("output_difference") / "camera_config.json"
PREVIEW_PATH = Path("output_difference") / "auto_calibration_preview.png"
EDGE_PATH = Path("output_difference") / "auto_calibration_edges.png"

DEFAULT_FRAMES = 20
CAPTURE_DELAY = 0.04
BLUR_SIZE = 5
CANNY_LOW = 45
CANNY_HIGH = 130
HOUGH_RHO = 1
HOUGH_THETA = np.pi / 180.0
HOUGH_THRESHOLD = 35
MIN_LINE_LENGTH = 45
MAX_LINE_GAP = 18

DEFAULT_HALF_ANGLE = 15.0
DEFAULT_INNER_RADIUS = 38
MIN_HALF_ANGLE = 6.0
MAX_HALF_ANGLE = 28.0
MIN_INNER_RADIUS = 12
MAX_INNER_RADIUS = 100

WINDOW_NAME = "Automatic Four-Road Calibration - Review Before Saving"

# The labels intentionally follow the current camera display convention:
# approach_1 = top-left, approach_2 = top-right,
# approach_3 = bottom-right, approach_4 = bottom-left.
QUADRANTS = (
    ("approach_1", "top-left", -1, -1),
    ("approach_2", "top-right", 1, -1),
    ("approach_3", "bottom-right", 1, 1),
    ("approach_4", "bottom-left", -1, 1),
)


def normalize_frame(frame: np.ndarray) -> np.ndarray:
    """Normalize a camera/image frame to a 640x480 3-channel OpenCV image."""
    if frame is None:
        raise ValueError("Received an empty image frame")

    if frame.ndim == 2:
        frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
    elif frame.ndim == 3 and frame.shape[2] == 4:
        frame = frame[:, :, :3]
    elif frame.ndim != 3 or frame.shape[2] != 3:
        raise ValueError(f"Unexpected frame shape: {frame.shape}")

    if frame.shape[:2] != (HEIGHT, WIDTH):
        frame = cv2.resize(frame, (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA)

    return np.ascontiguousarray(frame)


def capture_camera_median(frame_count: int = DEFAULT_FRAMES) -> np.ndarray:
    """Capture a burst from Picamera2 and return its per-pixel median frame."""
    try:
        from picamera2 import Picamera2
    except ImportError as exc:
        raise RuntimeError(
            "Picamera2 is not installed. Run this on the Raspberry Pi, or use "
            "--image path/to/frame.png for offline testing."
        ) from exc

    camera = Picamera2()
    started = False
    frames: List[np.ndarray] = []
    try:
        config = camera.create_preview_configuration(
            main={"size": (WIDTH, HEIGHT), "format": CAMERA_FORMAT}
        )
        camera.configure(config)
        camera.start()
        started = True
        time.sleep(1.0)

        print(
            f"Capturing {frame_count} frames. Keep the camera fixed and, "
            "as far as possible, keep vehicles out of the junction."
        )
        for index in range(frame_count):
            frames.append(normalize_frame(camera.capture_array()))
            print(f"\rFrame {index + 1}/{frame_count}", end="", flush=True)
            time.sleep(CAPTURE_DELAY)
        print()

        # Median is more resistant than a mean to vehicles that move during capture.
        stack = np.stack(frames, axis=0)
        median = np.median(stack, axis=0).astype(np.uint8)
        return median
    finally:
        if started:
            camera.stop()
        camera.close()


def load_image(path: Path) -> np.ndarray:
    image = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if image is None:
        raise FileNotFoundError(f"Could not read image: {path}")
    return normalize_frame(image)


def detect_edges_and_lines(frame: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Detect edges and long line segments using Canny + HoughLinesP."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    blurred = cv2.GaussianBlur(gray, (BLUR_SIZE, BLUR_SIZE), 0)

    # Canny computes image gradients (Sobel derivatives internally), then
    # suppresses non-maxima and applies hysteresis to produce cleaner edges.
    edges = cv2.Canny(blurred, CANNY_LOW, CANNY_HIGH, L2gradient=True)

    # Close tiny gaps in long boundaries before Hough extraction.
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
    edges_for_hough = cv2.morphologyEx(edges, cv2.MORPH_CLOSE, kernel, iterations=1)

    raw_lines = cv2.HoughLinesP(
        edges_for_hough,
        rho=HOUGH_RHO,
        theta=HOUGH_THETA,
        threshold=HOUGH_THRESHOLD,
        minLineLength=MIN_LINE_LENGTH,
        maxLineGap=MAX_LINE_GAP,
    )

    if raw_lines is None:
        lines = np.empty((0, 4), dtype=np.int32)
    else:
        lines = raw_lines.reshape(-1, 4).astype(np.int32)

    return edges, lines


def angular_difference_180(angle_a: float, angle_b: float) -> float:
    """Smallest absolute difference between two unoriented line angles."""
    return abs((angle_a - angle_b + 90.0) % 180.0 - 90.0)


def dominant_axis_for_quadrant(
    lines: np.ndarray,
    center: Tuple[int, int],
    sx: int,
    sy: int,
) -> Tuple[float, float, int]:
    """Return (line angle modulo 180, support score, candidate count).

    A quadrant-specific angle window rejects many unrelated horizontal/vertical
    structures. Segment length is used as a simple support measure.
    """
    cx, cy = center
    corner_x = 0.0 if sx < 0 else float(WIDTH - 1)
    corner_y = 0.0 if sy < 0 else float(HEIGHT - 1)
    expected = math.degrees(math.atan2(corner_y - cy, corner_x - cx)) % 180.0

    # A 1-degree weighted histogram within +/- 35 degrees of the corner direction.
    histogram = np.zeros(71, dtype=np.float64)
    candidate_count = 0

    for x1, y1, x2, y2 in lines:
        dx = float(x2 - x1)
        dy = float(y2 - y1)
        length = math.hypot(dx, dy)
        if length < MIN_LINE_LENGTH:
            continue

        mx = (x1 + x2) / 2.0
        my = (y1 + y2) / 2.0
        if sx < 0 and mx >= cx:
            continue
        if sx > 0 and mx < cx:
            continue
        if sy < 0 and my >= cy:
            continue
        if sy > 0 and my < cy:
            continue

        # Discard tiny central fragments; they are often crosswalk/vehicle edges.
        if math.hypot(mx - cx, my - cy) < 25.0:
            continue

        angle = math.degrees(math.atan2(dy, dx)) % 180.0
        delta = (angle - expected + 90.0) % 180.0 - 90.0
        if abs(delta) > 35.0:
            continue

        bin_index = int(round(delta)) + 35
        bin_index = max(0, min(70, bin_index))
        # Mildly discount segments far away from the junction, while retaining
        # enough support from the long visible road edges.
        radial_distance = math.hypot(mx - cx, my - cy)
        distance_weight = 1.0 / (1.0 + radial_distance / 900.0)
        histogram[bin_index] += length * distance_weight
        candidate_count += 1

    if candidate_count == 0 or float(histogram.sum()) < 60.0:
        return expected, 0.0, candidate_count

    # Smooth neighbouring bins so small Hough angle variations form one peak.
    smoothed = cv2.GaussianBlur(
        histogram.reshape(1, -1), (0, 0), sigmaX=2.0
    ).reshape(-1)
    peak = int(np.argmax(smoothed))

    # Weighted mean around the strongest local peak gives sub-degree stability.
    lo = max(0, peak - 4)
    hi = min(71, peak + 5)
    local_weights = histogram[lo:hi]
    offsets = np.arange(lo, hi, dtype=np.float64) - 35.0
    if local_weights.sum() > 0:
        local_delta = float(np.average(offsets, weights=local_weights))
    else:
        local_delta = float(peak - 35)

    estimated_angle = (expected + local_delta) % 180.0
    support = float(smoothed[peak])
    return estimated_angle, support, candidate_count


def point_on_frame_ray(
    center: Tuple[int, int], angle_degrees: float
) -> Tuple[float, float]:
    """Return the first intersection of a ray with the image rectangle."""
    cx, cy = map(float, center)
    theta = math.radians(angle_degrees)
    dx = math.cos(theta)
    dy = math.sin(theta)

    candidates: List[float] = []
    if dx > 1e-9:
        candidates.append((WIDTH - 1 - cx) / dx)
    elif dx < -1e-9:
        candidates.append((0 - cx) / dx)
    if dy > 1e-9:
        candidates.append((HEIGHT - 1 - cy) / dy)
    elif dy < -1e-9:
        candidates.append((0 - cy) / dy)

    positive = [value for value in candidates if value > 0]
    if not positive:
        raise ValueError("Could not extend a road direction to the image boundary")

    distance = min(positive)
    x = cx + distance * dx
    y = cy + distance * dy
    x = float(np.clip(x, 0, WIDTH - 1))
    y = float(np.clip(y, 0, HEIGHT - 1))
    return x, y


def directed_angle(angle_mod_180: float, sx: int, sy: int) -> float:
    """Choose the 0..360 direction pointing into the requested image quadrant."""
    angle = angle_mod_180 % 180.0
    vx = math.cos(math.radians(angle))
    vy = math.sin(math.radians(angle))
    if vx * sx + vy * sy < 0:
        angle = (angle + 180.0) % 360.0
    return angle


def make_wedge_polygon(
    center: Tuple[int, int],
    axis_angle: float,
    half_angle: float,
    inner_radius: int,
) -> np.ndarray:
    """Create a trapezoid-like approach polygon bounded by two rays."""
    angle_a = axis_angle - half_angle
    angle_b = axis_angle + half_angle
    cx, cy = map(float, center)

    a_rad = math.radians(angle_a)
    b_rad = math.radians(angle_b)
    near_a = (cx + inner_radius * math.cos(a_rad), cy + inner_radius * math.sin(a_rad))
    near_b = (cx + inner_radius * math.cos(b_rad), cy + inner_radius * math.sin(b_rad))
    far_a = point_on_frame_ray(center, angle_a)
    far_b = point_on_frame_ray(center, angle_b)

    polygon = np.asarray(
        [near_a, far_a, far_b, near_b], dtype=np.float64
    )
    polygon[:, 0] = np.clip(np.rint(polygon[:, 0]), 0, WIDTH - 1)
    polygon[:, 1] = np.clip(np.rint(polygon[:, 1]), 0, HEIGHT - 1)
    return polygon.astype(np.int32)


def generate_road_polygons(
    lines: np.ndarray,
    center: Tuple[int, int],
    half_angle: float,
    inner_radius: int,
) -> Tuple[Dict[str, np.ndarray], Dict[str, dict]]:
    """Estimate each road axis and generate its approach polygon."""
    polygons: Dict[str, np.ndarray] = {}
    diagnostics: Dict[str, dict] = {}

    for name, _label, sx, sy in QUADRANTS:
        angle_mod, support, count = dominant_axis_for_quadrant(lines, center, sx, sy)
        angle = directed_angle(angle_mod, sx, sy)
        polygon = make_wedge_polygon(center, angle, half_angle, inner_radius)
        polygons[name] = polygon
        diagnostics[name] = {
            "axis_angle_deg": round(angle, 2),
            "line_support": round(support, 1),
            "candidate_lines": int(count),
            "used_fallback_direction": support <= 0.0,
        }

    return polygons, diagnostics


def draw_preview(
    frame: np.ndarray,
    lines: np.ndarray,
    polygons: Dict[str, np.ndarray],
    diagnostics: Dict[str, dict],
    center: Tuple[int, int],
    half_angle: float,
    inner_radius: int,
    show_lines: bool,
) -> np.ndarray:
    """Draw proposed road polygons and calibration diagnostics."""
    display = frame.copy()

    colors = {
        "approach_1": (255, 120, 0),
        "approach_2": (0, 220, 255),
        "approach_3": (0, 200, 80),
        "approach_4": (220, 0, 220),
    }

    if show_lines:
        for x1, y1, x2, y2 in lines:
            cv2.line(display, (int(x1), int(y1)), (int(x2), int(y2)), (100, 100, 100), 1)

    overlay = display.copy()
    for name, polygon in polygons.items():
        color = colors[name]
        cv2.fillPoly(overlay, [polygon], color)
    display = cv2.addWeighted(display, 0.78, overlay, 0.22, 0)

    for name, polygon in polygons.items():
        color = colors[name]
        cv2.polylines(display, [polygon], True, color, 2, cv2.LINE_AA)
        x_values = polygon[:, 0]
        y_values = polygon[:, 1]
        label_x = int(np.mean(x_values))
        label_y = int(np.mean(y_values))
        details = diagnostics[name]
        label = f"{name}  {details['axis_angle_deg']:.1f} deg"
        if details["used_fallback_direction"]:
            label += " (fallback)"
        cv2.putText(
            display,
            label,
            (max(5, min(WIDTH - 210, label_x - 55)), max(18, min(HEIGHT - 8, label_y))),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.40,
            color,
            1,
            cv2.LINE_AA,
        )

    cx, cy = center
    cv2.drawMarker(display, (cx, cy), (255, 255, 255), cv2.MARKER_CROSS, 22, 2)
    cv2.circle(display, (cx, cy), inner_radius, (255, 255, 255), 1, cv2.LINE_AA)

    panel_lines = [
        f"Center: ({cx}, {cy}) | Half-angle: {half_angle:.1f} deg | Inner radius: {inner_radius}px",
        "S: SAVE   Q/ESC: QUIT   Mouse: move center   [ ]: angle   -/=: radius   H: lines   R: rerun",
    ]
    cv2.rectangle(display, (0, 0), (WIDTH, 42), (15, 15, 15), -1)
    for i, text in enumerate(panel_lines):
        cv2.putText(
            display,
            text,
            (7, 16 + i * 18),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.39 if i == 0 else 0.34,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )
    return display


def save_config(
    output_path: Path,
    polygons: Dict[str, np.ndarray],
    diagnostics: Dict[str, dict],
    center: Tuple[int, int],
    half_angle: float,
    inner_radius: int,
) -> None:
    """Save JSON compatible with load_road_polygons() in the camera script."""
    output_path.parent.mkdir(parents=True, exist_ok=True)

    if output_path.exists():
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        backup_path = output_path.with_name(
            f"{output_path.stem}_backup_{timestamp}{output_path.suffix}"
        )
        shutil.copy2(output_path, backup_path)
        print(f"Previous calibration backed up to: {backup_path}")

    data = {
        "auto_calibrated": True,
        "method": "Sobel-gradient Canny edges + probabilistic Hough direction clustering + radial polygons",
        "image_size": [WIDTH, HEIGHT],
        "junction_center": [int(center[0]), int(center[1])],
        "half_angle_deg": float(round(half_angle, 2)),
        "inner_radius_px": int(inner_radius),
        "road_diagnostics": diagnostics,
        "roads": {
            name: [[int(point[0]), int(point[1])] for point in polygon]
            for name, polygon in polygons.items()
        },
    }

    temp_path = output_path.with_suffix(output_path.suffix + ".tmp")
    with temp_path.open("w", encoding="utf-8") as file:
        json.dump(data, file, indent=4)
        file.write("\n")
    temp_path.replace(output_path)
    print(f"\nAutomatic road calibration saved: {output_path.resolve()}")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Automatically propose four road polygons using Sobel/Canny + Hough lines."
    )
    parser.add_argument(
        "--image",
        type=Path,
        default=None,
        help="Optional still image for offline testing; otherwise Picamera2 is used.",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=DEFAULT_OUTPUT,
        help=f"Output camera_config.json path (default: {DEFAULT_OUTPUT}).",
    )
    parser.add_argument(
        "--frames",
        type=int,
        default=DEFAULT_FRAMES,
        help=f"Number of camera frames in the median capture burst (default: {DEFAULT_FRAMES}).",
    )
    parser.add_argument(
        "--half-angle",
        type=float,
        default=DEFAULT_HALF_ANGLE,
        help=f"Initial half-angle of each proposed road region (default: {DEFAULT_HALF_ANGLE}).",
    )
    parser.add_argument(
        "--inner-radius",
        type=int,
        default=DEFAULT_INNER_RADIUS,
        help=f"Initial radius of the central junction exclusion (default: {DEFAULT_INNER_RADIUS}).",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.frames < 1:
        print("ERROR: --frames must be at least 1", file=sys.stderr)
        return 2

    PREVIEW_PATH.parent.mkdir(parents=True, exist_ok=True)
    EDGE_PATH.parent.mkdir(parents=True, exist_ok=True)

    half_angle = float(np.clip(args.half_angle, MIN_HALF_ANGLE, MAX_HALF_ANGLE))
    inner_radius = int(np.clip(args.inner_radius, MIN_INNER_RADIUS, MAX_INNER_RADIUS))
    center = (WIDTH // 2, HEIGHT // 2)
    show_lines = False

    if args.image is not None:
        source_frame = load_image(args.image)
        image_mode = True
        print(f"Using image: {args.image.resolve()}")
    else:
        source_frame = capture_camera_median(args.frames)
        image_mode = False

    edges, lines = detect_edges_and_lines(source_frame)
    cv2.imwrite(str(EDGE_PATH), edges)

    polygons, diagnostics = generate_road_polygons(
        lines, center, half_angle, inner_radius
    )

    state = {
        "frame": source_frame,
        "edges": edges,
        "lines": lines,
        "center": center,
        "half_angle": half_angle,
        "inner_radius": inner_radius,
        "polygons": polygons,
        "diagnostics": diagnostics,
        "show_lines": show_lines,
        "rerun": False,
    }

    def mouse_callback(event, x, y, _flags, _parameter):
        if event == cv2.EVENT_LBUTTONDOWN:
            state["center"] = (int(x), int(y))
            state["rerun"] = True

    cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(WINDOW_NAME, mouse_callback)

    print("\nReview the generated polygons before saving.")
    print("The polygons are proposals based on dominant line directions, not semantic road segmentation.")
    print("Click the junction centre if it is not at the image centre.")
    print("Press S to save, or Q to quit without saving.\n")

    try:
        while True:
            if state["rerun"]:
                state["polygons"], state["diagnostics"] = generate_road_polygons(
                    state["lines"],
                    state["center"],
                    state["half_angle"],
                    state["inner_radius"],
                )
                state["rerun"] = False

            preview = draw_preview(
                state["frame"],
                state["lines"],
                state["polygons"],
                state["diagnostics"],
                state["center"],
                state["half_angle"],
                state["inner_radius"],
                state["show_lines"],
            )
            cv2.imshow(WINDOW_NAME, preview)
            cv2.imwrite(str(PREVIEW_PATH), preview)

            key = cv2.waitKey(30) & 0xFF
            if key in (ord("q"), 27):
                print("Exited without saving. Existing calibration was not changed.")
                return 0

            if key in (ord("s"), ord("S")):
                save_config(
                    args.output,
                    state["polygons"],
                    state["diagnostics"],
                    state["center"],
                    state["half_angle"],
                    state["inner_radius"],
                )
                return 0

            if key in (ord("r"), ord("R")):
                if image_mode:
                    # The same still image is reprocessed; useful after parameter tuning.
                    print("Re-running edge and line detection on the supplied image.")
                else:
                    state["frame"] = capture_camera_median(args.frames)
                state["edges"], state["lines"] = detect_edges_and_lines(state["frame"])
                cv2.imwrite(str(EDGE_PATH), state["edges"])
                state["rerun"] = True

            elif key in (ord("h"), ord("H")):
                state["show_lines"] = not state["show_lines"]

            elif key == ord("["):
                state["half_angle"] = max(MIN_HALF_ANGLE, state["half_angle"] - 1.0)
                state["rerun"] = True

            elif key == ord("]"):
                state["half_angle"] = min(MAX_HALF_ANGLE, state["half_angle"] + 1.0)
                state["rerun"] = True

            elif key == ord("-"):
                state["inner_radius"] = max(MIN_INNER_RADIUS, state["inner_radius"] - 2)
                state["rerun"] = True

            elif key in (ord("="), ord("+")):
                state["inner_radius"] = min(MAX_INNER_RADIUS, state["inner_radius"] + 2)
                state["rerun"] = True

            elif key in (ord("c"), ord("C")):
                state["center"] = (WIDTH // 2, HEIGHT // 2)
                state["rerun"] = True

    finally:
        cv2.destroyAllWindows()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
