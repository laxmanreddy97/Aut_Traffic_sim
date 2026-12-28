#!/usr/bin/env python3
"""Fresh, standalone four-road ROI calibration for the Raspberry Pi traffic demo.

This tool ALWAYS starts with empty ROI geometry. It NEVER reads, migrates,
imports, or reuses an existing camera_config.json. If a config already exists,
it is copied to camera_config.json.bak immediately before the fresh config is
atomically written.

The saved JSON contains:
- four full-road corridor quadrilaterals under `roads`
- per-approach inbound-side selection under `traffic_lane_roi`

The traffic runtime derives inbound-lane masks from these corridors and performs
its own initial background-reference baking after this tool has saved the JSON.

Controls:
  1..4          Select approach
  N             Select next approach
  E             Draw/redraw selected full-road corridor
  Left click    Add one corner while drawing (click four outer road corners)
  Right click/U Undo last temporary corner
  Enter         Accept four-corner polygon
  L / R         Select driver's left/right inbound half
  [ / ]         Decrease/increase divider safety gap
  C             Clear all four polygons in memory (always starts clear anyway)
  S             Save a brand-new camera_config.json
  Q / Esc       Quit without saving unsaved changes

Run from the V5 project folder, or pass --output-dir /path/to/output_difference.
"""

from __future__ import annotations

import argparse
import json
import shutil
import sys
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Tuple

import cv2
import numpy as np
from picamera2 import Picamera2

WIDTH = 640
HEIGHT = 480
CAMERA_FORMAT = "RGB888"
SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_OUTPUT_DIR = SCRIPT_DIR / "output_difference"
OUTPUT_DIR = DEFAULT_OUTPUT_DIR
CONFIG_PATH = OUTPUT_DIR / "camera_config.json"
WINDOW_NAME = "Fresh Four-Road ROI Calibration"
ROAD_NAMES = ("approach_1", "approach_2", "approach_3", "approach_4")

CORRIDOR_COLORS = {
    "approach_1": (0, 210, 255),
    "approach_2": (255, 170, 0),
    "approach_3": (255, 0, 220),
    "approach_4": (0, 220, 0),
}
LANE_COLOR = (255, 255, 0)  # cyan in OpenCV BGR
EDIT_COLOR = (0, 0, 255)
WARNING_COLOR = (0, 180, 255)


def configure_paths(output_dir: Path | str | None = None,
                    config_path: Path | str | None = None) -> None:
    """Set absolute output paths; never infer paths from the shell CWD."""
    global OUTPUT_DIR, CONFIG_PATH
    if config_path is not None:
        CONFIG_PATH = Path(config_path).expanduser().resolve()
        OUTPUT_DIR = CONFIG_PATH.parent
    else:
        OUTPUT_DIR = Path(output_dir or DEFAULT_OUTPUT_DIR).expanduser().resolve()
        CONFIG_PATH = OUTPUT_DIR / "camera_config.json"


def camera_frame(camera: Picamera2) -> np.ndarray:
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


def default_lane_settings() -> dict:
    return {
        "enabled": True,
        "divider_gap_fraction": 0.03,
        "inbound_side_by_road": {name: "left" for name in ROAD_NAMES},
    }


def validate_quad(points, road_name: str) -> Tuple[bool, str]:
    quad = np.asarray(points, dtype=np.float32).reshape(-1, 2)
    if quad.shape != (4, 2):
        return False, f"{road_name}: exactly four corners are required."
    if not np.isfinite(quad).all():
        return False, f"{road_name}: coordinates must be finite."
    if ((quad[:, 0] < 0).any() or (quad[:, 0] >= WIDTH).any()
            or (quad[:, 1] < 0).any() or (quad[:, 1] >= HEIGHT).any()):
        return False, f"{road_name}: a corner is outside the {WIDTH}x{HEIGHT} frame."

    q_int = np.round(quad).astype(np.int32)
    if not cv2.isContourConvex(q_int):
        return False, f"{road_name}: corners must form a convex quadrilateral."
    area = abs(float(cv2.contourArea(quad)))
    if area < 300:
        return False, f"{road_name}: corridor area is too small ({area:.0f}px)."

    edge_lengths = np.linalg.norm(np.roll(quad, -1, axis=0) - quad, axis=1)
    pair_a = float(edge_lengths[0] + edge_lengths[2])
    pair_b = float(edge_lengths[1] + edge_lengths[3])
    if min(pair_a, pair_b) <= 1.0 or max(pair_a, pair_b) / min(pair_a, pair_b) < 1.10:
        return False, f"{road_name}: could not distinguish road ends from road sides."
    return True, ""


def derive_inbound_lane_polygons(corridor_polygons: Dict[str, list], settings: dict):
    """Split each road corridor into the driver's configured inbound half."""
    if set(corridor_polygons) != set(ROAD_NAMES):
        missing = [name for name in ROAD_NAMES if name not in corridor_polygons]
        raise ValueError("Missing road corridors: " + ", ".join(missing))

    quads = {}
    end_pairs = {}
    end_midpoints = {}
    for name in ROAD_NAMES:
        quad = np.asarray(corridor_polygons[name], dtype=np.float32).reshape(4, 2)
        ok, reason = validate_quad(quad, name)
        if not ok:
            raise ValueError(reason)
        quads[name] = quad
        edge_lengths = np.linalg.norm(np.roll(quad, -1, axis=0) - quad, axis=1)
        pair_a = float(edge_lengths[0] + edge_lengths[2])
        pair_b = float(edge_lengths[1] + edge_lengths[3])
        if abs(pair_a - pair_b) < 1e-4:
            raise ValueError(f"{name}: cannot distinguish road-width ends from road-length sides.")
        short_edge = 0 if pair_a < pair_b else 1
        opposite_edge = (short_edge + 2) % 4
        end_pairs[name] = (short_edge, opposite_edge)
        end_midpoints[name] = (
            (quad[short_edge] + quad[(short_edge + 1) % 4]) / 2.0,
            (quad[opposite_edge] + quad[(opposite_edge + 1) % 4]) / 2.0,
        )

    import itertools
    best_choice = None
    best_cost = float("inf")
    for choices in itertools.product((0, 1), repeat=4):
        points = np.stack([end_midpoints[name][choices[i]]
                           for i, name in enumerate(ROAD_NAMES)])
        centre = points.mean(axis=0)
        cost = float(np.mean(np.sum((points - centre) ** 2, axis=1)))
        if cost < best_cost:
            best_cost, best_choice = cost, choices

    gap = float(np.clip(settings["divider_gap_fraction"], 0.0, 0.20))
    side_map = settings["inbound_side_by_road"]
    lanes, diagnostics = {}, {}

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
            raise ValueError(f"{name}: road direction is too short.")
        left_normal = np.asarray([travel[1], -travel[0]], dtype=np.float32) / travel_norm

        inner_a = quad[(inner_edge + 1) % 4]
        outer_a = quad[(inner_edge + 2) % 4]
        inner_b = quad[inner_edge]
        outer_b = quad[(inner_edge + 3) % 4]
        midline_mid = (inner_mid + outer_mid) / 2.0
        score_a = float(np.dot((inner_a + outer_a) / 2.0 - midline_mid, left_normal))
        score_b = float(np.dot((inner_b + outer_b) / 2.0 - midline_mid, left_normal))

        side = str(side_map.get(name, "left")).lower()
        if side not in ("left", "right"):
            raise ValueError(f"{name}: inbound side must be 'left' or 'right'.")
        choose_a = score_a >= score_b if side == "left" else score_a < score_b
        if choose_a:
            inner_boundary, outer_boundary = inner_a, outer_a
        else:
            inner_boundary, outer_boundary = inner_b, outer_b

        inner_divider = inner_mid + gap * (inner_boundary - inner_mid)
        outer_divider = outer_mid + gap * (outer_boundary - outer_mid)
        lane = np.round(np.stack([
            inner_divider, inner_boundary, outer_boundary, outer_divider
        ])).astype(np.int32)

        corridor_area = abs(float(cv2.contourArea(quad)))
        lane_area = abs(float(cv2.contourArea(lane.astype(np.float32))))
        area_ratio = lane_area / max(corridor_area, 1.0)
        if not 0.30 <= area_ratio <= 0.70 or not cv2.isContourConvex(lane):
            raise ValueError(f"{name}: derived lane geometry failed validation (area={area_ratio:.2f}).")
        lanes[name] = lane.tolist()
        diagnostics[name] = {"side": side, "area_ratio": area_ratio,
                             "left_score": score_a, "right_score": score_b}
    return lanes, diagnostics


def build_fresh_config(polygons: Dict[str, list], lane_settings: dict) -> dict:
    """Build a new config payload. Does not read or merge any old JSON."""
    if set(polygons) != set(ROAD_NAMES):
        missing = [name for name in ROAD_NAMES if name not in polygons]
        raise ValueError("Cannot save; missing corridors: " + ", ".join(missing))

    for name in ROAD_NAMES:
        ok, reason = validate_quad(polygons[name], name)
        if not ok:
            raise ValueError(reason)
    # Validate that all four inbound polygons can actually be derived.
    derive_inbound_lane_polygons(polygons, lane_settings)

    now = datetime.now().isoformat(timespec="seconds")
    return {
        "config_schema": "directional_roi_v1",
        "camera_id": "junction_camera_01",
        "frame_width": WIDTH,
        "frame_height": HEIGHT,
        "coordinate_system": "pixel_xy_origin_top_left",
        "created_at": now,
        "updated_at": now,
        "camera_roi_updated_at": now,
        "roads": {
            name: [[int(x), int(y)] for x, y in polygons[name]]
            for name in ROAD_NAMES
        },
        "traffic_lane_roi": {
            "enabled": bool(lane_settings["enabled"]),
            "divider_gap_fraction": float(np.clip(lane_settings["divider_gap_fraction"], 0.0, 0.20)),
            "inbound_side_by_road": {
                name: str(lane_settings["inbound_side_by_road"][name]).lower()
                for name in ROAD_NAMES
            },
            "side_reference": (
                "left/right from the perspective of a driver travelling from the "
                "outer end toward the central junction"
            ),
        },
    }


def save_fresh_config(polygons: Dict[str, list], lane_settings: dict,
                      config_path: Path | str | None = None) -> Path:
    """Atomically write a brand-new config; backup an existing file without reading it."""
    target = Path(config_path or CONFIG_PATH).expanduser().resolve()
    payload = build_fresh_config(polygons, lane_settings)
    target.parent.mkdir(parents=True, exist_ok=True)

    backup_path = target.with_suffix(target.suffix + ".bak")
    if target.exists():
        shutil.copy2(target, backup_path)
        print(f"[BACKUP] Existing config copied without reading: {backup_path}")

    temp_path = target.with_name(target.name + ".tmp")
    temp_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    temp_path.replace(target)
    print(f"[SAVE] Fresh configuration written: {target}")
    return target


def draw_preview(frame, polygons, lanes, lane_settings, selected, edit_points, message):
    display = frame.copy()
    overlay = display.copy()
    for name in ROAD_NAMES:
        if name not in polygons:
            continue
        poly = np.asarray(polygons[name], dtype=np.int32)
        color = CORRIDOR_COLORS[name]
        cv2.fillPoly(overlay, [poly], color)
        cv2.polylines(display, [poly], True, color, 2, cv2.LINE_AA)
        centre = np.mean(poly, axis=0).astype(int)
        cv2.putText(display, name, (int(centre[0]) - 30, int(centre[1])),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.38, color, 1, cv2.LINE_AA)
    display = cv2.addWeighted(display, 0.88, overlay, 0.12, 0)

    for name, lane in lanes.items():
        lane_np = np.asarray(lane, dtype=np.int32)
        tint = display.copy()
        cv2.fillPoly(tint, [lane_np], LANE_COLOR)
        display = cv2.addWeighted(display, 0.70, tint, 0.30, 0)
        cv2.polylines(display, [lane_np], True, LANE_COLOR,
                      3 if name == ROAD_NAMES[selected] else 2, cv2.LINE_AA)

    if edit_points:
        points = np.asarray(edit_points, dtype=np.int32)
        for index, point in enumerate(edit_points):
            cv2.circle(display, tuple(point), 5, EDIT_COLOR, -1, cv2.LINE_AA)
            cv2.putText(display, str(index + 1), (point[0] + 5, point[1] - 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, EDIT_COLOR, 1, cv2.LINE_AA)
        if len(points) >= 2:
            cv2.polylines(display, [points], False, EDIT_COLOR, 2, cv2.LINE_AA)

    selected_road = ROAD_NAMES[selected]
    side = lane_settings["inbound_side_by_road"][selected_road]
    missing = [name for name in ROAD_NAMES if name not in polygons]
    lines = [
        f"FRESH SETUP | selected={selected_road} | inbound={side.upper()} | gap={lane_settings['divider_gap_fraction']:.3f}",
        "COLOURED outline=full 2-way corridor | CYAN=inbound occupancy lane",
        "1-4 select | E draw 4 corners | L/R inbound side | [/] divider gap | Enter accept",
        "S save fresh JSON | C clear all in memory | Q quit without saving",
        "MISSING: " + (", ".join(missing) if missing else "none - all 4 corridors defined"),
        message[:90],
    ]
    y = 18
    for line in lines:
        cv2.putText(display, line, (8, y), cv2.FONT_HERSHEY_SIMPLEX,
                    0.36, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(display, line, (8, y), cv2.FONT_HERSHEY_SIMPLEX,
                    0.36, (255, 255, 255), 1, cv2.LINE_AA)
        y += 17
    return display


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description="Create a fresh four-road camera_config.json")
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT_DIR,
                        help="Output directory (default: <script-dir>/output_difference)")
    parser.add_argument("--config", type=Path, default=None,
                        help="Explicit camera_config.json destination; overrides --output-dir")
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    configure_paths(args.output_dir, args.config)

    # Crucially, no call to json.load/read_text is made for the existing config.
    # The calibration starts from scratch every time this utility is launched.
    polygons: Dict[str, list] = {}
    lane_settings = default_lane_settings()
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    print("\nFRESH FOUR-ROAD ROI CALIBRATION")
    print(f"[PATH] Script directory: {SCRIPT_DIR}")
    print(f"[PATH] Output directory: {OUTPUT_DIR}")
    print(f"[PATH] New config target: {CONFIG_PATH}")
    if CONFIG_PATH.exists():
        print("[CONFIG] Existing camera_config.json detected but NOT loaded.")
        print("[CONFIG] It will be backed up as camera_config.json.bak only when S is pressed.")
    else:
        print("[CONFIG] No existing config. A new camera_config.json will be created on save.")
    print("[SETUP] All four ROIs start empty. No migrated or previously saved polygons are reused.")
    print("[SETUP] Draw each full two-way road corridor; select its inbound side separately.")

    selected = 0
    editing = False
    edit_points: List[List[int]] = []
    message = "Press E, click four OUTER road-edge corners clockwise, then Enter. Repeat for all roads."
    camera = Picamera2()
    camera_started = False

    def mouse_callback(event, x, y, flags, userdata):
        nonlocal message
        if not editing:
            return
        if event == cv2.EVENT_LBUTTONDOWN and 0 <= x < WIDTH and 0 <= y < HEIGHT:
            if len(edit_points) < 4:
                edit_points.append([int(x), int(y)])
                message = f"Added corner {len(edit_points)}/4."
            else:
                message = "Four corners already entered; press Enter or undo a point."
        elif event == cv2.EVENT_RBUTTONDOWN and edit_points:
            edit_points.pop()
            message = f"Removed last temporary corner; {len(edit_points)}/4 remain."

    try:
        camera_config = camera.create_preview_configuration(
            main={"size": (WIDTH, HEIGHT), "format": CAMERA_FORMAT}
        )
        camera.configure(camera_config)
        camera.start()
        camera_started = True
        cv2.waitKey(300)
        time.sleep(0.5)
        cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_AUTOSIZE)
        cv2.setMouseCallback(WINDOW_NAME, mouse_callback)

        while True:
            frame = camera_frame(camera)
            lanes = {}
            lane_error = None
            if len(polygons) == len(ROAD_NAMES):
                try:
                    lanes, _ = derive_inbound_lane_polygons(polygons, lane_settings)
                except ValueError as exc:
                    lane_error = str(exc)
            if lane_error:
                message = "LANE SPLIT ERROR: " + lane_error

            display = draw_preview(frame, polygons, lanes, lane_settings,
                                   selected, edit_points, message)
            cv2.imshow(WINDOW_NAME, display)
            key = cv2.waitKey(1) & 0xFF

            if key == 27 and editing:
                editing = False
                edit_points.clear()
                message = "Current drawing cancelled; no saved config changed."
            elif key in (ord("q"), ord("Q"), 27):
                print("[EXIT] Closed without saving. camera_config.json was not modified.")
                break
            elif key in (ord("1"), ord("2"), ord("3"), ord("4")) and not editing:
                selected = int(chr(key)) - 1
                message = f"Selected {ROAD_NAMES[selected]}."
            elif key in (ord("n"), ord("N")) and not editing:
                selected = (selected + 1) % 4
                message = f"Selected {ROAD_NAMES[selected]}."
            elif key in (ord("e"), ord("E")):
                if editing:
                    message = "Already drawing; finish with Enter or cancel with Esc."
                else:
                    editing = True
                    edit_points = []
                    message = f"Drawing {ROAD_NAMES[selected]}: click exactly four outer road-edge corners."
            elif key in (ord("l"), ord("L"), ord("r"), ord("R")) and not editing:
                side = "left" if key in (ord("l"), ord("L")) else "right"
                lane_settings["inbound_side_by_road"][ROAD_NAMES[selected]] = side
                message = f"{ROAD_NAMES[selected]} inbound side set to driver's {side.upper()}."
            elif key == ord("[") and not editing:
                lane_settings["divider_gap_fraction"] = max(
                    0.0, lane_settings["divider_gap_fraction"] - 0.005
                )
                message = f"Divider gap: {lane_settings['divider_gap_fraction']:.3f}"
            elif key == ord("]") and not editing:
                lane_settings["divider_gap_fraction"] = min(
                    0.20, lane_settings["divider_gap_fraction"] + 0.005
                )
                message = f"Divider gap: {lane_settings['divider_gap_fraction']:.3f}"
            elif key in (ord("c"), ord("C")) and not editing:
                polygons.clear()
                selected = 0
                message = "All four corridors cleared in memory. Draw all four again; JSON is unchanged until S."
            elif key in (ord("u"), ord("U")) and editing and edit_points:
                edit_points.pop()
                message = f"Removed last temporary corner; {len(edit_points)}/4 remain."
            elif key in (10, 13) and editing:
                if len(edit_points) != 4:
                    message = f"Need exactly four corners; currently {len(edit_points)}."
                    continue
                ok, reason = validate_quad(edit_points, ROAD_NAMES[selected])
                if not ok:
                    message = reason
                    continue
                polygons[ROAD_NAMES[selected]] = [point[:] for point in edit_points]
                editing = False
                edit_points = []
                if len(polygons) == len(ROAD_NAMES):
                    try:
                        lanes, diagnostics = derive_inbound_lane_polygons(polygons, lane_settings)
                        lane_summary = ", ".join(
                            f"{road}={diagnostics[road]['area_ratio'] * 100:.0f}%"
                            for road in ROAD_NAMES
                        )
                        message = "All corridors accepted; inbound lanes valid: " + lane_summary + ". Press S to save."
                    except ValueError as exc:
                        message = "Corridors accepted, but lane split needs review: " + str(exc)
                else:
                    missing = [road for road in ROAD_NAMES if road not in polygons]
                    message = f"Accepted {ROAD_NAMES[selected]}. Still needed: {', '.join(missing)}."
                    selected = next(i for i, road in enumerate(ROAD_NAMES) if road not in polygons)
            elif key in (ord("s"), ord("S")):
                if editing:
                    message = "Finish/cancel the active drawing before saving."
                    continue
                try:
                    target = save_fresh_config(polygons, lane_settings)
                    message = f"Fresh directional ROI config saved: {target.name}."
                except (ValueError, OSError) as exc:
                    message = f"SAVE REJECTED: {exc}"
                    print(f"[SAVE] {exc}")

    except KeyboardInterrupt:
        print("\n[EXIT] Calibration interrupted; no new config was saved unless S had already been pressed.")
    finally:
        if camera_started:
            camera.stop()
            camera.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
