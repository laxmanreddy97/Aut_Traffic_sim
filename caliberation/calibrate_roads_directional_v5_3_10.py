#!/usr/bin/env python3
"""Directional road-corridor calibration for the V5.3.9 traffic pipeline.

Stores four FULL-ROAD corridor quadrilaterals in camera_config.json and a
per-approach inbound-side setting. The camera runtime derives the cyan inbound
half-lane masks from these corridors.

Controls:
  1..4          Select approach
  N             Select next approach
  L / R         Select driver's left/right inbound half for current approach
  [ / ]         Decrease/increase divider safety gap
  E             Draw/redraw current FULL corridor (click exactly four corners)
  C             Clear all four corridors in memory (does NOT delete the JSON)
  Left click    Add a corner while editing
  Right click/U Undo last temporary corner
  Enter         Accept the four-corner corridor
  Esc           Cancel current edit
  S             Save JSON (creates camera_config.json.bak when one exists)
  Q             Quit without saving unsaved changes

IMPORTANT:
- Draw the four OUTER road-edge corners of the complete two-way road corridor.
- Click points in boundary order (clockwise or counter-clockwise).
- The cyan overlay is the inbound lane used for occupancy, not the full road.
- "left" and "right" are from a driver's perspective travelling toward the junction.
- Stop the traffic runtime before running this calibration tool.
"""

import json
import shutil
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
from picamera2 import Picamera2

WIDTH = 640
HEIGHT = 480
CAMERA_FORMAT = "RGB888"
SCRIPT_DIR = Path(__file__).resolve().parent
OUTPUT_DIR = SCRIPT_DIR / "output_difference"
CONFIG_PATH = OUTPUT_DIR / "camera_config.json"
WINDOW_NAME = "Directional Road ROI Calibration"
ROAD_NAMES = ("approach_1", "approach_2", "approach_3", "approach_4")

CORRIDOR_COLORS = {
    "approach_1": (0, 210, 255),
    "approach_2": (255, 170, 0),
    "approach_3": (255, 0, 220),
    "approach_4": (0, 220, 0),
}
LANE_COLOR = (255, 255, 0)  # cyan in OpenCV BGR
EDIT_COLOR = (0, 0, 255)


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


def validate_quad(points, road_name):
    quad = np.asarray(points, dtype=np.float32).reshape(-1, 2)
    if quad.shape != (4, 2):
        return False, f"{road_name}: exactly four corners are required."
    if not np.isfinite(quad).all():
        return False, f"{road_name}: coordinates must be finite."
    if (quad[:, 0] < 0).any() or (quad[:, 0] >= WIDTH).any() or \
       (quad[:, 1] < 0).any() or (quad[:, 1] >= HEIGHT).any():
        return False, f"{road_name}: a corner is outside the {WIDTH}x{HEIGHT} frame."
    q_int = np.round(quad).astype(np.int32)
    if not cv2.isContourConvex(q_int):
        return False, f"{road_name}: corners must form a convex quadrilateral."
    area = abs(float(cv2.contourArea(quad)))
    if area < 300:
        return False, f"{road_name}: corridor area is too small ({area:.0f}px)."
    edge_lengths = np.linalg.norm(np.roll(quad, -1, axis=0) - quad, axis=1)
    pair_a = edge_lengths[0] + edge_lengths[2]
    pair_b = edge_lengths[1] + edge_lengths[3]
    if min(pair_a, pair_b) <= 1.0 or max(pair_a, pair_b) / min(pair_a, pair_b) < 1.10:
        return False, f"{road_name}: could not distinguish road ends from road sides."
    return True, ""


def simplify_legacy_corridor(points, road_name):
    """Try the least-area-loss 4-point subset for a legacy 5-point polygon.

    This is only a migration convenience. The resulting outline is displayed
    for visual inspection and can be redrawn with E before saving.
    """
    pts = np.asarray(points, dtype=np.float32).reshape(-1, 2)
    if len(pts) == 4:
        ok, reason = validate_quad(pts, road_name)
        if ok:
            return np.round(pts).astype(int).tolist(), None
        raise ValueError(reason)
    if len(pts) < 4:
        raise ValueError(f"{road_name}: fewer than four points in saved corridor.")

    import itertools
    original_area = abs(float(cv2.contourArea(pts)))
    candidates = []
    for indices in itertools.combinations(range(len(pts)), 4):
        quad = pts[list(indices)]
        ok, _ = validate_quad(quad, road_name)
        if not ok:
            continue
        area = abs(float(cv2.contourArea(quad)))
        ratio = area / max(original_area, 1.0)
        # Prefer a four-corner outline that retains as much of the prior
        # corridor as possible without expanding it beyond the old polygon.
        if 0.80 <= ratio <= 1.005:
            candidates.append((ratio, quad))
    if not candidates:
        raise ValueError(
            f"{road_name}: legacy {len(pts)}-point polygon cannot be safely "
            "converted to a quadrilateral. Press E and redraw its four road edges."
        )
    ratio, chosen = max(candidates, key=lambda item: item[0])
    return np.round(chosen).astype(int).tolist(), {
        "legacy_vertices": len(pts),
        "retained_area_ratio": ratio,
    }


def default_lane_settings():
    return {
        "enabled": True,
        "divider_gap_fraction": 0.03,
        "inbound_side_by_road": {name: "left" for name in ROAD_NAMES},
    }


def load_existing_config():
    """Load an existing config, or start an empty interactive calibration.

    Missing files are not errors here: this utility is specifically allowed to
    create the first camera_config.json after all four corridors are drawn.
    Existing extra metadata is retained on save.
    """
    default_metadata = {
        "camera_id": "junction_camera_01",
        "frame_width": WIDTH,
        "frame_height": HEIGHT,
        "coordinate_system": "pixel_xy_origin_top_left",
    }
    if not CONFIG_PATH.exists():
        print("[CONFIG] No camera_config.json found. Starting a NEW four-road calibration.")
        print("[CONFIG] The main traffic script will work after all four corridors are drawn and saved.")
        return default_metadata, {}, default_lane_settings(), {}

    try:
        data = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(
            f"Cannot read existing {CONFIG_PATH}: {exc}. "
            "Restore camera_config.json.bak or fix the JSON before calibrating."
        ) from exc
    if not isinstance(data, dict):
        raise ValueError("camera_config.json must contain a JSON object.")

    roads_raw = data.get("roads", {})
    if not isinstance(roads_raw, dict):
        raise ValueError("camera_config.json 'roads' must be an object.")
    polygons = {}
    migration = {}
    for name in ROAD_NAMES:
        if name not in roads_raw:
            continue
        try:
            poly, info = simplify_legacy_corridor(roads_raw[name], name)
            polygons[name] = poly
            if info:
                migration[name] = info
        except (TypeError, ValueError) as exc:
            migration[name] = {"error": str(exc), "needs_redraw": True}
            print(f"[CONFIG] {name} cannot be safely loaded: {exc}")

    saved = data.get("traffic_lane_roi", {})
    if not isinstance(saved, dict):
        saved = {}
    lane_settings = default_lane_settings()
    try:
        lane_settings["divider_gap_fraction"] = float(np.clip(
            saved.get("divider_gap_fraction", 0.03), 0.0, 0.20
        ))
    except (TypeError, ValueError):
        pass
    for name in ROAD_NAMES:
        saved_sides = saved.get("inbound_side_by_road", {})
        side = str(saved_sides.get(name, "left")).lower() if isinstance(saved_sides, dict) else "left"
        lane_settings["inbound_side_by_road"][name] = side if side in ("left", "right") else "left"

    if data.get("frame_width") not in (None, WIDTH) or data.get("frame_height") not in (None, HEIGHT):
        print("[WARN] Saved config resolution differs from this tool's 640x480 frame.")
    missing = [name for name in ROAD_NAMES if name not in polygons]
    if missing:
        print("[CONFIG] Corridors to draw: " + ", ".join(missing))
    return data, polygons, lane_settings, migration


def quad_from_corridor(polygon, road_name):
    quad = np.asarray(polygon, dtype=np.float32).reshape(4, 2)
    ok, reason = validate_quad(quad, road_name)
    if not ok:
        raise ValueError(reason)
    return quad


def derive_inbound_lane_polygons(corridor_polygons, settings):
    """Same four-corridor endpoint and driver's-left/right split as V5.3.9."""
    quads = {name: quad_from_corridor(corridor_polygons[name], name) for name in ROAD_NAMES}
    end_pairs = {}
    end_midpoints = {}
    for name, quad in quads.items():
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
        pts = np.stack([
            end_midpoints[name][choices[i]]
            for i, name in enumerate(ROAD_NAMES)
        ])
        center = pts.mean(axis=0)
        cost = float(np.mean(np.sum((pts - center) ** 2, axis=1)))
        if cost < best_cost:
            best_cost, best_choice = cost, choices

    lanes = {}
    diagnostics = {}
    gap = float(np.clip(settings["divider_gap_fraction"], 0.0, 0.20))
    side_map = settings["inbound_side_by_road"]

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

        side = side_map.get(name, "left")
        choose_a = score_a >= score_b if side == "left" else score_a < score_b
        if choose_a:
            inner_boundary, outer_boundary, selected_score = inner_a, outer_a, score_a
        else:
            inner_boundary, outer_boundary, selected_score = inner_b, outer_b, score_b

        inner_divider = inner_mid + gap * (inner_boundary - inner_mid)
        outer_divider = outer_mid + gap * (outer_boundary - outer_mid)
        lane = np.round(np.stack([
            inner_divider, inner_boundary, outer_boundary, outer_divider
        ])).astype(np.int32)

        full_area = abs(float(cv2.contourArea(quad)))
        lane_area = abs(float(cv2.contourArea(lane.astype(np.float32))))
        area_ratio = lane_area / max(full_area, 1.0)
        if not 0.30 <= area_ratio <= 0.70 or not cv2.isContourConvex(lane):
            raise ValueError(
                f"{name}: derived lane geometry failed validation (area={area_ratio:.2f})."
            )
        lanes[name] = lane
        diagnostics[name] = {
            "side": side,
            "area_ratio": area_ratio,
            "left_score": score_a,
            "right_score": score_b,
        }
    return lanes, diagnostics


def save_config(original, polygons, lane_settings):
    if set(polygons) != set(ROAD_NAMES):
        missing = [n for n in ROAD_NAMES if n not in polygons]
        raise ValueError("Cannot save; missing corridors: " + ", ".join(missing))

    payload = dict(original)
    payload["camera_id"] = payload.get("camera_id", "junction_camera_01")
    payload["frame_width"] = WIDTH
    payload["frame_height"] = HEIGHT
    payload["coordinate_system"] = "pixel_xy_origin_top_left"
    payload["updated_at"] = datetime.now().isoformat(timespec="seconds")
    payload["camera_roi_updated_at"] = payload["updated_at"]
    payload["roads"] = {
        name: [[int(x), int(y)] for x, y in polygons[name]]
        for name in ROAD_NAMES
    }
    payload["traffic_lane_roi"] = {
        "enabled": bool(lane_settings["enabled"]),
        "divider_gap_fraction": float(np.clip(lane_settings["divider_gap_fraction"], 0.0, 0.20)),
        "inbound_side_by_road": {
            name: lane_settings["inbound_side_by_road"][name]
            for name in ROAD_NAMES
        },
        "side_reference": (
            "left/right from the perspective of a driver travelling from the "
            "outer end toward the central junction"
        ),
    }
 
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    temp_path = CONFIG_PATH.with_name(CONFIG_PATH.stem + ".tmp" + CONFIG_PATH.suffix)
    backup_path = CONFIG_PATH.with_suffix(CONFIG_PATH.suffix + ".bak")
    if CONFIG_PATH.exists():
        shutil.copy2(CONFIG_PATH, backup_path)
    temp_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    temp_path.replace(CONFIG_PATH)
    print(f"[SAVE] Updated configuration: {CONFIG_PATH.resolve()}")
    if backup_path.exists():
        print(f"[SAVE] Previous configuration backup: {backup_path.resolve()}")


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
        center = np.mean(poly, axis=0).astype(int)
        cv2.putText(display, name, (int(center[0]) - 25, int(center[1])),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.38, color, 1, cv2.LINE_AA)

    display = cv2.addWeighted(display, 0.88, overlay, 0.12, 0)

    for name, lane in lanes.items():
        tint = display.copy()
        cv2.fillPoly(tint, [lane], LANE_COLOR)
        display = cv2.addWeighted(display, 0.72, tint, 0.28, 0)
        thickness = 3 if name == ROAD_NAMES[selected] else 2
        cv2.polylines(display, [lane], True, LANE_COLOR, thickness, cv2.LINE_AA)

    if edit_points:
        pts = np.asarray(edit_points, dtype=np.int32)
        for i, point in enumerate(edit_points):
            cv2.circle(display, tuple(point), 5, EDIT_COLOR, -1, cv2.LINE_AA)
            cv2.putText(display, str(i + 1), (point[0] + 5, point[1] - 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, EDIT_COLOR, 1, cv2.LINE_AA)
        if len(pts) >= 2:
            cv2.polylines(display, [pts], False, EDIT_COLOR, 2, cv2.LINE_AA)

    road = ROAD_NAMES[selected]
    side = lane_settings["inbound_side_by_road"][road]
    missing = [name for name in ROAD_NAMES if name not in polygons]
    missing_text = "MISSING: " + (", ".join(missing) if missing else "none")
    lines = [
        f"Selected: {road} | inbound={side.upper()} | gap={lane_settings['divider_gap_fraction']:.3f}",
        "COLOURED outline=full corridor | CYAN=occupancy lane",
        "1-4 select | L/R side | E redraw | C clear ALL (memory only) | S save",
        missing_text,
        message[:75],
    ]
    y = 18
    for line in lines:
        cv2.putText(display, line, (8, y), cv2.FONT_HERSHEY_SIMPLEX,
                    0.38, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(display, line, (8, y), cv2.FONT_HERSHEY_SIMPLEX,
                    0.38, (255, 255, 255), 1, cv2.LINE_AA)
        y += 18
    return display


def main():
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    original, polygons, lane_settings, migration = load_existing_config()
    if migration:
        print("[MIGRATION] Existing corridor conversion / validation:")
        for road, info in migration.items():
            if info.get("needs_redraw"):
                print(f"  {road}: REDRAW REQUIRED - {info['error']}")
            else:
                print(f"  {road}: {info['legacy_vertices']} -> 4 corners; "
                      f"retained corridor area={info['retained_area_ratio'] * 100:.1f}%")
        print("[MIGRATION] Inspect the preview; press E to redraw any questionable corridor.")

    if len(polygons) == len(ROAD_NAMES):
        try:
            lanes, lane_diag = derive_inbound_lane_polygons(polygons, lane_settings)
            for road in ROAD_NAMES:
                print(f"[ROI] {road}: inbound={lane_diag[road]['side']}, "
                      f"lane={lane_diag[road]['area_ratio'] * 100:.1f}% of corridor")
        except ValueError as exc:
            print(f"[ROI] Existing lane split is invalid and needs review: {exc}")
            lanes = {}
    else:
        lanes = {}
        print("[SETUP] Draw the missing full-road corridors in the live camera preview.")

    selected = next((i for i, name in enumerate(ROAD_NAMES) if name not in polygons), 0)
    editing = False
    edit_points = []
    message = "Select each approach, press E, click four OUTER road corners, Enter; then S to save."
    camera = Picamera2()
    started = False

    def mouse_callback(event, x, y, flags, userdata):
        nonlocal message
        if not editing:
            return
        if event == cv2.EVENT_LBUTTONDOWN and 0 <= x < WIDTH and 0 <= y < HEIGHT:
            if len(edit_points) < 4:
                edit_points.append([int(x), int(y)])
                message = f"Added corner {len(edit_points)}/4."
            else:
                message = "Already have four corners; press Enter or undo a point."
        elif event == cv2.EVENT_RBUTTONDOWN and edit_points:
            edit_points.pop()
            message = f"Removed last temporary corner; {len(edit_points)}/4 remain."

    try:
        config = camera.create_preview_configuration(
            main={"size": (WIDTH, HEIGHT), "format": CAMERA_FORMAT}
        )
        camera.configure(config)
        camera.start()
        started = True
        time.sleep(1)
        cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_AUTOSIZE)
        cv2.setMouseCallback(WINDOW_NAME, mouse_callback)

        print("\nV5.3.10 directional ROI calibration")
        print(f"Config target: {CONFIG_PATH.resolve()}")
        print("This tool can create camera_config.json if it does not exist.")
        print("Do NOT run the traffic runtime at the same time as this calibration tool.")
        print("Press C to clear current polygons in memory, then redraw all four if needed.")

        while True:
            frame = camera_frame(camera)
            if len(polygons) == len(ROAD_NAMES):
                try:
                    lanes, _ = derive_inbound_lane_polygons(polygons, lane_settings)
                except ValueError as exc:
                    lanes = {}
                    message = f"LANE DERIVATION ERROR: {exc}"
            else:
                lanes = {}

            display = draw_preview(
                frame, polygons, lanes, lane_settings, selected, edit_points, message
            )
            cv2.imshow(WINDOW_NAME, display)
            key = cv2.waitKey(1) & 0xFF

            if key in (ord("q"), 27):
                if editing:
                    editing = False
                    edit_points.clear()
                    message = "Edit cancelled; unsaved corridor retained."
                else:
                    print("Calibration closed. Unsaved changes were not written.")
                    break

            elif key in (ord("1"), ord("2"), ord("3"), ord("4")):
                if editing:
                    message = "Finish or cancel the current edit before changing approaches."
                else:
                    selected = int(chr(key)) - 1
                    message = f"Selected {ROAD_NAMES[selected]}."

            elif key in (ord("n"), ord("N")):
                if not editing:
                    selected = (selected + 1) % 4
                    message = f"Selected {ROAD_NAMES[selected]}."

            elif key in (ord("l"), ord("L"), ord("r"), ord("R")):
                side = "left" if key in (ord("l"), ord("L")) else "right"
                lane_settings["inbound_side_by_road"][ROAD_NAMES[selected]] = side
                message = f"{ROAD_NAMES[selected]} inbound half set to driver's {side.upper()}."

            elif key == ord("["):
                lane_settings["divider_gap_fraction"] = max(
                    0.0, lane_settings["divider_gap_fraction"] - 0.005
                )
                message = f"Divider gap: {lane_settings['divider_gap_fraction']:.3f}"

            elif key == ord("]"):
                lane_settings["divider_gap_fraction"] = min(
                    0.20, lane_settings["divider_gap_fraction"] + 0.005
                )
                message = f"Divider gap: {lane_settings['divider_gap_fraction']:.3f}"

            elif key in (ord("c"), ord("C")):
                if editing:
                    message = "Finish or cancel the current edit before clearing corridors."
                else:
                    polygons.clear()
                    lanes = {}
                    selected = 0
                    message = "All four corridors cleared IN MEMORY only. Redraw approaches 1-4; JSON is untouched until S."
                    print("[RESET] Cleared all four corridors in memory. Existing camera_config.json is untouched until S is pressed.")

            elif key in (ord("e"), ord("E")):
                if not editing:
                    editing = True
                    edit_points = []
                    message = f"Drawing {ROAD_NAMES[selected]}: click four OUTER road-edge corners."
                else:
                    message = "Already editing; click corners and press Enter."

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
                polygons[ROAD_NAMES[selected]] = [p[:] for p in edit_points]
                edit_points = []
                editing = False
                if len(polygons) == len(ROAD_NAMES):
                    try:
                        lanes, lane_diag = derive_inbound_lane_polygons(polygons, lane_settings)
                        message = f"Accepted {ROAD_NAMES[selected]}; all four corridors valid. Check cyan lanes and press S."
                    except ValueError as exc:
                        lanes = {}
                        message = f"Corridor accepted but lane split needs correction: {exc}"
                else:
                    remaining = [name for name in ROAD_NAMES if name not in polygons]
                    message = f"Accepted {ROAD_NAMES[selected]}. Still need: {', '.join(remaining)}."
                    selected = next(i for i, name in enumerate(ROAD_NAMES) if name not in polygons)

            elif key in (ord("s"), ord("S")):
                if editing:
                    message = "Finish editing before saving."
                    continue
                try:
                    if set(polygons) != set(ROAD_NAMES):
                        missing = [name for name in ROAD_NAMES if name not in polygons]
                        raise ValueError("Cannot save yet; missing corridors: " + ", ".join(missing))
                    for road in ROAD_NAMES:
                        ok, reason = validate_quad(polygons[road], road)
                        if not ok:
                            raise ValueError(reason)
                    derive_inbound_lane_polygons(polygons, lane_settings)
                    save_config(original, polygons, lane_settings)
                    original = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
                    message = "Saved directional ROI config. Previous JSON backed up if it existed."
                except (ValueError, OSError) as exc:
                    message = f"Save rejected: {exc}"
                    print(f"[SAVE] {exc}")

    except KeyboardInterrupt:
        print("\nCalibration interrupted.")
    finally:
        if started:
            camera.stop()
            camera.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
