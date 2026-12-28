#!/usr/bin/env python3
"""Interactive road-polygon calibration for the Raspberry Pi traffic system.

Controls:
  Left click       : add a corner
  Right click / U  : undo last corner
  Enter            : finish the current polygon
  R                 : clear current unsaved polygon points
  N                 : move to the next approach
  S                 : save road polygons (only when all four are configured)
  Q / Esc           : quit without saving unsaved edits

Background learning is performed automatically by the traffic camera runtime:
  python3 camera_difference_quadrants_adaptive.py
  It periodically collects ROI samples and refreshes references in the background.
  Press B in the camera window to start/stop a manual refresh early.

This calibration tool only edits camera_config.json. It does not switch
traffic LEDs or create signal-state-specific reference images.
"""

import json
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
from picamera2 import Picamera2

WIDTH = 640
HEIGHT = 480
CAMERA_FORMAT = "RGB888"
OUTPUT_DIR = Path("output_difference")
CONFIG_PATH = OUTPUT_DIR / "camera_config.json"
WINDOW_NAME = "Road Polygon Calibration"

ROAD_NAMES = ["approach_1", "approach_2", "approach_3", "approach_4"]
COLORS = [(0, 220, 0), (255, 180, 0), (0, 180, 255), (255, 0, 180)]

def camera_frame(camera):
    """Capture and normalize a frame to the pipeline's WxH, 3-channel convention."""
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



def point_in_bounds(point):
    x, y = point
    return 0 <= x < WIDTH and 0 <= y < HEIGHT


def polygon_is_valid(points):
    if len(points) < 3:
        return False, "A polygon needs at least 3 corners."
    if abs(cv2.contourArea(np.asarray(points, dtype=np.int32))) < 25:
        return False, "Polygon area is too small; click around the road boundary."
    return True, ""


def load_existing_config():
    """Load prior polygons so they can be reviewed or redrawn."""
    if not CONFIG_PATH.exists():
        return {}
    try:
        data = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
        loaded = {}
        for name in ROAD_NAMES:
            raw = data.get("roads", {}).get(name)
            if not isinstance(raw, list) or len(raw) < 3:
                continue
            pts = []
            for p in raw:
                if (
                    isinstance(p, (list, tuple))
                    and len(p) == 2
                    and all(isinstance(v, (int, float)) for v in p)
                ):
                    pt = [int(p[0]), int(p[1])]
                    if point_in_bounds(pt):
                        pts.append(pt)
            if len(pts) >= 3:
                loaded[name] = pts
        if (
            data.get("frame_width") != WIDTH
            or data.get("frame_height") != HEIGHT
        ):
            print("Warning: saved frame dimensions differ from this tool's dimensions.")
        print(f"Loaded {len(loaded)} existing polygons from {CONFIG_PATH}")
        return loaded
    except (OSError, json.JSONDecodeError, TypeError, ValueError) as exc:
        print(f"Could not load existing config ({exc}); starting fresh.")
        return {}


def save_config(polygons):
    missing = [name for name in ROAD_NAMES if name not in polygons]
    if missing:
        raise ValueError("Cannot save yet. Missing: " + ", ".join(missing))
    payload = {
        "camera_id": "junction_camera_01",
        "frame_width": WIDTH,
        "frame_height": HEIGHT,
        "coordinate_system": "pixel_xy_origin_top_left",
        "updated_at": datetime.now().isoformat(timespec="seconds"),
        "roads": {
            name: [[int(x), int(y)] for x, y in polygons[name]]
            for name in ROAD_NAMES
        },
    }
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    tmp = CONFIG_PATH.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    tmp.replace(CONFIG_PATH)
    print(f"Saved road polygons to: {CONFIG_PATH.resolve()}")


def draw_interface(frame, polygons, current_index, points, message):
    """Draw calibration geometry only; do not cover the camera view with UI."""
    display = frame.copy()

    # Previously configured road polygons: subtle fill and thin outline only.
    for idx, road_name in enumerate(ROAD_NAMES):
        if road_name not in polygons:
            continue
        polygon = np.asarray(polygons[road_name], dtype=np.int32)
        overlay = display.copy()
        cv2.fillPoly(overlay, [polygon], COLORS[idx])
        display = cv2.addWeighted(display, 0.94, overlay, 0.06, 0)
        cv2.polylines(display, [polygon], True, COLORS[idx], 2, cv2.LINE_AA)

    # Current polygon: points and connecting lines only. No text is overlaid.
    color = COLORS[current_index]
    if points:
        for point in points:
            cv2.circle(display, tuple(point), 4, color, -1, cv2.LINE_AA)
        if len(points) >= 2:
            cv2.polylines(
                display,
                [np.asarray(points, dtype=np.int32)],
                False,
                color,
                2,
                cv2.LINE_AA,
            )

    return display


def main():
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    polygons = load_existing_config()
    current_index = next(
        (i for i, name in enumerate(ROAD_NAMES) if name not in polygons),
        0,
    )
    points = []
    message = "Click road corners. Enter=finish polygon, S=save."

    camera = Picamera2()
    camera_started = False

    def mouse_callback(event, x, y, flags, userdata):
        nonlocal message
        if event == cv2.EVENT_LBUTTONDOWN and point_in_bounds((x, y)):
            points.append([int(x), int(y)])
            message = f"Added corner {len(points)} at ({x}, {y})."
        elif event == cv2.EVENT_RBUTTONDOWN and points:
            removed = points.pop()
            message = f"Removed last corner {tuple(removed)}."

    try:
        config = camera.create_preview_configuration(
            main={"size": (WIDTH, HEIGHT), "format": CAMERA_FORMAT}
        )
        camera.configure(config)
        camera.start()
        camera_started = True
        time.sleep(1)
        cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_AUTOSIZE)
        cv2.setMouseCallback(WINDOW_NAME, mouse_callback)

        print("\nInteractive road polygon calibration")
        print(f"Resolution: {WIDTH}x{HEIGHT}")
        print(f"Configuration: {CONFIG_PATH.resolve()}")
        print("Click corners around each road. Right-click or press U to undo.")
        print("Save polygons with S. Background sampling is now in the ROI camera script.")

        while True:
            frame = camera_frame(camera)
            cv2.imshow(
                WINDOW_NAME,
                draw_interface(
                    frame,
                    polygons,
                    current_index,
                    points,
                    message,
                ),
            )
            key = cv2.waitKey(1) & 0xFF

            if key in (27, ord("q")):
                print("Calibration closed. Unsaved edits were not written.")
                break
            elif key in (ord("b"), ord("B")):
                message = (
                    "Background refresh is automatic in the camera script; "
                    "B there starts/stops a manual refresh."
                )
                print(
                    "Background learning is managed by "
                    "camera_difference_quadrants_adaptive.py."
                )
            elif key == ord("u"):
                if points:
                    points.pop()
                    message = "Removed the last corner."
                else:
                    message = "No temporary corners to undo."
            elif key == ord("r"):
                points.clear()
                message = f"Cleared temporary corners for {ROAD_NAMES[current_index]}."
            elif key in (10, 13):  # Enter
                name = ROAD_NAMES[current_index]
                valid, reason = polygon_is_valid(points)
                if not valid:
                    message = reason
                    continue
                polygons[name] = [p[:] for p in points]
                points.clear()
                print(f"{name}: {polygons[name]}")
                next_missing = next(
                    (i for i, n in enumerate(ROAD_NAMES) if n not in polygons),
                    None,
                )
                if next_missing is not None:
                    current_index = next_missing
                    message = f"Completed {name}. Now edit {ROAD_NAMES[current_index]}."
                else:
                    message = f"Completed {name}. All four configured; press S to save."
            elif key == ord("n"):
                points.clear()
                current_index = (current_index + 1) % len(ROAD_NAMES)
                message = f"Now editing {ROAD_NAMES[current_index]}."
            elif key == ord("s"):
                try:
                    save_config(polygons)
                    message = f"Saved {len(polygons)}/{len(ROAD_NAMES)} road polygons."
                except ValueError as exc:
                    message = str(exc)
                    print(message)
    except KeyboardInterrupt:
        print("\nCalibration interrupted.")
    finally:
        if camera_started:
            camera.stop()
            camera.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
