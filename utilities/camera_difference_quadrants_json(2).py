#!/usr/bin/env python3
"""Four-approach traffic occupancy estimation using background difference.

Raspberry Pi 5 + Picamera2 + OpenCV. This estimates changed image area per
road polygon; it does not count vehicles or measure calibrated physical density.
"""

import csv
import json
import time
from pathlib import Path
from datetime import datetime

import cv2
import numpy as np
from picamera2 import Picamera2

from densitycontrol import TrafficSignalController, ROADS

# ---------------- CONFIGURATION ----------------
WIDTH = 640
HEIGHT = 480
CAMERA_FORMAT = "RGB888"

BLUR_SIZE = 5
DIFF_THRESHOLD = 40
MIN_CHANGED_AREA = 100
REFERENCE_FRAMES = 30

DISPLAY_FPS = 15.0
LOG_INTERVAL = 30
MASK_SAVE_INTERVAL = 30

WINDOW_NAME = "Raspberry Pi - Four-Road Occupancy"
OUTPUT_DIR = Path("output_difference")
REFERENCE_PATH = OUTPUT_DIR / "empty_reference.png"
LOG_PATH = OUTPUT_DIR / "occupancy_log.csv"
VIDEO_PATH = OUTPUT_DIR / "annotated_difference.mp4"
MASK_PATH = OUTPUT_DIR / "latest_difference_mask.png"
CONFIG_PATH = OUTPUT_DIR / "camera_config.json"

# Populated at startup from the interactive calibration JSON file.
# Keep these names in sync with densitycontrol.py.
ROAD_POLYGONS = {}
ROAD_NAMES = ("approach_1", "approach_2", "approach_3", "approach_4")
# ------------------------------------------------
# ------------------------------------------------


def camera_frame(camera):
    """Capture and normalize a frame to HxWx3 for OpenCV."""
    frame = camera.capture_array()
    if frame is None:
        raise RuntimeError("Camera returned an empty frame")

    if frame.ndim == 2:
        frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
    elif frame.ndim == 3 and frame.shape[2] == 4:
        # Drop alpha without making assumptions about the first three channels.
        frame = frame[:, :, :3]
    elif frame.ndim != 3 or frame.shape[2] != 3:
        raise RuntimeError(f"Unexpected camera frame shape: {frame.shape}")

    if frame.shape[:2] != (HEIGHT, WIDTH):
        frame = cv2.resize(frame, (WIDTH, HEIGHT))

    # Picamera2's RGB888 stream is commonly returned in BGR byte order on Pi;
    # this preserves the established OpenCV display convention. If colors are
    # reversed on your installation, swap channels here once, not elsewhere.
    return np.ascontiguousarray(frame)


def preprocess(frame):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    return cv2.GaussianBlur(gray, (BLUR_SIZE, BLUR_SIZE), 0)


def load_road_polygons(config_path=CONFIG_PATH):
    """Load and validate the four calibrated road polygons from JSON."""
    if not config_path.exists():
        raise FileNotFoundError(
            f"Road calibration file not found: {config_path.resolve()}\n"
            "Run calibrate_roads_clean.py first, finish all four approaches, "
            "and press S to save the calibration."
        )

    try:
        with config_path.open("r", encoding="utf-8") as file:
            data = json.load(file)
    except (json.JSONDecodeError, OSError) as exc:
        raise ValueError(f"Could not read calibration JSON {config_path}: {exc}") from exc

    roads_data = data.get("roads") if isinstance(data, dict) else None
    if not isinstance(roads_data, dict):
        raise ValueError(
            f"Invalid calibration file {config_path}: expected a top-level 'roads' object."
        )

    polygons = {}
    for name in ROAD_NAMES:
        points = roads_data.get(name)
        if not isinstance(points, list) or len(points) < 3:
            raise ValueError(
                f"Calibration is missing a valid polygon for {name}. "
                "Reopen calibrate_roads_clean.py and save all four approaches."
            )
        try:
            polygon = np.asarray(points, dtype=np.int32)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"Invalid corner coordinates for {name} in {config_path}.") from exc
        if polygon.ndim != 2 or polygon.shape[1] != 2 or len(polygon) < 3:
            raise ValueError(f"Invalid polygon shape for {name}: expected a list of [x, y] corners.")
        if (polygon[:, 0] < 0).any() or (polygon[:, 0] >= WIDTH).any() or \
           (polygon[:, 1] < 0).any() or (polygon[:, 1] >= HEIGHT).any():
            raise ValueError(
                f"Coordinates for {name} fall outside the {WIDTH}x{HEIGHT} camera frame. "
                "Recalibrate at the configured camera resolution."
            )
        polygons[name] = polygon

    print(f"Loaded calibrated road polygons: {config_path.resolve()}")
    for name, polygon in polygons.items():
        print(f"  {name}: {len(polygon)} corners")
    return polygons


def create_road_masks(road_polygons):
    masks = {}
    for name, polygon in road_polygons.items():
        mask = np.zeros((HEIGHT, WIDTH), dtype=np.uint8)
        cv2.fillPoly(mask, [polygon], 255)
        masks[name] = mask
    return masks


def calculate_road_occupancy(cleaned_mask, road_masks):
    results = {}
    for name, road_mask in road_masks.items():
        road_area = cv2.countNonZero(road_mask)
        changed = cv2.bitwise_and(cleaned_mask, road_mask)
        changed_pixels = cv2.countNonZero(changed)
        percent = 100.0 * changed_pixels / road_area if road_area else 0.0
        results[name] = {
            "changed_pixels": changed_pixels,
            "total_pixels": road_area,
            "occupancy_percent": percent,
        }
    return results


def capture_reference(camera):
    print(
        f"\nCapturing reference from {REFERENCE_FRAMES} frames. "
        "Keep the junction EMPTY and the camera STILL."
    )
    frames = []
    for i in range(REFERENCE_FRAMES):
        frames.append(preprocess(camera_frame(camera)))
        print(f"\rReference frame {i + 1}/{REFERENCE_FRAMES}", end="", flush=True)
        time.sleep(0.05)

    reference = np.mean(np.stack(frames, axis=0), axis=0).astype(np.uint8)
    if not cv2.imwrite(str(REFERENCE_PATH), reference):
        raise RuntimeError(f"Could not save reference image: {REFERENCE_PATH}")
    print(f"\nReference saved: {REFERENCE_PATH.resolve()}")
    return reference


def clean_difference_mask(diff_mask):
    kernel = np.ones((3, 3), dtype=np.uint8)
    cleaned = cv2.morphologyEx(diff_mask, cv2.MORPH_OPEN, kernel)
    cleaned = cv2.morphologyEx(cleaned, cv2.MORPH_CLOSE, kernel)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(cleaned, connectivity=8)
    filtered = np.zeros_like(cleaned)
    for component in range(1, count):
        if stats[component, cv2.CC_STAT_AREA] >= MIN_CHANGED_AREA:
            filtered[labels == component] = 255
    return filtered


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
        raise RuntimeError(
            "Could not open annotated video writer. Check OpenCV MP4/FFmpeg support."
        )
    return writer


def draw_signal_overlay(display, signal_state, road_results):
    """Draw simulated signal states and occupancy on the camera frame."""
    if display is None:
        raise ValueError("draw_signal_overlay received display=None")

    if signal_state is None:
        cv2.putText(
            display, "SIGNALS: WAITING FOR REFERENCE", (10, 85),
            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2,
        )
        return display

    phase = signal_state.get("phase", "ALL_RED")
    green_road = signal_state.get("green_road")
    yellow_road = signal_state.get("yellow_road")
    pending_road = signal_state.get("pending_road")

    green = (0, 220, 0)
    yellow = (0, 220, 255)
    red = (0, 0, 255)
    white = (255, 255, 255)

    # Status panel
    cv2.rectangle(display, (5, 75), (WIDTH - 5, 125), (25, 25, 25), -1)
    if phase == "GREEN":
        status, status_colour = f"GREEN: {green_road}", green
    elif phase == "YELLOW":
        status, status_colour = f"YELLOW: {yellow_road}", yellow
    else:
        status, status_colour = "ALL RED - CLEARANCE", red

    cv2.putText(display, status, (15, 96), cv2.FONT_HERSHEY_SIMPLEX,
                0.55, status_colour, 2)
    cv2.putText(display, f"Next: {pending_road or 'Selecting'}", (15, 116),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42, white, 1)

    label_positions = {
        "approach_1": (10, 150),
        "approach_2": (WIDTH - 190, 150),
        "approach_3": (WIDTH - 190, HEIGHT - 20),
        "approach_4": (10, HEIGHT - 20),
    }

    for road in ROADS:
        x, y = label_positions[road]
        if road == green_road and phase == "GREEN":
            colour, state_text = green, "GREEN"
        elif road == yellow_road and phase == "YELLOW":
            colour, state_text = yellow, "YELLOW"
        else:
            colour, state_text = red, "RED"

        occupancy = 0.0
        if road_results is not None and road in road_results:
            occupancy = road_results[road].get("occupancy_percent", 0.0)

        cv2.circle(display, (x + 5, y - 5), 7, colour, -1)
        cv2.putText(
            display, f"{road}: {occupancy:.1f}% {state_text}",
            (x + 17, y), cv2.FONT_HERSHEY_SIMPLEX, 0.42, colour, 2,
        )

    return display

def main():
    global ROAD_POLYGONS
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    ROAD_POLYGONS = load_road_polygons()
    road_masks = create_road_masks(ROAD_POLYGONS)
    controller = TrafficSignalController()
    signal_state = None
    camera = Picamera2()
    camera_started = False
    writer = None
    reference = None
    frame_number = 0
    start_time = time.perf_counter()
    fps_start = start_time
    fps_frames = 0
    measured_fps = 0.0
    diff_mask = np.zeros((HEIGHT, WIDTH), dtype=np.uint8)

    try:
        config = camera.create_preview_configuration(
            main={"size": (WIDTH, HEIGHT), "format": CAMERA_FORMAT}
        )
        camera.configure(config)
        camera.start()
        camera_started = True
        time.sleep(1)

        if REFERENCE_PATH.exists():
            saved = cv2.imread(str(REFERENCE_PATH), cv2.IMREAD_GRAYSCALE)
            if saved is not None and saved.shape == (HEIGHT, WIDTH):
                reference = saved
                print(f"Loaded reference: {REFERENCE_PATH}")

        print("\nControls: B = capture empty reference | Q = quit")
        print(f"Road polygons loaded from: {CONFIG_PATH}")
        cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_AUTOSIZE)

        with open(LOG_PATH, "w", newline="") as logfile:
            log = csv.writer(logfile)
            log.writerow([
                "timestamp", "frame",
                "approach_1_occupancy_percent",
                "approach_2_occupancy_percent",
                "approach_3_occupancy_percent",
                "approach_4_occupancy_percent",
            ])

            while True:
                frame_start = time.perf_counter()
                frame = camera_frame(camera)
                display = frame.copy()
                frame_number += 1
                fps_frames += 1
                road_results = None
                cleaned = np.zeros((HEIGHT, WIDTH), dtype=np.uint8)

                if reference is not None:
                    gray = preprocess(frame)
                    difference = cv2.absdiff(gray, reference)
                    _, diff_mask = cv2.threshold(
                        difference, DIFF_THRESHOLD, 255, cv2.THRESH_BINARY
                    )
                    cleaned = clean_difference_mask(diff_mask)
                    road_results = calculate_road_occupancy(cleaned, road_masks)
                    
                    densities = {
                        road: road_results[road]["occupancy_percent"]
                        for road in ROADS
                    }

                    signal_state = controller.update(densities)

                    # Highlight changed pixels only inside the four road masks.
                    combined_road_mask = np.zeros((HEIGHT, WIDTH), dtype=np.uint8)
                    for mask in road_masks.values():
                        combined_road_mask = cv2.bitwise_or(combined_road_mask, mask)
                    changed_on_roads = cv2.bitwise_and(cleaned, combined_road_mask)
                    selected = changed_on_roads > 0
                    if np.any(selected):
                        red_overlay = display.copy()
                        red_overlay[selected] = (0, 0, 255)
                        display = cv2.addWeighted(display, 0.45, red_overlay, 0.55, 0)

                    label_positions = {
                        "approach_1": (10, 100),
                        "approach_2": (WIDTH - 190, 100),
                        "approach_3": (WIDTH - 190, HEIGHT - 20),
                        "approach_4": (10, HEIGHT - 20),
                    }
                    for name, polygon in ROAD_POLYGONS.items():
                        cv2.polylines(
                            display,
                            [polygon],
                            True,
                            (255, 200, 0),
                            2
                        )

                    display = draw_signal_overlay(
                        display,
                        signal_state,
                        road_results
                    )

                    if frame_number % MASK_SAVE_INTERVAL == 0:
                        cv2.imwrite(str(MASK_PATH), cleaned)
                else:
                    cv2.putText(
                        display, "NO REFERENCE - press B when junction is empty",
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                        (0, 255, 255), 2,
                    )

                now = time.perf_counter()
                processing_ms = (now - frame_start) * 1000.0
                fps_elapsed = now - fps_start
                if fps_elapsed >= 1.0:
                    measured_fps = fps_frames / fps_elapsed
                    fps_frames = 0
                    fps_start = now

                cv2.putText(
                    display, f"FPS: {measured_fps:.1f} | Frame: {frame_number}",
                    (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (0, 255, 255), 2,
                )

                if writer is None:
                    writer = create_video_writer()
                if display.shape != (HEIGHT, WIDTH, 3):
                    raise RuntimeError(f"Invalid video frame shape: {display.shape}")
                writer.write(np.ascontiguousarray(display))
                cv2.imshow(WINDOW_NAME, display)

                if road_results is not None:
                    timestamp = datetime.now().isoformat(timespec="milliseconds")
                    log.writerow([
                        timestamp,
                        frame_number,
                        round(road_results["approach_1"]["occupancy_percent"], 2),
                        round(road_results["approach_2"]["occupancy_percent"], 2),
                        round(road_results["approach_3"]["occupancy_percent"], 2),
                        round(road_results["approach_4"]["occupancy_percent"], 2),
                    ])
                    if frame_number % LOG_INTERVAL == 0:
                        logfile.flush()
                        scores = " | ".join(
                            f"{name}={road_results[name]['occupancy_percent']:.1f}%"
                            for name in ROAD_POLYGONS
                        )
                        print(
                            f"{timestamp} | {scores} | FPS={measured_fps:.1f} "
                            f"| Processing={processing_ms:.1f} ms"
                        )

                key = cv2.waitKey(1) & 0xFF
                if key == ord("b"):
                    reference = capture_reference(camera)
                    print("Reference active. Four road occupancy scores are now being calculated.")
                elif key == ord("q"):
                    break

    except KeyboardInterrupt:
        print("\nStopped by keyboard.")
    finally:
        cv2.imwrite(str(MASK_PATH), diff_mask)
        if camera_started:
            camera.stop()
            camera.close()
        if writer is not None:
            writer.release()
        cv2.destroyAllWindows()
        print("\nProcessing stopped.")
        print(f"Runtime: {time.perf_counter() - start_time:.1f} seconds")
        print(f"Occupancy log: {LOG_PATH.resolve()}")
        print(f"Annotated video: {VIDEO_PATH.resolve()}")
        print(f"Latest difference mask: {MASK_PATH.resolve()}")
        print(f"Reference image: {REFERENCE_PATH.resolve()}")


if __name__ == "__main__":
    main()
