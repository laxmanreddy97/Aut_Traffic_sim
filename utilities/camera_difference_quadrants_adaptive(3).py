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
from esp32_sender import send_signal_state_to_esp32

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

# Multi-reference lighting adaptation. References are grayscale, blurred images
# captured by capture_traffic_references.py while the junction is empty.
REFERENCES_DIR = OUTPUT_DIR / "references"
REFERENCE_SWITCH_MARGIN = 2.5       # Candidate must score this much better.
REFERENCE_SWITCH_CONFIRM_FRAMES = 12  # Require sustained improvement.
REFERENCE_MAX_MISMATCH_SCORE = 24.0  # Above this, warn that lighting is unfamiliar.
BRIGHTNESS_OFFSET_LIMIT = 60       # Limit global brightness correction.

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


class AdaptiveReferenceSelector:
    """Select an empty-scene reference and compensate for global brightness.

    Candidate matching uses pixels outside all calibrated road polygons, so
    vehicles on the roads have less influence on reference selection. For each
    reference, a robust median brightness offset is estimated and the residual
    median absolute difference is used as its score.
    """

    def __init__(self, references, stable_mask):
        if not references:
            raise ValueError("No valid empty-scene reference images were loaded.")
        self.references = references  # list of {name, image}
        self.stable_mask = stable_mask > 0
        if int(np.count_nonzero(self.stable_mask)) < 5000:
            print("WARNING: Small non-road area; reference matching will use the full frame.")
            self.stable_mask = np.ones((HEIGHT, WIDTH), dtype=bool)
        self.active_index = None
        self.pending_index = None
        self.pending_count = 0
        self.last_score = float("inf")
        self.last_offset = 0.0

    @staticmethod
    def _candidate_score(current, reference, stable_mask):
        # Positive offset means brighten current to match the candidate reference.
        delta = reference[stable_mask].astype(np.int16) - current[stable_mask].astype(np.int16)
        offset = float(np.median(delta))
        offset = float(np.clip(offset, -BRIGHTNESS_OFFSET_LIMIT, BRIGHTNESS_OFFSET_LIMIT))
        adjusted = np.clip(current.astype(np.int16) + offset, 0, 255).astype(np.uint8)
        residual = cv2.absdiff(adjusted, reference)
        score = float(np.median(residual[stable_mask]))
        return score, offset, adjusted

    def evaluate(self, current):
        evaluations = []
        for index, item in enumerate(self.references):
            score, offset, adjusted = self._candidate_score(
                current, item["image"], self.stable_mask
            )
            evaluations.append((score, offset, adjusted, index))
        evaluations.sort(key=lambda value: value[0])
        best_score, best_offset, best_adjusted, best_index = evaluations[0]

        if self.active_index is None:
            self.active_index = best_index
            chosen_score, chosen_offset, chosen_adjusted = (
                best_score, best_offset, best_adjusted
            )
        else:
            active_eval = next(item for item in evaluations if item[3] == self.active_index)
            active_score, active_offset, active_adjusted, _ = active_eval
            if best_index == self.active_index:
                self.pending_index = None
                self.pending_count = 0
            elif best_score + REFERENCE_SWITCH_MARGIN < active_score:
                if self.pending_index == best_index:
                    self.pending_count += 1
                else:
                    self.pending_index = best_index
                    self.pending_count = 1
                if self.pending_count >= REFERENCE_SWITCH_CONFIRM_FRAMES:
                    old_name = self.references[self.active_index]["name"]
                    self.active_index = best_index
                    print(
                        f"\nLighting reference switched: {old_name} -> "
                        f"{self.references[best_index]['name']} "
                        f"(score {best_score:.1f})"
                    )
                    self.pending_index = None
                    self.pending_count = 0
            else:
                self.pending_index = None
                self.pending_count = 0

            # Continue using the active reference until a switch is confirmed.
            chosen_score, chosen_offset, chosen_adjusted, _ = next(
                item for item in evaluations if item[3] == self.active_index
            )

        active = self.references[self.active_index]
        self.last_score = chosen_score
        self.last_offset = chosen_offset
        return chosen_adjusted, active["image"], active["name"], chosen_score, chosen_offset


def load_reference_bank():
    """Load all valid captured references, with the legacy reference as fallback."""
    references = []
    if REFERENCES_DIR.exists():
        for path in sorted(REFERENCES_DIR.glob("reference_*.png")):
            image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
            if image is not None and image.shape == (HEIGHT, WIDTH):
                references.append({"name": path.name, "image": image})
            else:
                print(f"WARNING: Ignoring invalid reference image: {path}")

    # Keep compatibility with the old single-reference file if it exists.
    if REFERENCE_PATH.exists():
        image = cv2.imread(str(REFERENCE_PATH), cv2.IMREAD_GRAYSCALE)
        if image is not None and image.shape == (HEIGHT, WIDTH):
            if not any(np.array_equal(image, item["image"]) for item in references):
                references.append({"name": REFERENCE_PATH.name, "image": image})

    if references:
        print(f"Loaded {len(references)} reference image(s):")
        for item in references:
            print(f"  - {item['name']}")
    return references


def create_stable_matching_mask(road_masks):
    """Mask the non-road pixels used to compare reference lighting conditions."""
    road_union = np.zeros((HEIGHT, WIDTH), dtype=np.uint8)
    for mask in road_masks.values():
        road_union = cv2.bitwise_or(road_union, mask)
    return cv2.bitwise_not(road_union)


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
    reference_selector = None
    active_reference_name = "none"
    reference_score = 0.0
    brightness_offset = 0.0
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

        references = load_reference_bank()
        if references:
            stable_mask = create_stable_matching_mask(road_masks)
            reference_selector = AdaptiveReferenceSelector(references, stable_mask)
            print("Automatic lighting-reference selection is enabled.")
        else:
            print(
                f"No references found in {REFERENCES_DIR.resolve()} and no valid "
                f"legacy {REFERENCE_PATH.name}. Run capture_traffic_references.py first."
            )

        print("\nControls: B = capture/add empty reference | Q = quit")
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

                if reference_selector is not None:
                    gray = preprocess(frame)
                    matched_gray, reference, active_reference_name, reference_score, brightness_offset = \
                        reference_selector.evaluate(gray)
                    difference = cv2.absdiff(matched_gray, reference)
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

                    # Only queues a command when the signal state changes.
                    # Does not wait for an HTTP response.
                    send_signal_state_to_esp32(signal_state)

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
                    ref_status = (
                        f"Ref: {active_reference_name} | match={reference_score:.1f} "
                        f"| brightness offset={brightness_offset:+.0f}"
                    )
                    cv2.putText(
                        display, ref_status[:88], (10, 140),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 0), 1,
                    )
                    if reference_score > REFERENCE_MAX_MISMATCH_SCORE:
                        cv2.putText(
                            display, "WARNING: LIGHTING DOES NOT MATCH REFERENCES",
                            (10, HEIGHT - 42), cv2.FONT_HERSHEY_SIMPLEX,
                            0.42, (0, 0, 255), 2,
                        )

                    if frame_number % MASK_SAVE_INTERVAL == 0:
                        cv2.imwrite(str(MASK_PATH), cleaned)
                else:
                    cv2.putText(
                        display, "NO REFERENCES - run capture_traffic_references.py",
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
                    new_reference = capture_reference(camera)
                    item_name = REFERENCE_PATH.name
                    if reference_selector is not None:
                        # Add this newly captured reference without discarding the bank.
                        item_name = f"live_capture_{datetime.now().strftime('%Y%m%d_%H%M%S')}.png"
                        REFERENCES_DIR.mkdir(parents=True, exist_ok=True)
                        saved_path = REFERENCES_DIR / item_name
                        if cv2.imwrite(str(saved_path), new_reference):
                            reference_selector.references.append(
                                {"name": item_name, "image": new_reference}
                            )
                            print(f"Added reference to selector: {saved_path}")
                        else:
                            print("WARNING: Could not add captured image to reference bank.")
                    else:
                        # Legacy single-reference capture still allows startup to proceed.
                        reference_selector = AdaptiveReferenceSelector(
                            [{"name": item_name, "image": new_reference}],
                            create_stable_matching_mask(road_masks),
                        )
                    print("Reference bank updated; automatic selection is active.")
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
        print(f"Legacy reference image: {REFERENCE_PATH.resolve()}")
        print(f"Reference bank directory: {REFERENCES_DIR.resolve()}")


if __name__ == "__main__":
    main()
