
#!/usr/bin/env python3

import csv
import time
from pathlib import Path
from datetime import datetime

import cv2
import numpy as np
from picamera2 import Picamera2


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

WINDOW_NAME = "Raspberry Pi - Background Difference"

OUTPUT_DIR = Path("output_difference")
REFERENCE_PATH = OUTPUT_DIR / "empty_reference.png"
LOG_PATH = OUTPUT_DIR / "occupancy_log.csv"
VIDEO_PATH = OUTPUT_DIR / "annotated_difference.mp4"
MASK_PATH = OUTPUT_DIR / "latest_difference_mask.png"
# ------------------------------------------------


# Four road approach regions.
# Coordinates are (x, y) for a 640 x 480 frame.
# Adjust these to fit your actual camera view.

ROAD_POLYGONS = {
    "approach_1": np.array([
        [0, 0],
        [170, 0],
        [310, 205],
        [285, 225],
        [0, 65]
    ], dtype=np.int32),

    "approach_2": np.array([
        [470, 0],
        [639, 0],
        [639, 65],
        [355, 225],
        [330, 205]
    ], dtype=np.int32),

    "approach_3": np.array([
        [639, 480],
        [470, 479],
        [330, 275],
        [355, 255],
        [639, 415]
    ], dtype=np.int32),

    "approach_4": np.array([
        [0, 479],
        [170, 479],
        [310, 275],
        [285, 255],
        [0, 415]
    ], dtype=np.int32)
}


def create_road_masks():
    """Create a binary mask for each road approach."""
    masks = {}

    for road_name, polygon in ROAD_POLYGONS.items():
        mask = np.zeros((HEIGHT, WIDTH), dtype=np.uint8)

        cv2.fillPoly(mask, [polygon], 255)
        masks[road_name] = mask

    return masks

def calculate_road_occupancy(cleaned_mask, road_masks):
    """
    Calculate changed-pixel occupancy for each road region.

    cleaned_mask: full-frame, cleaned binary difference mask.
    road_masks: dictionary containing one binary mask per road.

    Returns:
        Dictionary containing occupancy percentages.
    """
    road_results = {}

    for road_name, road_mask in road_masks.items():
        road_area = cv2.countNonZero(road_mask)

        changed_in_road = cv2.bitwise_and(
            cleaned_mask,
            road_mask
        )

        changed_pixels = cv2.countNonZero(changed_in_road)

        occupancy = (
            100.0 * changed_pixels / road_area
            if road_area > 0 else 0.0
        )

        road_results[road_name] = {
            "changed_pixels": changed_pixels,
            "total_pixels": road_area,
            "occupancy_percent": occupancy
        }

    return road_results

def camera_frame(camera):
    """
    Capture a frame and normalize it to a 3-channel image
    suitable for OpenCV display and video writing.

    Picamera2 RGB888 output is commonly used directly with
    OpenCV on Raspberry Pi. Four-channel frames are converted
    to three channels as a fallback.
    """
    frame = camera.capture_array()

    if frame is None:
        raise RuntimeError("Camera returned an empty frame")

    if frame.ndim == 2:
        frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)

    elif frame.ndim == 3 and frame.shape[2] == 4:
        # Handle BGRA output.
        frame = cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)

    elif frame.ndim != 3 or frame.shape[2] != 3:
        raise RuntimeError(
            f"Unexpected camera frame shape: {frame.shape}"
        )

    # Confirm dimensions and channel count.
    if frame.shape[:2] != (HEIGHT, WIDTH):
        frame = cv2.resize(frame, (WIDTH, HEIGHT))

    return np.ascontiguousarray(frame)


def preprocess(frame):
    """Convert the frame to grayscale and reduce image noise."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

    gray = cv2.GaussianBlur(
        gray,
        (BLUR_SIZE, BLUR_SIZE),
        0
    )

    return gray


def capture_reference(camera):
    """
    Capture several frames while the junction is empty.
    Average them to reduce random image noise.
    """
    print(
        f"\nCapturing reference from {REFERENCE_FRAMES} frames. "
        "Keep the junction EMPTY and the camera STILL."
    )

    frames = []

    for i in range(REFERENCE_FRAMES):
        frame = camera_frame(camera)
        gray = preprocess(frame)
        frames.append(gray)

        print(
            f"\rReference frame {i + 1}/{REFERENCE_FRAMES}",
            end="",
            flush=True
        )

        time.sleep(0.05)

    reference = np.mean(
        np.stack(frames, axis=0),
        axis=0
    ).astype(np.uint8)

    if not cv2.imwrite(str(REFERENCE_PATH), reference):
        raise RuntimeError(
            f"Could not save reference image: {REFERENCE_PATH}"
        )

    print(f"\nReference saved: {REFERENCE_PATH.resolve()}")

    return reference


def create_video_writer():
    """Create and validate the annotated MP4 video writer."""
    fourcc = cv2.VideoWriter_fourcc(*"mp4v")

    video_writer = cv2.VideoWriter(
        str(VIDEO_PATH),
        fourcc,
        DISPLAY_FPS,
        (WIDTH, HEIGHT),
        True
    )

    if not video_writer.isOpened():
        video_writer.release()
        raise RuntimeError(
            "Could not open the video writer. "
            "Check OpenCV FFmpeg/MP4 support and output permissions."
        )

    return video_writer


def clean_difference_mask(diff_mask):
    """Remove isolated pixels and retain meaningful changed areas."""
    kernel = np.ones((3, 3), dtype=np.uint8)

    cleaned = cv2.morphologyEx(
        diff_mask,
        cv2.MORPH_OPEN,
        kernel
    )

    cleaned = cv2.morphologyEx(
        cleaned,
        cv2.MORPH_CLOSE,
        kernel
    )

    count, labels, stats, _ = cv2.connectedComponentsWithStats(
        cleaned,
        connectivity=8
    )

    filtered = np.zeros_like(cleaned)

    for component in range(1, count):
        area = stats[component, cv2.CC_STAT_AREA]

        if area >= MIN_CHANGED_AREA:
            filtered[labels == component] = 255

    return filtered


def main():
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

    camera = Picamera2()
    camera_started = False
    writer = None

    reference = None
    roi = None

    frame_number = 0
    start_time = time.perf_counter()
    fps_start = start_time
    fps_frames = 0
    measured_fps = 0.0

    try:
        # Request a 3-channel camera stream.
        config = camera.create_preview_configuration(
            main={
                "size": (WIDTH, HEIGHT),
                "format": CAMERA_FORMAT
            }
        )

        camera.configure(config)
        camera.start()
        camera_started = True

        time.sleep(1)

        # Load the saved reference if one already exists.
        if REFERENCE_PATH.exists():
            saved_reference = cv2.imread(
                str(REFERENCE_PATH),
                cv2.IMREAD_GRAYSCALE
            )

            if (
                saved_reference is not None
                and saved_reference.shape == (HEIGHT, WIDTH)
            ):
                reference = saved_reference
                print(f"Loaded reference: {REFERENCE_PATH}")
            else:
                print(
                    "Saved reference is invalid. "
                    "Press B to capture a new reference."
                )

        print("\nControls:")
        print("  B = capture empty-junction reference")
        print("  R = select rectangular road region (ROI)")
        print("  Q = quit")
        print("\nStart with B while the junction is empty.")

        cv2.namedWindow(
            WINDOW_NAME,
            cv2.WINDOW_AUTOSIZE
        )

        # Start a fresh log for this run.
        with open(LOG_PATH, "w", newline="") as logfile:
            log = csv.writer(logfile)

            log.writerow([
                "timestamp",
                "frame",
                "approach_1_occupancy",
                "approach_2_occupancy",
                "approach_3_occupancy",
                "approach_4_occupancy"
            ])
            
            road_masks = create_road_masks()

            while True:
                frame_start = time.perf_counter()

                frame = camera_frame(camera)
                frame_number += 1
                fps_frames += 1

                gray = preprocess(frame)
                display = frame.copy()

                occupancy = 0.0
                changed_pixels = 0
                roi_pixels = WIDTH * HEIGHT

                diff_mask = np.zeros(
                    (HEIGHT, WIDTH),
                    dtype=np.uint8
                )

                if reference is not None:
                    if reference.shape != gray.shape:
                        reference = None
                        print(
                            "Reference size mismatch. "
                            "Press B to recapture."
                        )

                    else:
                        # Threshold the difference between current and reference frames.
                        difference = cv2.absdiff(gray, reference)

                        _, diff_mask = cv2.threshold(
                            difference,
                            DIFF_THRESHOLD,
                            255,
                            cv2.THRESH_BINARY
                        )

                        # Clean the full-frame mask, not an ROI crop.
                        cleaned_full = clean_difference_mask(diff_mask)

                        # Calculate independent occupancy scores for all four approaches.
                        road_results = calculate_road_occupancy(
                            cleaned_full,
                            road_masks
                        )

                        # Draw road boundaries and display individual scores.
                        for road_name, polygon in ROAD_POLYGONS.items():
                            cv2.polylines(
                                display,
                                [polygon],
                                isClosed=True,
                                color=(255, 200, 0),
                                thickness=2
                            )

                            score = road_results[road_name]["occupancy_percent"]

                            # Place labels at approximate positions; adjust as needed.
                            label_positions = {
                                "approach_1": (10, 100),
                                "approach_2": (400, 100),
                                "approach_3": (400, 440),
                                "approach_4": (10, 440)
                            }

                            cv2.putText(
                                display,
                                f"{road_name}: {score:.1f}%",
                                label_positions[road_name],
                                cv2.FONT_HERSHEY_SIMPLEX,
                                0.5,
                                (0, 255, 0),
                                2
                            )

                        # Save the full cleaned mask for debugging.
                        cleaned = cleaned_full

                        roi_pixels = cleaned.size
                        changed_pixels = int(
                            cv2.countNonZero(cleaned)
                        )

                        # Changed-area percentage, not literal vehicle density.
                        if roi_pixels > 0:
                            occupancy = (
                                100.0 * changed_pixels / roi_pixels
                            )

                        # Overlay changed pixels in red on a BGR image.
                        region = display[y:y + h, x:x + w]
                        selected = cleaned > 0

                        if np.any(selected):
                            red = np.zeros_like(region)
                            red[:, :] = (0, 0, 255)

                            blended = cv2.addWeighted(
                                region,
                                0.35,
                                red,
                                0.65,
                                0
                            )

                            region[selected] = blended[selected]

                        # Draw the road ROI.
                        cv2.rectangle(
                            display,
                            (x, y),
                            (x + w - 1, y + h - 1),
                            (255, 200, 0),
                            2
                        )

                        # Save the mask periodically to reduce disk I/O.
                        if frame_number % MASK_SAVE_INTERVAL == 0:
                            cv2.imwrite(
                                str(MASK_PATH),
                                diff_mask
                            )

                # Calculate processing time and approximate FPS.
                now = time.perf_counter()

                processing_ms = (
                    now - frame_start
                ) * 1000.0

                elapsed_for_fps = now - fps_start

                if elapsed_for_fps >= 1.0:
                    measured_fps = (
                        fps_frames / elapsed_for_fps
                    )

                    fps_frames = 0
                    fps_start = now

                timestamp = datetime.now().isoformat(
                    timespec="milliseconds"
                )

                if reference is not None:
                    label = f"Changed area: {occupancy:.2f}%"
                else:
                    label = (
                        "NO REFERENCE - press B "
                        "when junction is empty"
                    )

                cv2.putText(
                    display,
                    label,
                    (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 255, 0),
                    2
                )

                cv2.putText(
                    display,
                    f"FPS: {measured_fps:.1f} | Frame: {frame_number}",
                    (10, 60),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 255, 255),
                    2
                )

                # Create the writer once and write only BGR frames.
                if writer is None:
                    writer = create_video_writer()

                if (
                    display.ndim != 3
                    or display.shape[2] != 3
                    or display.shape[:2] != (HEIGHT, WIDTH)
                ):
                    raise RuntimeError(
                        f"Invalid video frame: {display.shape}"
                    )

                writer.write(display)

                cv2.imshow(WINDOW_NAME, display)

                if reference is not None:
                    log.writerow([
                        timestamp,
                        frame_number,
                        round(road_results["approach_1"]["occupancy_percent"], 2),
                        round(road_results["approach_2"]["occupancy_percent"], 2),
                        round(road_results["approach_3"]["occupancy_percent"], 2),
                        round(road_results["approach_4"]["occupancy_percent"], 2)
                    ])

                    if frame_number % LOG_INTERVAL == 0:
                        logfile.flush()

                        print(
                            f"{timestamp} | "
                            f"Frame={frame_number} | "
                            f"Changed area={occupancy:.2f}% | "
                            f"FPS={measured_fps:.1f} | "
                            f"Processing={processing_ms:.1f} ms"
                        )

                key = cv2.waitKey(1) & 0xFF

                if key == ord("b"):
                    reference = capture_reference(camera)
                    roi = None

                    print(
                        "Reference active. "
                        "Press R to select a road region."
                    )

                elif key == ord("r"):
                    selected_roi = cv2.selectROI(
                        WINDOW_NAME,
                        display,
                        showCrosshair=True,
                        fromCenter=False
                    )

                    x, y, w, h = map(int, selected_roi)

                    if w > 0 and h > 0:
                        x = max(0, min(x, WIDTH - 1))
                        y = max(0, min(y, HEIGHT - 1))
                        w = min(w, WIDTH - x)
                        h = min(h, HEIGHT - y)

                        roi = (x, y, w, h)

                        print(f"Selected ROI: {roi}")
                    else:
                        print("ROI selection cancelled.")

                elif key == ord("q"):
                    break

    except KeyboardInterrupt:
        print("\nStopped by keyboard.")

    finally:
        # Save the final mask even if the run ends between intervals.
        if "diff_mask" in locals():
            cv2.imwrite(str(MASK_PATH), diff_mask)

        if camera_started:
            camera.stop()
            camera.close()

        if writer is not None:
            writer.release()

        cv2.destroyAllWindows()

        elapsed = time.perf_counter() - start_time

        print("\nProcessing stopped.")
        print(f"Runtime: {elapsed:.1f} seconds")
        print(f"Occupancy log: {LOG_PATH.resolve()}")
        print(f"Annotated video: {VIDEO_PATH.resolve()}")
        print(f"Latest difference mask: {MASK_PATH.resolve()}")
        print(f"Reference image: {REFERENCE_PATH.resolve()}")


if __name__ == "__main__":
    main()
