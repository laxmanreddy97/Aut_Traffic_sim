#!/usr/bin/env python3
"""Capture multiple empty-scene references for the Raspberry Pi traffic system.

Controls:
  B - capture and save a new reference (junction must be empty)
  Q - quit
"""
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
from picamera2 import Picamera2

# Keep aligned with camera_difference_quadrants_json(2).py
WIDTH = 640
HEIGHT = 480
CAMERA_FORMAT = "RGB888"
BLUR_SIZE = 5
REFERENCE_FRAMES = 30
CAPTURE_DELAY_SECONDS = 0.05

OUTPUT_DIR = Path("output_difference") / "references"
WINDOW_NAME = "Traffic Reference Capture"


def camera_frame(camera):
    """Capture a frame and normalize it to HxWx3."""
    frame = camera.capture_array()
    if frame is None:
        raise RuntimeError("Camera returned an empty frame")
    if frame.ndim == 2:
        frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
    elif frame.ndim == 3 and frame.shape[2] == 4:
        frame = frame[:, :, :3]
    elif frame.ndim != 3 or frame.shape[2] != 3:
        raise RuntimeError(f"Unexpected camera frame shape: {frame.shape}")
    if frame.shape[:2] != (HEIGHT, WIDTH):
        frame = cv2.resize(frame, (WIDTH, HEIGHT))
    # Matches the established OpenCV convention in the main script.
    return np.ascontiguousarray(frame)


def preprocess(frame):
    """Use the same grayscale and blur operations as the main script."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    return cv2.GaussianBlur(gray, (BLUR_SIZE, BLUR_SIZE), 0)


def capture_reference(camera):
    """Average several frames and save a uniquely named reference."""
    print(
        f"\nCapturing {REFERENCE_FRAMES} frames. "
        "Make sure the junction is EMPTY and the camera is STILL."
    )
    frames = []
    for index in range(REFERENCE_FRAMES):
        frames.append(preprocess(camera_frame(camera)))
        print(f"\rCapturing frame {index + 1}/{REFERENCE_FRAMES}",
              end="", flush=True)
        time.sleep(CAPTURE_DELAY_SECONDS)

    reference = np.mean(np.stack(frames, axis=0), axis=0).astype(np.uint8)
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    output_path = OUTPUT_DIR / f"reference_{timestamp}.png"
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

    if not cv2.imwrite(str(output_path), reference):
        raise RuntimeError(f"Could not save reference image: {output_path}")

    print(f"\nSaved reference: {output_path.resolve()}")
    return reference, output_path


def main():
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    camera = Picamera2()
    camera_started = False

    try:
        config = camera.create_preview_configuration(
            main={"size": (WIDTH, HEIGHT), "format": CAMERA_FORMAT}
        )
        camera.configure(config)
        camera.start()
        camera_started = True
        time.sleep(2)

        cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_AUTOSIZE)
        print("\nReference capture utility")
        print(f"Output folder: {OUTPUT_DIR.resolve()}")
        print("Change lighting naturally, wait for the scene to settle, then press B.")
        print("Press Q to quit. Keep the junction empty during every capture.")

        last_saved = None
        while True:
            frame = camera_frame(camera)
            display = frame.copy()
            cv2.putText(display, "B: capture empty reference | Q: quit",
                        (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                        (0, 255, 255), 2)
            cv2.putText(display,
                        f"Latest saved: {last_saved.name if last_saved else 'None'}",
                        (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.42,
                        (0, 255, 0), 1)
            cv2.imshow(WINDOW_NAME, display)
            key = cv2.waitKey(1) & 0xFF

            if key == ord("b"):
                reference, last_saved = capture_reference(camera)
                preview = cv2.cvtColor(reference, cv2.COLOR_GRAY2BGR)
                cv2.putText(preview, "REFERENCE SAVED",
                            (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                            (0, 255, 0), 2)
                cv2.imshow(WINDOW_NAME, preview)
                cv2.waitKey(700)
                print("Ready for the next lighting condition. Press B to capture again.")
            elif key == ord("q"):
                break

    except KeyboardInterrupt:
        print("\nStopped by keyboard.")
    finally:
        if camera_started:
            camera.stop()
            camera.close()
        cv2.destroyAllWindows()
        print(f"\nReferences folder: {OUTPUT_DIR.resolve()}")


if __name__ == "__main__":
    main()
