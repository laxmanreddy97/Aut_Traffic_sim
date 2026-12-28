# esp32_sender.py
# Non-blocking ESP32 traffic-light signal sender.
# Raspberry Pi 5 -> ESP32 over Wi-Fi.

import queue
import threading
import time

import requests

ESP32_IP = "192.168.121.110"
SIGNAL_URL = f"http://{ESP32_IP}/signal"
REQUEST_TIMEOUT = 2.0
MAX_RETRIES = 2
RETRY_DELAY = 0.25

# Controller approach labels were swapped after road recalibration.
# Keep this mapping here so camera polygons and density calculations stay intact.
APPROACH_TO_LED = {
    "approach_1": "approach_2",
    "approach_2": "approach_1",
    "approach_3": "approach_3",
    "approach_4": "approach_4",
}

_session = requests.Session()
_signal_queue = queue.Queue(maxsize=1)
_signal_lock = threading.Lock()
_last_enqueued_output = None


def _signal_worker():
    global _last_enqueued_output

    while True:
        output_state = _signal_queue.get()
        phase, road = output_state
        success = False

        try:
            for attempt in range(MAX_RETRIES + 1):
                try:
                    response = _session.get(
                        SIGNAL_URL,
                        params={"phase": phase, "road": road},
                        timeout=REQUEST_TIMEOUT,
                    )
                    response.raise_for_status()
                    success = True
                    print(
                        f"[ESP32] Signal updated: {phase}, "
                        f"LED road={road or 'NONE (all LEDs off)'}"
                    )
                    break
                except requests.RequestException as error:
                    if attempt >= MAX_RETRIES:
                        print(f"[ESP32] Signal command failed: {error}")
                    else:
                        time.sleep(RETRY_DELAY)
        finally:
            if not success:
                # Permit the same physical state to be queued again next frame.
                with _signal_lock:
                    if _last_enqueued_output == output_state:
                        _last_enqueued_output = None
            _signal_queue.task_done()


def _start_worker():
    thread = threading.Thread(
        target=_signal_worker,
        daemon=True,
        name="ESP32-Signal-Worker",
    )
    thread.start()


_start_worker()


def send_signal_state_to_esp32(signal_state, force=False):
    """Queue a controller state without blocking the camera-processing loop.

    GREEN lights only the mapped approach. YELLOW and ALL_RED both switch
    every LED off because the prototype does not have separate yellow LEDs.
    """
    global _last_enqueued_output

    if not isinstance(signal_state, dict):
        return

    phase = str(signal_state.get("phase", "ALL_RED")).strip().upper()
    controller_road = str(signal_state.get("green_road") or "").strip()

    if phase == "GREEN":
        led_road = APPROACH_TO_LED.get(controller_road)
        output_state = ("GREEN", led_road) if led_road else ("ALL_RED", "")
    elif phase in ("YELLOW", "ALL_RED"):
        output_state = ("ALL_RED", "")
    else:
        output_state = ("ALL_RED", "")

    with _signal_lock:
        if not force and output_state == _last_enqueued_output:
            return

        try:
            _signal_queue.put_nowait(output_state)
        except queue.Full:
            # Prefer the newest requested LED state over a stale pending state.
            try:
                _signal_queue.get_nowait()
                _signal_queue.task_done()
            except queue.Empty:
                pass
            try:
                _signal_queue.put_nowait(output_state)
            except queue.Full:
                return

        _last_enqueued_output = output_state
