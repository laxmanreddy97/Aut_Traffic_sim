
# esp32_sender.py
# Non-blocking ESP32 traffic-light signal sender
# Raspberry Pi 5 -> ESP32 over Wi-Fi

import threading
import queue
import requests

# --------------------------------------------------
# ESP32 configuration
# --------------------------------------------------
ESP32_IP = "192.168.121.110"  # Replace if the ESP32 IP changes
SIGNAL_URL = f"http://{ESP32_IP}/signal"

REQUEST_TIMEOUT = 2

_session = requests.Session()

# Only the newest pending command is retained.
_signal_queue = queue.Queue(maxsize=1)

_signal_lock = threading.Lock()
_last_requested_output = None


# --------------------------------------------------
# Background worker: sends commands without blocking
# the camera-processing loop
# --------------------------------------------------
def _signal_worker():
    while True:
        output_state = _signal_queue.get()

        try:
            phase, road = output_state

            response = _session.get(
                SIGNAL_URL,
                params={
                    "phase": phase,
                    "road": road,
                },
                timeout=REQUEST_TIMEOUT,
            )
            response.raise_for_status()

            print(
                f"[ESP32] Signal updated: "
                f"{phase}, road={road or 'NONE (all LEDs off)'}"
            )

        except requests.RequestException as error:
            print(f"[ESP32] Signal command failed: {error}")

        finally:
            _signal_queue.task_done()


# Start the sender thread once when this module is imported.
threading.Thread(
    target=_signal_worker,
    daemon=True,
    name="ESP32-Signal-Worker",
).start()


# --------------------------------------------------
# Public function: call this from your camera loop
# --------------------------------------------------
def send_signal_state_to_esp32(signal_state, force=False):
    """
    Send a traffic-controller state to the ESP32.

    Expected input example:
        {
            "phase": "GREEN",
            "green_road": "approach_1"
        }

    GREEN:
        Turn on the selected road's LED.

    YELLOW / ALL_RED:
        Turn all LEDs off.

    Repeated physical LED states are not resent.
    """

    global _last_requested_output

    if not isinstance(signal_state, dict):
        return

    phase = str(
        signal_state.get("phase", "ALL_RED")
    ).strip().upper()

    road = str(
        signal_state.get("green_road") or ""
    ).strip()

    # Normalize states according to the ESP32's LED behavior.
    # Since there are no yellow LEDs, YELLOW and ALL_RED
    # produce the same physical output: all LEDs off.
    if phase == "GREEN" and road:
        output_state = ("GREEN", road)
    elif phase in ("YELLOW", "ALL_RED"):
        output_state = ("ALL_RED", "")
    else:
        # Fail safe for malformed or unknown controller states.
        output_state = ("ALL_RED", "")

    with _signal_lock:
        # Avoid sending a command when the LED output is unchanged.
        if (
            not force
            and output_state == _last_requested_output
        ):
            return

        # Keep the newest pending state if the queue is full.
        try:
            _signal_queue.put_nowait(output_state)

        except queue.Full:
            try:
                _signal_queue.get_nowait()
                _signal_queue.task_done()
            except queue.Empty:
                pass

            try:
                _signal_queue.put_nowait(output_state)
            except queue.Full:
                return

        _last_requested_output = output_state
