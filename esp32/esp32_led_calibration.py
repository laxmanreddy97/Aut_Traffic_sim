#!/usr/bin/env python3
"""Interactive ESP32 traffic-LED calibration using the existing HTTP sketch.

Each Enter press activates the next approach. The ESP32 sketch calls allRed()
before enabling the selected LED, so only one approach should be illuminated.

Usage:
    python3 esp32_led_calibration.py
    python3 esp32_led_calibration.py --ip 192.168.121.160
"""
from __future__ import annotations

import argparse
import sys
import urllib.error
import urllib.parse
import urllib.request

APPROACHES = (
    ("approach_1", 13),
    ("approach_2", 17),
    ("approach_3", 21),
    ("approach_4", 25),
)


def send_command(ip: str, port: int, phase: str, road: str | None, timeout: float) -> str:
    """Send a command to the ESP32 sketch's /signal endpoint."""
    params = {"phase": phase}
    if road is not None:
        params["road"] = road
    url = f"http://{ip}:{port}/signal?{urllib.parse.urlencode(params)}"
    request = urllib.request.Request(url, method="GET")
    try:
        with urllib.request.urlopen(request, timeout=timeout) as response:
            body = response.read().decode("utf-8", errors="replace")
            if response.status != 200:
                raise RuntimeError(f"HTTP {response.status}: {body}")
            return body
    except urllib.error.HTTPError as exc:
        body = exc.read().decode("utf-8", errors="replace")
        raise RuntimeError(f"HTTP {exc.code}: {body}") from exc
    except (urllib.error.URLError, TimeoutError, OSError) as exc:
        raise RuntimeError(str(exc)) from exc


def check_server(ip: str, port: int, timeout: float) -> None:
    url = f"http://{ip}:{port}/"
    try:
        with urllib.request.urlopen(url, timeout=timeout) as response:
            body = response.read().decode("utf-8", errors="replace").strip()
            if response.status != 200:
                raise RuntimeError(f"HTTP {response.status}: {body}")
            print(f"ESP32 reachable: {body or 'HTTP 200'}")
    except (urllib.error.URLError, TimeoutError, OSError) as exc:
        raise RuntimeError(f"Cannot reach ESP32 at {ip}:{port}: {exc}") from exc


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Cycle through the four traffic LEDs using the existing ESP32 HTTP sketch."
    )
    parser.add_argument("--ip", default="192.168.121.160",
                        help="ESP32 IP address (default: 192.168.121.160)")
    parser.add_argument("--port", type=int, default=80,
                        help="ESP32 web-server port (default: 80)")
    parser.add_argument("--timeout", type=float, default=3.0,
                        help="HTTP timeout in seconds (default: 3)")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")
    if args.timeout <= 0:
        parser.error("--timeout must be greater than zero")

    print("\nESP32 TRAFFIC LED CALIBRATION")
    print("-----------------------------")
    print(f"ESP32: http://{args.ip}:{args.port}")
    print("Expected wiring from your sketch:")
    for road, gpio in APPROACHES:
        print(f"  {road:12s} -> GPIO {gpio}")
    print("\nEnter = next LED | r = all LEDs OFF | q = quit")
    print("The ESP32 turns all LEDs OFF before enabling each selected LED.\n")

    try:
        check_server(args.ip, args.port, args.timeout)
        send_command(args.ip, args.port, "ALL_RED", None, args.timeout)
        print("[OK] Initial ALL_RED sent.\n")
    except RuntimeError as exc:
        print(f"[ERROR] {exc}", file=sys.stderr)
        return 1

    index = 0
    try:
        while True:
            try:
                command = input("Press Enter for next LED (r=all off, q=quit): ").strip().lower()
            except EOFError:
                print("\nInput closed; exiting.")
                break

            if command == "q":
                break
            if command == "r":
                try:
                    send_command(args.ip, args.port, "ALL_RED", None, args.timeout)
                    print("[OK] All LEDs OFF.")
                except RuntimeError as exc:
                    print(f"[ERROR] ALL_RED failed: {exc}", file=sys.stderr)
                continue
            if command:
                print("Use Enter, r, or q.")
                continue

            road, gpio = APPROACHES[index]
            try:
                body = send_command(args.ip, args.port, "GREEN", road, args.timeout)
            except RuntimeError as exc:
                print(f"[ERROR] Could not activate {road}: {exc}", file=sys.stderr)
                print("Sequence not advanced; fix the connection and press Enter to retry.")
                continue

            print(f"[ON] {road} should be GREEN (ESP32 GPIO {gpio}).")
            if body:
                print(f"     ESP32 response: {body}")
            index = (index + 1) % len(APPROACHES)

    except KeyboardInterrupt:
        print("\nInterrupted by user.")
    finally:
        try:
            send_command(args.ip, args.port, "ALL_RED", None, args.timeout)
            print("[OK] Final ALL_RED sent; all LEDs should be OFF.")
        except RuntimeError as exc:
            print(f"[WARNING] Could not send final ALL_RED: {exc}", file=sys.stderr)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
