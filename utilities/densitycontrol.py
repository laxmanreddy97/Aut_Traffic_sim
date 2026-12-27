
#!/usr/bin/env python3
"""
Real-time occupancy-based adaptive traffic signal controller.

Input:
    Live occupancy percentages from the camera-processing pipeline.

Key rules:
    1. A road with zero occupancy must never receive green.
    2. If all roads have zero occupancy, remain ALL_RED.
    3. MAX_RED prioritizes only roads with active occupancy.
    4. Green duration is constrained by MIN_GREEN and MAX_GREEN.
    5. Use yellow and all-red clearance when changing from a green phase.

Software simulation only. Not for direct control of physical traffic lights.
"""

import math
import time
from typing import Optional

ROADS = [
    "approach_1",
    "approach_2",
    "approach_3",
    "approach_4",
]

# ---------------------------------------------------------
# CONFIGURATION: all times are in seconds
# ---------------------------------------------------------

MIN_GREEN = 5.0
MAX_GREEN = 20.0
YELLOW_TIME = 3.0
ALL_RED_TIME = 1.0
MAX_RED = 60.0

# Occupancy must be greater than this threshold to count as demand.
# Set to 0.0 to accept any positive measured occupancy.
MIN_OCCUPANCY = 0.0

# Optimization weights; they should sum to 1.
DEMAND_WEIGHT = 0.65
WAIT_WEIGHT = 0.35


class TrafficSignalController:
    """Demand-responsive controller driven by live road occupancy."""

    def __init__(self) -> None:
        now = time.monotonic()

        self.phase: str = "ALL_RED"
        self.current_road: Optional[str] = None
        self.pending_road: Optional[str] = None

        self.phase_started: float = now
        self.green_duration: float = MIN_GREEN

        self.last_densities: dict[str, float] = {
            road: 0.0 for road in ROADS
        }

        # A waiting timer runs only while a road has active demand
        # and is not currently receiving green.
        self.waiting_since: dict[str, Optional[float]] = {
            road: None for road in ROADS
        }

        self.last_switch_reason: str = "Startup: no detected demand"

    @staticmethod
    def _clamp(value: float, low: float, high: float) -> float:
        return max(low, min(high, value))

    def _has_demand(self, road: str) -> bool:
        return self.last_densities[road] > MIN_OCCUPANCY

    def _wait_seconds(self, road: str, now: float) -> float:
        # Empty roads do not accumulate waiting priority.
        if not self._has_demand(road):
            return 0.0

        started = self.waiting_since[road]
        if started is None:
            return 0.0

        return max(0.0, now - started)

    def _priority(self, road: str, now: float) -> float:
        """Score active traffic using occupancy and waiting time."""
        if not self._has_demand(road):
            return 0.0

        demand = self.last_densities[road] / 100.0
        waiting = min(self._wait_seconds(road, now) / MAX_RED, 1.0)

        return (
            DEMAND_WEIGHT * demand
            + WAIT_WEIGHT * waiting
        )

    def _choose_next_road(
        self,
        now: float,
        exclude: Optional[str] = None,
    ) -> Optional[str]:
        """
        Select an occupied road only.

        An empty road is never selected, regardless of its previous
        waiting time or MAX_RED status.
        """
        candidates = [
            road
            for road in ROADS
            if road != exclude and self._has_demand(road)
        ]

        if not candidates:
            return None

        # Starvation protection applies only to occupied roads.
        overdue = [
            road
            for road in candidates
            if self._wait_seconds(road, now) >= MAX_RED
        ]

        if overdue:
            return max(
                overdue,
                key=lambda road: self._wait_seconds(road, now),
            )

        return max(
            candidates,
            key=lambda road: self._priority(road, now),
        )

    def _optimal_green_duration(self, road: str) -> float:
        """
        Baseline occupancy-responsive green duration.

        Higher occupancy -> longer green, bounded by timing constraints.
        """
        density = self.last_densities[road] / 100.0

        duration = MIN_GREEN + density * (MAX_GREEN - MIN_GREEN)

        return self._clamp(duration, MIN_GREEN, MAX_GREEN)

    def _start_green(self, road: str, now: float) -> None:
        # Safety guard: never start green for an empty road.
        if not self._has_demand(road):
            self.phase = "ALL_RED"
            self.current_road = None
            self.pending_road = None
            self.phase_started = now
            self.last_switch_reason = "Green blocked: no detected demand"
            return

        self.current_road = road
        self.pending_road = None
        self.phase = "GREEN"
        self.phase_started = now

        self.green_duration = self._optimal_green_duration(road)
        self.waiting_since[road] = None

    def update(
        self,
        densities: dict[str, float],
        now: Optional[float] = None,
    ) -> dict:
        """
        Update the controller once per camera-processing iteration.

        densities:
            Dictionary mapping each road to its live occupancy percentage.
        now:
            Optional monotonic time, useful for tests.
        """
        if now is None:
            now = time.monotonic()

        # 1. Sanitize incoming live occupancy values.
        previous_densities = dict(self.last_densities)

        for road in ROADS:
            try:
                value = float(densities.get(road, 0.0))
                if not math.isfinite(value):
                    value = 0.0
            except (TypeError, ValueError):
                value = 0.0

            self.last_densities[road] = self._clamp(
                value, 0.0, 100.0
            )

        # 2. Maintain waiting timers according to current demand.
        for road in ROADS:
            has_demand = self._has_demand(road)
            had_demand = (
                previous_densities[road] > MIN_OCCUPANCY
            )

            if not has_demand:
                # Empty roads have no active waiting demand.
                self.waiting_since[road] = None

            elif not had_demand:
                # Start a fresh waiting timer when traffic appears.
                if road != self.current_road:
                    self.waiting_since[road] = now

        elapsed = max(0.0, now - self.phase_started)

        # -----------------------------------------------------
        # PHASE 1: ALL RED
        # -----------------------------------------------------
        if self.phase == "ALL_RED":
            # No detected traffic: keep every signal red.
            if not any(self._has_demand(r) for r in ROADS):
                self.current_road = None
                self.pending_road = None
                self.last_switch_reason = "All roads empty: remain ALL_RED"

            elif elapsed >= ALL_RED_TIME:
                # Choose using the latest occupancy and wait values.
                next_road = self._choose_next_road(now)

                if next_road is not None:
                    self._start_green(next_road, now)
                    self.last_switch_reason = (
                        "Selected occupied road by optimization priority"
                    )

        # -----------------------------------------------------
        # PHASE 2: GREEN
        # -----------------------------------------------------
        elif self.phase == "GREEN":
            current = self.current_road

            if current is None:
                self.phase = "ALL_RED"
                self.phase_started = now
                self.last_switch_reason = "Invalid green state: recover"

            elif not self._has_demand(current):
                # Current road became empty: terminate its green service.
                self.waiting_since[current] = None
                self.pending_road = self._choose_next_road(
                    now, exclude=current
                )

                self.phase = "YELLOW"
                self.phase_started = now
                self.last_switch_reason = (
                    "Current road empty: ending green"
                )

            else:
                # Only occupied roads can trigger maximum-red urgency.
                overdue_roads = [
                    road
                    for road in ROADS
                    if road != current
                    and self._has_demand(road)
                    and self._wait_seconds(road, now) >= MAX_RED
                ]

                green_duration_reached = (
                    elapsed >= self.green_duration
                )
                max_green_reached = elapsed >= MAX_GREEN
                max_red_urgency = bool(overdue_roads)

                should_switch = (
                    green_duration_reached
                    or max_green_reached
                    or max_red_urgency
                )

                if should_switch:
                    next_road = self._choose_next_road(
                        now, exclude=current
                    )

                    if next_road is not None:
                        # Current road loses green and begins waiting
                        # only if it still has detected traffic.
                        if self._has_demand(current):
                            self.waiting_since[current] = now
                        else:
                            self.waiting_since[current] = None

                        self.pending_road = next_road
                        self.phase = "YELLOW"
                        self.phase_started = now

                        if max_red_urgency:
                            self.last_switch_reason = (
                                "Maximum-red urgency: occupied road waiting"
                            )
                        elif max_green_reached:
                            self.last_switch_reason = (
                                "Maximum green constraint reached"
                            )
                        else:
                            self.last_switch_reason = (
                                "Occupancy-based green duration completed"
                            )

                    else:
                        # No other occupied road is waiting.
                        # Keep this road green if it still has demand,
                        # but never exceed MAX_GREEN.
                        if max_green_reached:
                            self.phase = "YELLOW"
                            self.phase_started = now
                            self.pending_road = None
                            self.waiting_since[current] = now
                            self.last_switch_reason = (
                                "Maximum green reached; no other road occupied"
                            )

        # -----------------------------------------------------
        # PHASE 3: YELLOW
        # -----------------------------------------------------
        elif self.phase == "YELLOW":
            if elapsed >= YELLOW_TIME:
                self.phase = "ALL_RED"
                self.phase_started = now

                # Do not blindly use pending_road here.
                # It may have become empty during the yellow phase.
                self.last_switch_reason = (
                    "Yellow completed; checking live occupancy"
                )

        # 3. Return current state and diagnostics.
        priorities = {
            road: round(self._priority(road, now), 3)
            for road in ROADS
        }

        waiting_times = {
            road: round(self._wait_seconds(road, now), 1)
            for road in ROADS
        }

        return {
            "phase": self.phase,
            "green_road": (
                self.current_road
                if self.phase == "GREEN"
                else None
            ),
            "yellow_road": (
                self.current_road
                if self.phase == "YELLOW"
                else None
            ),
            "pending_road": self.pending_road,
            "green_duration_seconds": round(
                self.green_duration, 1
            ),
            "occupancy_percent": dict(self.last_densities),
            "priority": priorities,
            "waiting_seconds": waiting_times,
            "switch_reason": self.last_switch_reason,
            "constraints": {
                "min_green_seconds": MIN_GREEN,
                "max_green_seconds": MAX_GREEN,
                "max_red_threshold_seconds": MAX_RED,
                "yellow_seconds": YELLOW_TIME,
                "all_red_seconds": ALL_RED_TIME,
                "min_occupancy_percent": MIN_OCCUPANCY,
            },
        }
