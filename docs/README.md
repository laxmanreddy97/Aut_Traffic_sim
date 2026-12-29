
# Intelligent Adaptive Traffic Signal Control Using Edge Intelligence

![Python](https://img.shields.io/badge/Python-3.12-3776AB?style=for-the-badge&logo=python&logoColor=white)
![Raspberry Pi](https://img.shields.io/badge/Edge_Device-Raspberry_Pi-C51A4A?style=for-the-badge&logo=raspberrypi&logoColor=white)
![Pygame](https://img.shields.io/badge/Simulation-Pygame_2.6-22C55E?style=for-the-badge)
![NumPy](https://img.shields.io/badge/NumPy-Data_&_Math-013243?style=for-the-badge&logo=numpy&logoColor=white)
![Pandas](https://img.shields.io/badge/Pandas-Analysis-150458?style=for-the-badge&logo=pandas&logoColor=white)
![Matplotlib](https://img.shields.io/badge/Matplotlib-Visualization-11557C?style=for-the-badge)
![pytest](https://img.shields.io/badge/Tests-pytest-0A9EDC?style=for-the-badge&logo=pytest&logoColor=white)

Conventional fixed-time traffic signals assign identical, predetermined green durations to every road regardless of real-time demand. On real urban intersections, however, traffic is rarely uniform: one arterial approach often builds long queues while a cross-street sits nearly empty, wasting green time and increasing delays, fuel use, and driver frustration.

This project addresses that problem through **edge intelligence** — processing local traffic observations directly at the intersection to allocate green signals adaptively, fairly, and safely. It combines two complementary components:

1. **A physically deployed Raspberry Pi hardware prototype** that performs localized traffic-light control using real-time vehicle-detection input, vehicle density, First-Come-First-Served (FCFS) scheduling, and minimum green-time enforcement.
2. **A separate, modular software traffic simulation** built in Python and Pygame to visualize the intersection behavior, evaluate the multi-objective adaptive control algorithm under diverse traffic scenarios, and benchmark it against conventional fixed-time round-robin control.

---

## Real-World Implementation and Hardware Deployment

This project goes beyond software modeling: a physical automatic traffic-light control prototype has been developed and deployed using a **Raspberry Pi** acting as the intersection-level edge computing device.

> **Repository scope note:** The physical Raspberry Pi deployment codebase, wiring setup, and hardware-specific sensor/GPIO drivers are maintained separately from this repository and are left unmodified. Within this repository, [`simulation/controllers/edge_adapter.py`](simulation/controllers/edge_adapter.py) provides the hardware-agnostic bridge (`RaspberryPiEdgeAdapter` and `GPIOPhaseCommand`) illustrating how periodic JSON telemetry from the edge device maps directly onto the shared `AdaptiveController` decision engine.

### Hardware Architecture

The physical prototype treats a four-way intersection as four independently monitored and controlled approaches (`NORTH`, `EAST`, `SOUTH`, `WEST`):

- **Edge Computing Unit — Raspberry Pi:** Executes local traffic analysis, signal-state scheduling, timing enforcement, and phase-safety transitions without relying on cloud servers.
- **Traffic Input Interface:** Supplies periodic per-approach vehicle-detection information (e.g., vehicle counts, occupancy/density estimates, and waiting indicators from edge detection sensors or a camera-based detector).
- **Signal Control Interface:** Maps the controller's logical `RED`, `YELLOW`, and `GREEN` states for each approach to GPIO-compatible boolean output states (as represented by `GPIOPhaseCommand.pin_states` for `RPi.GPIO` / `gpiozero` style drivers).
- **Physical Traffic Signal Outputs:** Four independent road signals operating under exclusive green phasing so conflicting approaches never receive green simultaneously.

*(Exact Raspberry Pi board revision, camera/sensor model numbers, and physical GPIO pin mappings are kept in the standalone hardware deployment and are intentionally not assumed here.)*

### Edge Processing & Deployment Workflow

On the edge device, each control cycle follows a localized closed-loop pipeline:

```text
Traffic Input (Per-Approach Vehicle Detections)
        │
        ▼
Edge Processing on Raspberry Pi (Telemetry Parsing & Normalization)
        │
        ▼
Traffic Analysis (Density, Queue State, Wait Time, Fairness)
        │
        ▼
Adaptive Signal Decision (Exclusive Phase & Safe Timing Logic)
        │
        ▼
Physical Traffic Signal Control (GPIO LED Phase Outputs)
```

In this repository's shared edge interface (`simulation/controllers/edge_adapter.py`):
1. `telemetry_to_snapshots(payload)` converts JSON-style per-approach telemetry (`vehicle_count`, `pcu_density`, `queue_length`, `max_wait_time`, `avg_wait_time`, `downstream_occupancy`, `approaching`) into normalized `ApproachSnapshot` objects.
2. `AdaptiveController.step(snapshots, dt, timestamp)` evaluates priorities, enforces safety timing rules, and computes the next `SignalState`.
3. `decide(...)` returns an immutable `GPIOPhaseCommand` containing `active_approach`, `stage`, `remaining_sec`, human-readable `reason`, and per-approach `{red, yellow, green}` boolean pin states.

```mermaid
flowchart LR
    IN["Per-Approach Traffic Input\n(Vehicle Detections)"] --> RPI["Raspberry Pi\nEdge Device"]
    RPI --> PARSE["Telemetry Normalization\n(ApproachSnapshot)"]
    PARSE --> LOGIC["Adaptive Decision Engine\n(AdaptiveController)"]
    LOGIC --> CMD["GPIO Phase Mapping\n(GPIOPhaseCommand)"]
    CMD --> SIG["Physical 4-Way\nTraffic Signals"]
```

### Why Edge Intelligence?

| Advantage | Relevance to Intersection Control |
| :--- | :--- |
| **Localized Processing** | Traffic decisions are computed right at the intersection using only pure Python logic with minimal CPU/memory overhead. |
| **Reduced Cloud Dependence** | Signal operation continues uninterrupted without requiring continuous internet connectivity or remote inference servers. |
| **Low-Latency Decisions** | Eliminates round-trip network delays between traffic observation and signal-state updates. |
| **Real-Time Suitability** | Fixed-interval polling/stepping aligns naturally with physical timing constraints (`GREEN`, `YELLOW`, `ALL_RED`). |
| **Modular Scalability** | Each intersection operates as an autonomous node; inter-intersection coordination can be layered on later without redesigning local control. |

**Implemented vs. Proposed:**
- *Currently implemented:* Local Raspberry Pi-based adaptive single-intersection control (physical prototype) and a hardware-agnostic Python adapter sharing the multi-objective decision engine with the software simulation.
- *Proposed future enhancements:* Multi-intersection coordination, emergency-vehicle preemption, pedestrian-signal integration, and richer vision-based density estimation pipelines.

---

## Intelligent Traffic Signal Decision-Making

Rather than selecting the next green road using vehicle count alone, the adaptive controller in [`simulation/controllers/adaptive.py`](simulation/controllers/adaptive.py) evaluates all four approaches simultaneously using a normalized multi-objective priority function:

$$P(i) = w_d \cdot D(i) + w_q \cdot Q(i) + w_a \cdot A(i) + w_s \cdot S(i) - w_b \cdot B(i)$$

All terms are normalized to $[0, 1]$ so weights reflect clear relative influence. Default weights configured in [`simulation/config.py`](simulation/config.py) are:

| Factor | Term | Role in Decision-Making | Default Weight |
| :--- | :---: | :--- | :---: |
| **Vehicle Density** | $D(i)$ | PCU-weighted occupancy (`motorcycle=0.4`, `car=1.0`, `truck=1.8`, `bus=2.2`) normalized against approach capacity (`18.0 PCU`). Larger vehicles count proportionally more than small ones. | `wd = 0.28` |
| **Queue Length** | $Q(i)$ | Count of slow/stopped vehicles waiting upstream of the stop line, normalized against queue capacity (`16` vehicles). | `wq = 0.24` |
| **FCFS Waiting Time** | $A(i)$ | Combines oldest waiting vehicle (`65%`) and mean approach wait (`35%`), scaled by `fcfs_horizon = 45 s`. Ensures earlier-arriving traffic gains steadily higher service priority alongside density. | `wa = 0.26` |
| **Starvation Prevention** | $S(i)$ | Stays `0` below `24 s`, ramps quadratically between `24 s` and `55 s`, and reaches `1.0` at `55 s`. Prevents low-density roads from being starved by busy arterials. | `ws = 0.34` |
| **Downstream Congestion** | $B(i)$ | Weighted occupancy of the receiving exit road(s) targeted by queued vehicles on approach $i$. Penalizes granting green when vehicles have nowhere to clear, reducing spillback into the intersection box. | `wb = 0.25` |

### How the Factors Interact

1. **Minimum Green Time (`6.0 s`) & Maximum Green Time (`28.0 s`):** Once an approach turns green, it cannot switch away before `min_green` (preventing rapid oscillation), and it cannot monopolize the junction past `max_green` if another approach is waiting.
2. **FCFS Working Alongside Density:** A dense newly formed platoon does not permanently override a single vehicle that has been waiting longer — both $D(i)$/$Q(i)$ and $A(i)$ contribute directly to $P(i)$, and FCFS oldest wait breaks ties.
3. **Fairness Without Peak-Hour Thrashing:** When a waiting road reaches the hard starvation threshold (`55 s`), a preemption override triggers **only** if that road is genuinely much more starved than the active approach (`wait >= active_max_wait + 15 s`). During heavy symmetric congestion where all four roads are queued, a platoon-discharge service floor (`min(planned_green, 0.75 * max_green)`) prevents cutting off discharging platoons prematurely and wasting time in clearance phases.
4. **Adaptive Green-Time Allocation & Dynamic Extension:** Starting green time scales with demand and estimated queue discharge time (within `[6 s, 28 s]`), scaled down if the exit road is heavily occupied. At the end of planned green, if vehicles are still approaching within the `2.6 s` gap-out window, downstream is clear, and the active priority stays within the hysteresis margin (`0.08`) of the best competitor, green extends in `+2.0 s` steps up to `max_green`.
5. **Early Gap-Out:** If an active approach clears completely after `min_green` while another road has demand, the controller switches early instead of wasting green on empty asphalt.
6. **Signal Safety:** Exclusive single-approach phasing guarantees that at most one approach holds `GREEN` or `YELLOW` at any moment. Every phase change strictly follows:
   `GREEN → YELLOW (3.0 s) → ALL_RED (2.0 s) → NEXT GREEN`.

### Signal Allocation Flowchart

```mermaid
flowchart TD
    A["Collect ApproachSnapshot (N, E, S, W)"] --> B["Compute P(i) = wd·D + wq·Q + wa·A + ws·S - wb·B"]
    B --> C{"Stage == GREEN?"}
    C -- "No (YELLOW / ALL_RED)" --> D["Advance safety clearance timer"]
    D --> E{"Timer expired?"}
    E -- "YELLOW -> ALL_RED" --> F["Set all approaches RED"]
    E -- "ALL_RED -> GREEN" --> G["Activate next approach with allocated green G(i)"]
    E -- "No" --> Z["Emit SignalState"]
    C -- "Yes" --> H{"elapsed < min_green (6 s)?"}
    H -- "Yes" --> Z
    H -- "No" --> I{"elapsed >= max_green OR\nStarvation Override past floor?"}
    I -- "Yes" --> J["Select highest-priority waiting road -> enter YELLOW"]
    I -- "No" --> K{"Active approach empty OR\nDownstream spillback guard?"}
    K -- "Yes (others waiting)" --> J
    K -- "No" --> L{"elapsed >= planned_green?"}
    L -- "No" --> Z
    L -- "Yes" --> M{"Gap vehicle approaching AND clear exit\nAND P_active + 0.08 >= P_best_other?"}
    M -- "Yes" --> N["Extend planned_green (+2.0 s, <= max_green)"]
    M -- "No" --> J
    F --> Z
    G --> Z
    J --> Z
    N --> Z
```

### Decision Loop Pseudocode

```python
for approach in [NORTH, EAST, SOUTH, WEST]:
    P[approach] = (
        wd * D[approach]
        + wq * Q[approach]
        + wa * A[approach]      # FCFS (0.65 * oldest_wait + 0.35 * mean_wait) / horizon
        + ws * S[approach]      # quadratic starvation ramp (soft=24 s, hard=55 s)
        - wb * B[approach]      # destination-weighted downstream exit occupancy
    )

if stage in (YELLOW, ALL_RED):
    advance_safe_clearance_sequence()
else:
    if elapsed < min_green:
        keep_current_green()
    elif elapsed >= max_green and other_approaches_waiting:
        begin_yellow_switch_to(select_next_approach(P, starvation_override))
    elif starvation_override_due(elapsed, active, others):
        begin_yellow_switch_to(most_starved_approach)
    elif (active_empty or downstream_severely_blocked) and other_approaches_waiting:
        begin_yellow_switch_to(select_next_approach(P))
    elif elapsed >= planned_green:
        if can_extend(gap_vehicle, downstream_ok, hysteresis=0.08):
            planned_green = min(max_green, planned_green + 2.0)
        elif other_approaches_waiting:
            begin_yellow_switch_to(select_next_approach(P))
```

---

## Software-Based Traffic Simulation

To visually demonstrate, stress-test, and benchmark the traffic-control algorithm across repeatable conditions, a **separate software-based simulation** was developed in Python and Pygame (no external simulator such as SUMO required).

> **Hardware vs. Simulation Distinction:** The software simulation is a standalone demonstration and evaluation environment. Features such as probabilistic multi-vehicle generation, IDM car-following physics, live Pygame dashboard sparklines, quadratic Bezier turning paths, and synthetic downstream exit bottlenecks exist in the **software simulation** to evaluate the decision-making principles; they are not claims of additional hardware sensors or features deployed on the physical Raspberry Pi prototype.

### Simulation Capabilities (Verified in Source Code)

- **Four-Way Urban Intersection ([`road_network.py`](simulation/road_network.py)):** Right-hand traffic geometry with two incoming and two outgoing lanes per road (inner lane: straight/left; outer lane: straight/right), stop lines, crosswalks, double-yellow medians, dashed lane dividers, and smooth quadratic Bezier turning curves.
- **Heterogeneous Vehicles ([`vehicle_factory.py`](simulation/vehicle_factory.py)):** Cars, motorcycles, transit buses, and trucks with distinct lengths, widths, PCU values, acceleration/deceleration limits, discharge headways, and randomized driver variation.
- **Realistic Motion & Safety ([`physics.py`](simulation/physics.py)):** Intelligent Driver Model (IDM) longitudinal car-following, yellow-light dilemma-zone braking, exit-lane merge spacing, junction-box clearance waiting, and a strict hard no-overlap guard.
- **Dynamic Traffic Scenarios ([`traffic_generator.py`](simulation/traffic_generator.py)):** Reproducible inhomogeneous Poisson arrival generator supporting 9 scenarios:
  - `equal` — Equal balanced demand (`18` veh/min per approach)
  - `heavy_one` — Heavy North approach (`N=42`, `E=8`, `S=10`, `W=8`)
  - `heavy_two` — Heavy N–S corridor (`N=34`, `S=32`, `E=9`, `W=9`)
  - `uneven` — Asymmetric urban mix (`N=32`, `E=20`, `S=12`, `W=6`)
  - `peak_hour` — Sinusoidal rush-hour waves with increased bus share (`12%`)
  - `random` — Stochastic rate shifts every `20 s` per approach
  - `sudden_surge` — East surge wave (`×3.5` during `[20 s, 65 s]`)
  - `low_density` — Sparse off-peak traffic (`4–6` veh/min per approach)
  - `downstream_congestion` — Periodic South exit bottleneck testing spillback control
- **Live Telemetry & Interactive Controls ([`renderer.py`](simulation/renderer.py), [`dashboard.py`](simulation/dashboard.py)):** Real-time Pygame dashboard showing active phase countdown, decision reason, per-approach vehicle counts, queues, PCU density, avg/max wait, downstream occupancy, stacked priority breakdown bars, sparklines, live Fixed-Time vs. Adaptive toggle, pause/resume, reset, speed (`0.5×`–`8×`), scenario switcher, overlay modes (`INFO` / `DEBUG` / `OFF`), arrival-rate scaling, and tunable priority weight steppers.
- **Automated Verification ([`tests/test_simulation.py`](tests/test_simulation.py)):** 10 pytest tests covering path geometry, exclusive green safety, valid phase transitions, min/max green enforcement, starvation preemption, downstream penalty ordering, zero same-lane overlaps, seed determinism, all 9 scenarios, and the `RaspberryPiEdgeAdapter` contract.

### Simulation Benchmark Summary (Software Experiments Only)

All values below are measured from the **software simulation** using [`experiments/run_experiments.py`](experiments/run_experiments.py) — mean of **3 reproducible seeds (`42`, `101`, `202`)**, **`240 s` per run (`54` total headless runs)**, comparing `Fixed-Time (16 s green)` against `Intelligent Adaptive`. Full datasets are stored in [`experiments/results/`](experiments/results/) and charts in [`experiments/graphs/`](experiments/graphs/).

| Scenario | Fixed Avg Wait (s) | Adaptive Avg Wait (s) | Avg Wait Δ | Fixed Max Wait (s) | Adaptive Max Wait (s) | Fixed Served | Adaptive Served | Served Δ | Fixed Avg Queue | Adaptive Avg Queue |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| **Equal Balanced** | 42.29 | 37.62 | **-11.0%** | 122.93 | 82.80 | 153.0 | 167.0 | **+9.2%** | 40.91 | 37.02 |
| **Heavy North Approach** | 34.78 | 26.75 | **-23.1%** | 119.95 | 73.60 | 129.3 | 160.3 | **+24.0%** | 24.84 | 22.69 |
| **Heavy N–S Corridor** | 42.51 | 33.43 | **-21.4%** | 131.80 | 75.97 | 143.0 | 168.3 | **+17.7%** | 35.27 | 31.25 |
| **Uneven Distribution** | 40.29 | 31.36 | **-22.2%** | 114.25 | 84.77 | 136.3 | 163.0 | **+19.6%** | 31.50 | 27.80 |
| **Peak-Hour Rush** | 49.35 | 45.25 | **-8.3%** | 132.57 | 86.93 | 165.7 | 176.7 | **+6.6%** | 50.08 | 47.34 |
| **Random Fluctuating** | 45.67 | 41.78 | **-8.5%** | 126.08 | 82.63 | 154.3 | 168.7 | **+9.3%** | 44.23 | 41.22 |
| **Sudden Surge Wave** | 38.20 | 35.13 | **-8.0%** | 124.47 | 78.75 | 150.3 | 166.0 | **+10.4%** | 34.68 | 33.27 |
| **Low-Density Off-Peak** | 22.44 | 11.95 | **-46.8%** | 62.63 | 40.33 | 67.7 | 73.3 | **+8.4%** | 8.04 | 4.16 |
| **Downstream Congestion** | 46.40 | 41.02 | **-11.6%** | 122.10 | 94.62 | 148.3 | 159.3 | **+7.4%** | 43.62 | 40.66 |

*(In `downstream_congestion`, Adaptive increased rising-edge crossings of the 72% exit-occupancy threshold from `3.3` to `7.0` because it discharged `+11` additional vehicles per 4-minute run into the same throttled exit lane while still reducing average and maximum wait times. See [`experiments/results/improvement_summary.csv`](experiments/results/improvement_summary.csv) and [`docs/experimental_methodology.md`](docs/experimental_methodology.md) for details.)*

![Software Simulation Performance Comparison](experiments/graphs/overall_performance_comparison.png)

---

## Live Simulation Demonstration

![Adaptive Traffic Signal Simulation](docs/images/traffic-simulation.gif)

This animated preview shows the software-based four-way traffic simulation in action: heterogeneous vehicles (cars, motorcycles, buses, and trucks) arriving across North, East, South, and West approaches, forming queues at red signals, clearing safely through straight and turning paths on green, and triggering real-time adaptive signal decisions, priority score updates, and telemetry sparklines on the monitoring dashboard.

---

## Complete Project Demonstration

[![Watch the Complete Project Demonstration](https://img.youtube.com/vi/VIDEO_ID/maxresdefault.jpg)](YOUTUBE_URL)

> **Video link pending upload:** Once the demonstration video is uploaded to YouTube, replace `VIDEO_ID` and `YOUTUBE_URL` above with the actual YouTube video ID and link.

The full demonstration video showcases the complete project — covering the real-world physical hardware implementation, Raspberry Pi edge deployment, and the interactive software-based traffic simulation.

*(A local software simulation capture is also included in this repository at [`videos/intelligent_traffic_simulation.mp4`](videos/intelligent_traffic_simulation.mp4), 41.0 s, 1440×860 @ 24 FPS, H.264.)*

---

## System Architecture

The physical deployment architecture and software simulation architecture are intentionally kept separate and communicate through a common controller interface.

### A. Physical Implementation Architecture

```mermaid
flowchart TB
    subgraph Field["Intersection Environment"]
        V["Incoming Vehicles\n(North / East / South / West)"]
        TL["Physical Four-Way\nTraffic Lights (R / Y / G)"]
    end

    subgraph Edge["Raspberry Pi Edge Device"]
        IN["Traffic Information\nInput / Detection"]
        ADP["Edge Adapter Interface\n(RaspberryPiEdgeAdapter)"]
        CTL["Adaptive Signal Controller\n(FCFS · Density · Min Green · Fairness)"]
        GPIO["GPIO Phase Output\n(GPIOPhaseCommand)"]
    end

    V --> IN
    IN --> ADP
    ADP --> CTL
    CTL --> GPIO
    GPIO --> TL
```

### B. Software Simulation Architecture

```mermaid
flowchart LR
    subgraph Engine["Headless Simulation Engine (simulation/engine.py)"]
        TG["TrafficGenerator\n(9 Probabilistic Scenarios)"]
        VF["VehicleFactory\n(Car, Bike, Bus, Truck)"]
        RN["RoadNetwork\n(Geometry & Bezier Paths)"]
        PH["Physics\n(IDM + Signal + Conflicts)"]
        TM["TrafficMonitor\n(Snapshots & Metrics)"]
    end

    subgraph Control["Controllers (simulation/controllers/)"]
        BASE["SignalController ABC"]
        AD["AdaptiveController"]
        FX["FixedTimeController"]
    end

    subgraph Output["Visualization & Evaluation"]
        REN["JunctionRenderer\n(Pygame 2D)"]
        DASH["DashboardPanel\n(Live Controls & Sparklines)"]
        EXP["run_experiments.py\n(CSVs & Matplotlib)"]
        VID["record_demo.py\n(MP4 Capture)"]
    end

    TG --> VF --> PH
    RN --> PH
    PH --> TM
    TM --> BASE
    BASE --- AD
    BASE --- FX
    BASE --> PH
    Engine --> REN
    Engine --> DASH
    Engine --> EXP
    Engine --> VID
```

---

## Technologies and Components

| Category | Technologies / Components |
| :--- | :--- |
| **Hardware Components** | Raspberry Pi edge device, four-way physical traffic signal outputs (LEDs), vehicle-detection input hardware *(maintained in separate physical deployment)* |
| **Programming Languages** | Python 3.12 |
| **Core Software Libraries** | NumPy, Pandas, Pillow |
| **Edge / Processing Logic** | Pure-Python telemetry normalization and multi-objective adaptive scheduling (`simulation/controllers/adaptive.py`, `edge_adapter.py`) |
| **Simulation & Visualization** | Pygame 2.6, Matplotlib, imageio, imageio-ffmpeg |
| **Testing & Tooling** | pytest, Git / GitHub, Mermaid diagrams |

---

## Repository Structure

```text
Traffic_vis/
├── README.md                                  # Complete project documentation
├── requirements.txt                           # Python dependencies
├── docs/
│   ├── algorithm.md                           # Mathematical formulation & control flowcharts
│   ├── architecture.md                        # Layered architecture & Raspberry Pi integration
│   └── experimental_methodology.md            # Benchmark protocol, scenarios & metrics
├── simulation/
│   ├── __init__.py
│   ├── config.py                              # Geometry, vehicle specs, weights, UI constants
│   ├── models.py                              # Enums, Vehicle, ApproachSnapshot, SignalState
│   ├── road_network.py                        # 4-way geometry, stop lines, Bezier turn paths
│   ├── vehicle_factory.py                     # Car, motorcycle, bus & truck generator
│   ├── traffic_generator.py                   # Poisson arrival generator & 9 scenarios
│   ├── physics.py                             # IDM car-following, stopping & overlap safety
│   ├── monitoring.py                          # Real-time telemetry & cumulative metrics
│   ├── engine.py                              # Headless fixed-timestep SimulationEngine
│   ├── renderer.py                            # Pygame top-down intersection renderer
│   ├── dashboard.py                           # Live telemetry dashboard & controls
│   ├── main.py                                # CLI & GUI entry point
│   └── controllers/
│       ├── __init__.py
│       ├── base.py                            # Hardware-agnostic SignalController ABC
│       ├── fixed_time.py                      # Conventional 16 s round-robin baseline
│       ├── adaptive.py                        # Multi-objective adaptive controller
│       └── edge_adapter.py                    # Raspberry Pi JSON -> GPIO command adapter
├── experiments/
│   ├── run_experiments.py                     # Multi-seed benchmark & Matplotlib generator
│   ├── results/
│   │   ├── improvement_summary.csv            # Adaptive vs Fixed % deltas per scenario
│   │   ├── per_approach_metrics.csv           # Road-wise breakdown across seeds
│   │   ├── raw_runs.csv                       # All 54 individual simulation runs
│   │   ├── scenario_comparison_summary.csv    # Mean metrics per scenario & controller
│   │   └── time_series_traces.csv             # 5 s time-series traces (seed 42)
│   └── graphs/
│       ├── delay_and_downstream.png
│       ├── fairness_and_stability.png
│       ├── overall_performance_comparison.png
│       ├── roadwise_performance.png
│       └── time_series_evolution.png
├── scripts/
│   └── record_demo.py                         # Captures live simulation to MP4
├── tests/
│   └── test_simulation.py                     # 10 unit & integration safety tests
└── videos/
    └── intelligent_traffic_simulation.mp4     # 41 s recorded simulation demo (H.264)
```

---

## Installation and Execution

### Prerequisites

- **For the software simulation:** Python `3.10+` (developed and tested on Python `3.12`) and `pip` on Windows, macOS, or Linux. No GPU or SUMO installation required.
- **For physical hardware deployment:** A Raspberry Pi configured with the standalone hardware project's sensor/input scripts and physical traffic-light LED connections.

### Clone the Repository

```bash
git clone <YOUR_REPOSITORY_URL>
cd Traffic_vis
```

### Install Dependencies

```bash
pip install -r requirements.txt
```

### Run the Software Simulation

```bash
# Launch interactive GUI (Adaptive control, Uneven scenario, 1x speed)
python simulation/main.py

# Optional: choose mode, scenario, and speed
python simulation/main.py --mode fixed --scenario heavy_one --speed 2

# Optional: run headless without opening a window
python simulation/main.py --headless --mode adaptive --scenario uneven --duration 240 --seed 42
```

Available `--scenario` options: `equal`, `heavy_one`, `heavy_two`, `uneven`, `peak_hour`, `random`, `sudden_surge`, `low_density`, `downstream_congestion`.

**In-app controls:** `SPACE` pause/resume · `M` switch Adaptive/Fixed-Time live · `N` next scenario · `[` / `]` speed (`0.5×–8×`) · `V` toggle overlays (`INFO` / `DEBUG` / `OFF`) · `R` reset · `ESC` quit.

### Run Tests, Experiments, and Video Capture

```bash
# Run automated safety & controller test suite
python -m pytest tests/test_simulation.py -v

# Re-run full 54-run benchmark (exports CSVs + PNG graphs)
python -u experiments/run_experiments.py

# Regenerate Matplotlib graphs only from existing CSVs
python experiments/run_experiments.py --graphs-only

# Re-record videos/intelligent_traffic_simulation.mp4 from the live simulation
python scripts/record_demo.py
```

### Hardware Deployment (Raspberry Pi)

The physical Raspberry Pi deployment runs independently from its own hardware-specific scripts (sensor acquisition + `RPi.GPIO`/`gpiozero` output wiring) and is **not** modified by running the software simulation.

To reuse this repository's shared adaptive decision engine on the Raspberry Pi without pulling in Pygame or Matplotlib, import `RaspberryPiEdgeAdapter` from `simulation.controllers.edge_adapter`:

```python
from simulation.controllers.edge_adapter import RaspberryPiEdgeAdapter

adapter = RaspberryPiEdgeAdapter()
payload = {
    "NORTH": {"vehicle_count": 9, "pcu_density": 10.5, "queue_length": 7, "max_wait_time": 12.0, "downstream_occupancy": 0.1},
    "EAST":  {"vehicle_count": 2, "pcu_density": 2.0,  "queue_length": 1, "max_wait_time": 3.0,  "downstream_occupancy": 0.0},
    "SOUTH": {"vehicle_count": 4, "pcu_density": 4.2,  "queue_length": 3, "max_wait_time": 18.0, "downstream_occupancy": 0.0},
    "WEST":  {"vehicle_count": 1, "pcu_density": 1.0,  "queue_length": 1, "max_wait_time": 5.0,  "downstream_occupancy": 0.0},
}
cmd = adapter.decide(payload, dt=0.5, timestamp=1.0)
# cmd.pin_states -> {"NORTH": {"red": False, "yellow": False, "green": True}, ...}
```

---

## Project Significance

This project bridges theoretical traffic-control concepts and practical edge deployment:

- **Intelligent Transportation Systems (ITS):** Replaces rigid timers with multi-objective, fairness-aware signal scheduling.
- **Edge Intelligence:** Demonstrates that meaningful adaptive control can run locally on a low-power Raspberry Pi without cloud dependency.
- **Adaptive Traffic Management:** Balances throughput against tail waiting time and starvation prevention across asymmetric demand.
- **Real-World IoT Engineering:** Clean separation between sensor input, decision logic, and GPIO actuation makes the system testable in software before touching live hardware.
- **Resource-Efficient Smart-City Building Block:** Uses lightweight pure-Python decision logic that is interpretable, auditable, and easy to deploy at isolated urban junctions.

---

## Future Scope

The following items are **proposed future improvements** and are not yet implemented:

- **Advanced Vehicle Detection:** Stronger edge computer-vision models for reliable counting and classification across night, rain, and occluded conditions.
- **Emergency Vehicle Prioritization:** Priority green corridors triggered by ambulance, fire, or police detection.
- **Pedestrian-Aware Signal Management:** Dedicated crosswalk demand detection and safe pedestrian crossing phases.
- **Protected Dual-Phase Movements:** Allowing compatible opposing straight movements (e.g., North–South straight simultaneously) to increase peak intersection capacity.
- **Multi-Intersection Coordination:** Linking neighboring edge nodes to form arterial green waves and reduce network-wide spillback.
- **Improved Density & Wait Estimation:** Richer queue-length tracking and real-time vehicle-arrival prediction directly on the edge device.
- **Expanded Field Validation:** Logging real intersection metrics from the physical Raspberry Pi deployment for direct comparison against simulation benchmarks.

---

## Conclusion

By pairing a **physically deployed Raspberry Pi edge prototype** with a **reproducible, interactive Python/Pygame simulation**, this project demonstrates an end-to-end engineering approach to adaptive traffic signal control. The shared decision engine balances vehicle density, queue length, FCFS waiting time, minimum/maximum green limits, starvation prevention, and downstream congestion awareness — while keeping safety transitions strict and hardware integration clean. Together, the physical prototype and software testbed provide a practical foundation for intelligent, localized urban traffic management.
