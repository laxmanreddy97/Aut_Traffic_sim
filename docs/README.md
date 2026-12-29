<div align="center">

# 🚦 Intelligent Adaptive Traffic Signal Control
### *Edge Intelligence for Smarter Four-Way Intersections*

**A Raspberry Pi–powered traffic-light prototype paired with a real-time Python & Pygame simulation — giving green lights to the roads that actually need them.**

[![Python](https://img.shields.io/badge/Python-3.12-3776AB?style=flat-square&logo=python&logoColor=white)](https://www.python.org/)
[![Raspberry Pi](https://img.shields.io/badge/Edge-Raspberry_Pi-C51A4A?style=flat-square&logo=raspberrypi&logoColor=white)](https://www.raspberrypi.com/)
[![Pygame](https://img.shields.io/badge/Sim-Pygame_2.6-22C55E?style=flat-square)](https://www.pygame.org/)
[![Tests](https://img.shields.io/badge/Tests-10%2F10_Passing-10B981?style=flat-square)](#quick-start)

[Hardware](#-real-world-prototype) · [Algorithm](#-how-it-thinks) · [Simulation](#-simulation-highlights) · [Results](#-measured-results) · [Demo](#-full-project-demo) · [Quick Start](#-quick-start)

<br/>

<img src="../intelligent_traffic_simulation.gif" alt="Adaptive Traffic Signal Simulation" width="100%" />

</div>

---

## Why This Project?

Fixed-time traffic lights are blind. They hold a green signal over an empty road while drivers sit queued on the next approach.

This project replaces rigid timers with **localized, fairness-aware decision-making** — built first as a **physical Raspberry Pi edge prototype**, and brought to life through a **standalone visual simulation** so anyone can see how it thinks.

| | What It Is |
| :---: | :--- |
| **🔧 Physical Prototype** | Raspberry Pi deployed at intersection level controlling four-way signals using local vehicle detections, density, FCFS ordering, and minimum green time. |
| **🧠 Adaptive Brain** | Pure-Python multi-objective scheduler balancing demand, queue length, wait time, starvation protection, and exit-road congestion. |
| **🖥️ Software Digital Twin** | Interactive Pygame simulation with realistic vehicles, live telemetry, 9 traffic scenarios, and automated fixed-time vs. adaptive benchmarks. |

---

## 🔧 Real-World Prototype

The core hardware system runs **directly at the edge on a Raspberry Pi** — no cloud required, no round-trip latency.

```mermaid
flowchart LR
    A["🚗 Vehicle\nDetection"] --> B["🍓 Raspberry Pi\nEdge Device"]
    B --> C["🧠 Adaptive\nSignal Logic"]
    C --> D["⚡ GPIO\nOutputs"]
    D --> E["🚦 Physical\n4-Way Signals"]
```

> *The physical hardware scripts and wiring live separately from this repository and remain untouched. [`simulation/controllers/edge_adapter.py`](simulation/controllers/edge_adapter.py) provides the lightweight JSON → `GPIOPhaseCommand` bridge showing how edge detections plug straight into the shared decision engine.*

---

## 🧠 How It Thinks

Every tick, the controller scores all four approaches (`NORTH`, `EAST`, `SOUTH`, `WEST`):

$$P(i) = w_d \cdot D(i) + w_q \cdot Q(i) + w_a \cdot A(i) + w_s \cdot S(i) - w_b \cdot B(i)$$

- **Density `D(i)`** — PCU-weighted traffic load *(motorcycles, cars, trucks, buses sized fairly)*
- **Queue `Q(i)`** — Vehicles actually stopped and waiting behind the line
- **FCFS `A(i)`** — Rewards vehicles that have waited longest alongside cohort average
- **Fairness `S(i)`** — Quadratic starvation shield so quiet roads never wait forever
- **Spillback `-B(i)`** — Holds back traffic heading into a jammed exit road

**Built-in Guardrails:**
- Strict **`6 s` min green** and **`28 s` max green** (no flickering, no monopolizing)
- **Early gap-out** when a lane clears out · **Dynamic extension** while a platoon flows
- **Safe clearance always:** `GREEN → YELLOW → ALL-RED → NEXT GREEN` (never two conflicting greens)

---

## 🖥️ Simulation Highlights

The software simulation is a standalone visual testbed *(distinct from the physical prototype)* built with **zero external simulators** (no SUMO):

- **Top-Down Urban Junction** — 2 lanes each way, crosswalks, grounded LED signals, and smooth Bezier turns
- **Heterogeneous Traffic** — Cars, motorcycles, buses, and trucks with IDM car-following and brake lights
- **Live Dark Telemetry Panel** — Priority breakdown bars, decision reasons, countdowns, and sparklines
- **9 Scenarios** — Balanced, Heavy North, Heavy N–S, Uneven, Peak Hour, Random, Sudden Surge, Low Density, and Downstream Congestion
- **Live Controls** — Toggle **Adaptive ↔ Fixed-Time** on the fly, scale arrivals, and tune weights in real time

---

## 📊 Measured Results

Benchmarked in the software simulation across **54 runs** (`9 scenarios × 3 seeds × 240 s each`), comparing **Fixed-Time (16 s)** vs. **Intelligent Adaptive**:

<div align="center">

| **-46.8%** | **+24.0%** | **-42.4%** | **9 / 9** |
| :---: | :---: | :---: | :---: |
| Avg wait cut *(off-peak)* | More vehicles served *(heavy N)* | Lower max wait *(heavy N–S)* | Scenarios improved |

<br/>

![Overall Performance Comparison](experiments/graphs/overall_performance_comparison.png)

</div>

<details>
<summary><b>View full 9-scenario simulation table</b></summary>
<br/>

| Scenario | Fixed Wait | Adaptive Wait | Wait Δ | Fixed Served | Adaptive Served | Served Δ |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| Equal Balanced | 42.29 s | 37.62 s | **-11.0%** | 153.0 | 167.0 | **+9.2%** |
| Heavy North | 34.78 s | 26.75 s | **-23.1%** | 129.3 | 160.3 | **+24.0%** |
| Heavy N–S Corridor | 42.51 s | 33.43 s | **-21.4%** | 143.0 | 168.3 | **+17.7%** |
| Uneven Distribution | 40.29 s | 31.36 s | **-22.2%** | 136.3 | 163.0 | **+19.6%** |
| Peak-Hour Rush | 49.35 s | 45.25 s | **-8.3%** | 165.7 | 176.7 | **+6.6%** |
| Random Fluctuating | 45.67 s | 41.78 s | **-8.5%** | 154.3 | 168.7 | **+9.3%** |
| Sudden Surge | 38.20 s | 35.13 s | **-8.0%** | 150.3 | 166.0 | **+10.4%** |
| Low-Density Off-Peak | 22.44 s | 11.95 s | **-46.8%** | 67.7 | 73.3 | **+8.4%** |
| Downstream Congestion | 46.40 s | 41.02 s | **-11.6%** | 148.3 | 159.3 | **+7.4%** |

*Raw CSVs and additional plots live in [`experiments/results/`](experiments/results/) and [`experiments/graphs/`](experiments/graphs/).*

</details>

---

## 🎬 Full Project Demo

<div align="center">

[![Watch the Complete Project Demonstration](https://img.youtube.com/vi/VIDEO_ID/maxresdefault.jpg)](YOUTUBE_URL)

*Hardware deployment + edge processing + live simulation walkthrough — YouTube link coming soon.*
<br/>
*(A local 41 s simulation recording is ready at [`videos/intelligent_traffic_simulation.mp4`](videos/intelligent_traffic_simulation.mp4).)*

</div>

---

## ⚡ Quick Start

```bash
# 1. Install dependencies
pip install -r requirements.txt

# 2. Launch the interactive simulation
python simulation/main.py

# 3. Run automated safety tests
python -m pytest tests/test_simulation.py -v
```

**Shortcuts:** `SPACE` pause · `M` Adaptive/Fixed · `N` next scenario · `[`/`]` speed · `V` overlays · `R` reset · `ESC` quit

<details>
<summary><b>Explore the project structure</b></summary>

```text
Traffic_vis/
├── simulation/            # Engine, physics, renderer, dashboard & main.py
│   └── controllers/       # Adaptive, Fixed-Time & Raspberry Pi edge adapter
├── experiments/           # 54-run benchmark script, CSVs & Matplotlib graphs
├── scripts/               # Automated MP4 demo recorder
├── tests/                 # 10 pytest safety & logic tests
├── docs/                  # Deep-dive docs & simulation GIF
└── videos/                # Local recorded simulation video
```

Looking for the full mathematical and architectural breakdown? Check [`docs/algorithm.md`](docs/algorithm.md), [`docs/architecture.md`](docs/architecture.md), and [`docs/experimental_methodology.md`](docs/experimental_methodology.md).

</details>

---

## ✨ What's Next

*Proposed future directions:* emergency-vehicle preemption · pedestrian crossing phases · protected dual-phase straight movements · multi-intersection green waves · stronger edge vision under night/rain conditions.

---

<div align="center">

**Built at the intersection of embedded systems, edge intelligence, and urban mobility.**

*Hardware prototype · Adaptive scheduling · Visual digital twin*

</div>
