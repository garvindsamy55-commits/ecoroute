# EcoRoute: Energy-Aware Robot Navigation

[![Live Demo](https://img.shields.io/badge/Live%20Demo-EcoRoute%203D%20Simulator-10B981?style=for-the-badge&logo=vercel&logoColor=white)](https://eco-route-m5fs.vercel.app)

> **🚀 Live 3D Isometric Simulator:** [https://eco-route-m5fs.vercel.app](https://eco-route-m5fs.vercel.app)

An intelligent navigation framework for autonomous mobile robots (AMRs) operating in warehouse environments, designed for the subject **Artificial Intelligence for Robotics**.

---

## 1. Project Overview

Conventional shortest-path algorithms (such as standard A* or Dijkstra's algorithm) strictly minimize Euclidean or Manhattan distance. In physical autonomous robotics, however, traversing the shortest geometric line frequently incurs substantial energy overhead:
- **Sharp turns and U-turns** require decelerating the robot to zero, overcoming angular inertia via differential drive rotation, and re-accelerating.
- **Navigating in close proximity to shelves and obstacles** forces mobile robots to slow down and execute continuous micro-steering corrections.
- **Frequent acceleration-deceleration cycles** dissipate kinetic energy into motor driver heat.

**EcoRoute** introduces an energy-aware state-space search algorithm operating in $(x, y, \theta)$ space. By modeling:
1. Linear motion friction ($D$)
2. Rotational inertia and heading displacement ($T$)
3. Acceleration/deceleration transition events ($A$)
4. Obstacle-proximity safety penalties ($R$)

EcoRoute selects routes that optimize real-world operational longevity rather than pure geometric distance.

---

## 2. System Architecture

```mermaid
flowchart TD
    subgraph Input_and_Environment["Warehouse Environment Module"]
        WH[Warehouse 2D Grid] --> CF[Clearance Field Generator BFS]
        CF --> DF[Distance Transform Field]
    end

    subgraph Kinematics["Robot Movement and State Module"]
        STATE["AMR Kinematic State (x, y, theta)"]
        TURN["Rotational Pivot Evaluator"]
        ACCEL["Velocity & Acceleration Tracker"]
    end

    subgraph Energy["Energy Estimation Module"]
        W[Energy Weights: alpha, beta, gamma, delta]
        MODEL["Multi-Factor Equation: E = alpha*D + beta*T + gamma*A + delta*R"]
        W --> MODEL
        DF --> MODEL
    end

    subgraph Planners["Path Planning Algorithms"]
        ASTAR["Conventional A* Planner (2D Position Space)"]
        ECO["EcoRoute Planner (x, y, theta State Space)"]
    end

    subgraph Execution["Simulation & Evaluation"]
        SIM["Visualization & Animation Engine (HTML5/PNG)"]
        BENCH["Multi-Layout Benchmark Suite & Metrics"]
    end

    WH --> ASTAR
    WH --> ECO
    MODEL --> ECO
    STATE --> ECO
    ASTAR --> BENCH
    ECO --> BENCH
    BENCH --> SIM
```

---

## 3. Technology Stack

- **Language:** Python 3.8+ (tested on Python 3.11)
- **Scientific Computing:** NumPy
- **Plotting & Animation:** Matplotlib (Pillow writer, JSHTML)
- **Data Structures:** Python standard `heapq`, `dataclasses`, `enum`
- **Execution Environments:** Local Workstation (CLI / Python script), Google Colab

---

## 4. Project Structure

```
EcoRoute/
├── data/
│   ├── small_depot.json
│   ├── standard_aisles.json
│   ├── cluttered_maze.json
│   └── narrow_bottleneck.json
├── src/
│   ├── __init__.py
│   ├── warehouse.py          # Grid map, layouts, BFS clearance field
│   ├── robot.py              # AMR kinematics, heading (x, y, theta), motion history
│   ├── astar.py              # Baseline conventional A* planner (distance-only)
│   ├── energy_model.py       # Mathematical energy model (alpha*D + beta*T + gamma*A + delta*R)
│   ├── ecoroute.py           # Energy-aware state-space path planner
│   ├── simulation.py         # Visualizer & interactive HTML5 trajectory animation
│   └── evaluation.py         # Automated multi-environment benchmark suite
├── results/
│   ├── benchmark_charts.png
│   ├── benchmark_metrics.csv
│   ├── robot_navigation_telemetry.html
│   └── route_comparison_*.png
├── main.py                   # Master execution script
├── requirements.txt
└── README.md
```

---

## 5. Mathematical Energy Formulation

$$\Large E = \alpha D + \beta T + \gamma A + \delta R$$

Where:
- **$D$ (Linear Distance):** Manhattan or Euclidean displacement (meters / grid units).
- **$T$ (Rotational Displacement):** Normalized heading shift ($\Delta\theta / 90^\circ$).
- **$A$ (Acceleration Events):** Discrete start, stop, and pivot velocity transitions.
- **$R$ (Obstacle Proximity Penalty):** Repulsive safety penalty field:
  $$R = \sum_{t=1}^{N} \max(0, d_{\text{safe}} - d_{\text{obs}}(x_t, y_t))^2$$
- **$\alpha, \beta, \gamma, \delta$:** Tunable coefficients expressed in **Normalized Energy Units (NEU)**. Default parameters:
  - $\alpha = 1.0$ (linear translation)
  - $\beta = 2.5$ (rotational friction / pivot inertia)
  - $\gamma = 1.5$ (braking & motor re-energization)
  - $\delta = 0.8$ (tight clearance penalty)
  - $d_{\text{safe}} = 2.0$ (clearance buffer)

> **Scientific Disclaimer:** Simulated energy values are measured in Normalized Energy Units (NEU) representing dynamic mechanical work and controller actuation effort. They provide relative physical fidelity across algorithms and should not be conflated with direct electrochemical battery discharge measurements.

---

## 6. Experimental Results Summary

Actual experimental evaluation across 4 benchmark warehouse environments:

| Layout / Mission | A* Distance | A* Turns | A* Energy (NEU) | EcoRoute Dist | EcoRoute Turns | EcoRoute Energy (NEU) | Energy Savings (%) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Small Depot Benchmark** | 18.0 m | 1 | 30.6 | 18.0 m | 1 | 28.1 | **+8.2%** |
| **Standard Fulfillment Aisles** | 36.0 m | 1 | 53.4 | 36.0 m | 1 | 50.9 | **+4.7%** |
| **Dense Staggered Pods** | 34.0 m | 1 | 45.0 | 34.0 m | 2 | 45.0 | **0.0%** |
| **Narrow Bottleneck Dilemma** | 26.0 m | 3 | 51.2 | 26.0 m | 3 | 44.9 | **+12.3%** |

### Key Findings:
1. **Narrow Bottleneck Scenario:** Conventional A* navigates tightly through high-risk obstacle boundaries. EcoRoute selects pathways with higher safety margins, reducing proximity penalties and resulting in a **12.3% energy reduction**.
2. **Clearance Optimization:** In standard fulfillment aisles, EcoRoute guides the AMR along central aisle lanes rather than hugging pallet edges, reducing deceleration penalties (+4.7% to +8.2% energy savings).
3. **Algorithm Realism:** In environments where geometric shortest paths are already straight lines with high clearance (e.g. dense staggered pod corridors), EcoRoute matches A*, demonstrating robust algorithm fidelity without artificial bias.

---

## 7. How to Run Locally

### Prerequisites
```bash
python -m venv .venv
# On Windows:
.venv\Scripts\activate
# On Linux/macOS:
source .venv/bin/activate

pip install -r requirements.txt
```

### Run Demonstration & Benchmark
```bash
python main.py
```
This will:
1. Execute baseline A* and EcoRoute on warehouse environments.
2. Simulate AMR navigation with orientation tracking.
3. Save comparison figures and interactive telemetry animation to `results/`.
4. Run multi-environment benchmarks and export `benchmark_metrics.csv` and `benchmark_charts.png`.

---

## 8. Google Colab Execution

To run in Google Colab, copy the single-file notebook or execute:
```python
# Clone or upload repository
!git clone https://github.com/your-username/EcoRoute.git
%cd EcoRoute
!pip install -r requirements.txt

# Run main script
!python main.py

# Display interactive HTML5 animation directly in Colab cell:
from IPython.display import HTML
HTML(filename="results/robot_navigation_telemetry.html")
```
