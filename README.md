# Quadrotor Motion Planning with Safe Corridors and Minimum Snap Trajectories

## Overview

This project implements an end-to-end motion planning pipeline for a quadrotor navigating through cluttered environments. The system integrates classical path planning, convex safe corridor generation, and trajectory optimization to produce smooth, dynamically feasible trajectories.

The pipeline ensures collision-free navigation while maintaining trajectory smoothness using minimum-snap optimization.

---

## Pipeline Architecture

1. **Grid-based Path Planning (A*)**

   * Computes an initial collision-free path
   * Works in a discretized environment

2. **Path Reduction**

   * Removes redundant waypoints
   * Produces a simplified and efficient path

3. **Safe Corridor Generation**

   * Constructs convex regions (ellipsoidal corridors)
   * Ensures safe trajectory space around obstacles

4. **Minimum Snap Trajectory Optimization**

   * Generates smooth polynomial trajectories
   * Minimizes higher-order derivatives (snap)
   * Ensures dynamic feasibility

5. **Quadrotor Simulation**

   * Tracks the optimized trajectory using a PD controller
   * Simulated in PyBullet

---

## Key Features

* Collision-free path planning in cluttered environments
* Safe corridor-based trajectory constraints
* Smooth trajectory generation using minimum-snap optimization
* Real-time quadrotor simulation
* Visualization-ready pipeline (GIF support included)

---

## Results

### Qualitative Results

* Smooth and continuous trajectory generation
* Successful navigation through narrow passages and dense obstacles
* Stable quadrotor tracking performance
* Visual validation through simulation

### Quantitative Results

* Reduced path waypoints: ~13
* Number of safe corridors: ~12
* Total trajectory time: ~22.4 seconds
* Collision rate: 0%
* Success rate: 100% (goal reached successfully)

---

## Simulation Output

> Simulation GIF will be added soon

---

## Installation

### 1. Clone the repository

```bash
git clone git@github.com:YashRajauria/RPNProject_Yash-.git
cd RPNProject_Yash-
```

### Create virtual environment

```bash
python3 -m venv venv
source venv/bin/activate
```

### Install dependencies

```bash
pip install -r requirements.txt
```

---

##Usage

Run the main simulation:

```bash
python src/main.py
```

The output (GIF when enabled) will be saved to:

```bash
~/Desktop/simulation.gif
```

---

## Project Structure

```
RPN_Project/
│── src/
│   ├── main.py
│   ├── planning/
│   ├── trajectory/
│   ├── simulation/
│   └── map/
│
│── requirements.txt
│── README.md
```

---

## References

* Minimum Snap Trajectory Generation — Mellinger & Kumar
* Safe Flight Corridors for Quadrotors
* A* Path Planning — LaValle

---

## Future Work

* Extend to full 3D trajectory planning
* Incorporate dynamic obstacles
* Improve corridor tightness and optimization constraints
* Add velocity and acceleration profiling

---

## Author

**Yash Rajauria**
MS By Research in ECE, RRC Lab , 2025702011

---
