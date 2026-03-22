# Quadrotor Motion Planning with Safe Corridors and Minimum Snap Trajectories

## Overview

This project implements an end-to-end motion planning pipeline for a quadrotor navigating through cluttered environments. The system integrates classical path planning, convex safe corridor generation, and trajectory optimization to produce smooth, dynamically feasible trajectories.

The entire pipeline is validated using the **PyBullet physics simulator**, enabling realistic quadrotor motion and control-based trajectory tracking.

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

5. **Quadrotor Simulation (PyBullet)**

   * Simulates quadrotor dynamics in a physics-based environment
   * Tracks the optimized trajectory using a PD controller
   * Provides real-time visualization and validation

---

## Key Features

* Collision-free path planning in cluttered environments
* Safe corridor-based trajectory constraints
* Smooth trajectory generation using minimum-snap optimization
* **Physics-based simulation using PyBullet**
* Real-time quadrotor trajectory tracking
* Visualization-ready pipeline (GIF support included)

---

## Results

### Qualitative Results

* Smooth and continuous trajectory generation
* Successful navigation through narrow passages and dense obstacles
* Stable quadrotor tracking performance
* Visual validation through PyBullet simulation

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

### 2. Create virtual environment

```bash
python3 -m venv venv
source venv/bin/activate
```

### 3. Install dependencies

```bash
pip install -r requirements.txt
```

> **Note:** Ensure that `pybullet` is installed via requirements.txt for simulation support.

---

## Usage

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
* Polynomial Trajectory Planning for Aggressive Quadrotor Flight in Dense Indoor Environments
  by Charles Richter, Adam Bry, Nicholas Roy (MIT)
* Planning Dynamically Feasible Trajectories Using Safe Flight Corridors (Liu et al., 2017)


---

## 🚀 Future Work

* Extend to full 3D trajectory planning
* Incorporate dynamic obstacles
* Improve corridor tightness and optimization constraints
* Add velocity and acceleration profiling

---

## 👤 Author

**Yash Rajauria**
MS by Research in ECE, RRC Lab
Roll No: 2025702011

---
