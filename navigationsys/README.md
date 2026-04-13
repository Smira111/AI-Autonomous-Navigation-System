# AI-Based Autonomous Navigation System

![Python](https://img.shields.io/badge/Python-3.10+-blue)
![Algorithm](https://img.shields.io/badge/Algorithm-A*%20Path%20Planning-green)
![Simulation](https://img.shields.io/badge/Simulation-Pygame%202D-orange)
![Status](https://img.shields.io/badge/Status-Complete-brightgreen)
![License](https://img.shields.io/badge/License-MIT-yellow)

> AI-powered autonomous navigation system where a virtual agent navigates from start to goal on a 2D grid, avoiding obstacles in real-time using the **A\* path planning algorithm** — visualized with **Pygame**.

---

## Project Overview

This project simulates an autonomous navigation system — the kind of technology used by **Tesla, Waymo, Amazon Robotics, and Boston Dynamics** — entirely in software, with no hardware required.

A virtual agent (robot) is placed on a 20×20 grid map. It must travel from a **Start** position to a **Goal** position while detecting and avoiding 30 strategically placed obstacles. The AI computes the optimal path using A* and executes it step by step in a real-time animated simulation.

---

## Problem Statement

How can an autonomous agent navigate from point A to B in an environment with static obstacles, finding the **shortest safe path** without human intervention?

---

## Industry Relevance

| Company | Application |
|---------|-------------|
| Tesla / Waymo | Self-driving car path planning |
| Amazon Robotics | Warehouse robot navigation |
| Boston Dynamics | Hazardous environment exploration |
| DJI / Zipline | Drone autonomous flight paths |
| Swiggy / Nuro | Last-mile delivery robots |
| NVIDIA Isaac | Robot simulation and AI training |

---

## Tech Stack

| Tool | Purpose |
|------|---------|
| Python 3.10 | Core programming language |
| Pygame | Real-time 2D simulation and rendering |
| NumPy | Grid computation |
| Matplotlib | Static path visualization charts |
| OpenCV | Future: real camera integration |

---

## Architecture

```
INPUT (Grid + Start + Goal + Obstacles)
        │
        ▼
PERCEPTION MODULE (obstacle_detector.py)
Simulated sensor scanning — 4-direction proximity detection
        │
        ▼
PATH PLANNING MODULE (astar.py)
A* Algorithm │ Heuristic: Manhattan Distance
Finds optimal collision-free path
        │
        ▼
NAVIGATION MODULE (agent.py)
Follows path waypoints step by step
        │
        ▼
SIMULATION (environment.py)
Pygame window │ Agent animation │ Stats panel │ Auto-screenshots
        │
        ▼
OUTPUT (PNG charts │ Screenshots │ Log file)
```

---

## Folder Structure

```
AI-Autonomous-Navigation-System/
├── main.py                        # Entry point
├── requirements.txt
├── .gitignore
├── README.md
├── simulation/
│   └── environment.py             # Pygame renderer
├── src/
│   ├── path_planning/astar.py     # A* algorithm
│   ├── navigation/agent.py        # Navigation agent
│   ├── perception/
│   │   ├── obstacle_detector.py   # Sensor simulation
│   │   └── lane_detector.py       # Lane keeping
│   └── utils/
│       ├── visualizer.py          # Matplotlib charts
│       └── logger.py              # Event logging
├── notebooks/
│   └── path_planning_demo.ipynb   # Interactive demo
└── outputs/                       # Auto-generated results
```

---

## Quick Start

```bash
# 1. Clone the repo
git clone https://github.com/YOUR_USERNAME/AI-Autonomous-Navigation-System
cd AI-Autonomous-Navigation-System

# 2. Create and activate virtual environment
python -m venv venv
venv\Scripts\activate        # Windows
# source venv/bin/activate   # Mac/Linux

# 3. Install dependencies
pip install -r requirements.txt

# 4. Run the simulation
python main.py

# 5. (Optional) Run static visualization only
python src/utils/visualizer.py
```

---

## How to Run

| Command | Action |
|---------|--------|
| `python main.py` | Full Pygame simulation |
| `python src/utils/visualizer.py` | Matplotlib path chart only |
| `jupyter notebook` | Open interactive notebook demo |

**Keyboard controls during simulation:**
- `P` — Pause / Resume
- `S` — Save screenshot
- `ESC` — Exit

---

## Results

| Metric | Value |
|--------|-------|
| Grid Size | 20×20 (400 cells) |
| Obstacles | 30 |
| Path Length | 35 steps |
| Nodes Explored | 292 |
| Algorithm | A* with Manhattan Distance |
| Simulation FPS | 60 |

---

## Screenshots

> Add your screenshots here after running the project

```
![Simulation Demo](images/demo_simulation.png)
![Path Planning Chart](outputs/path_visualization.png)
![Goal Reached](outputs/goal_reached.png)
```

---

## Simulation Workflow

1. Grid initializes with obstacles, start (S), and goal (G)
2. A* computes the optimal path (35 steps, 292 nodes explored)
3. Pygame window opens — dark background, colored grid
4. Yellow agent circle moves step by step following the cyan trail
5. Right panel shows live stats: step count, progress bar, position, time
6. "GOAL REACHED!" message appears in green when complete
7. Screenshot auto-saved to `outputs/goal_reached.png`

---

## Future Improvements

- [ ] Real-time camera input with OpenCV
- [ ] YOLO object detection integration (YOLOv8)
- [ ] ROS (Robot Operating System) node wrapper
- [ ] CARLA 3D city simulator version
- [ ] Deep Q-Network (DQN) reinforcement learning agent
- [ ] Dynamic/moving obstacle avoidance
- [ ] SLAM (Simultaneous Localization and Mapping)
- [ ] Multi-agent coordination
- [ ] Flask IoT dashboard for live telemetry
- [ ] Drone 3D navigation extension

---

## Learning Outcomes

- A* path planning algorithm and admissible heuristics
- Modular software architecture for AI systems
- Pygame real-time simulation and event handling
- Perception module design (obstacle/lane detection)
- Python project structure for industry-level repositories
- Git workflow and GitHub portfolio building

---

## Author

**[Your Name]**
- GitHub: [@your-username](https://github.com/your-username)
- LinkedIn: [linkedin.com/in/your-profile](https://linkedin.com/in/your-profile)

---

*Built as a portfolio project demonstrating autonomous navigation concepts used in self-driving vehicles and robotics.*
