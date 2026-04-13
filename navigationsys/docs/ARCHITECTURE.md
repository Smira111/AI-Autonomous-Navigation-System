# Architecture Documentation

## System Design

The project follows a clean pipeline architecture with 4 layers:

### 1. Perception Layer
- `obstacle_detector.py` — Scans 4 directions for obstacles (simulates HC-SR04 ultrasonic sensor)
- `lane_detector.py` — Computes lane center deviation (simulates camera + Hough Transform)

### 2. Path Planning Layer
- `astar.py` — A* algorithm with Manhattan Distance heuristic
- Time complexity: O(E log V) | Space complexity: O(V)

### 3. Navigation Layer
- `agent.py` — Follows planned waypoints, tracks position history

### 4. Simulation / Visualization Layer
- `environment.py` — Pygame real-time renderer
- `visualizer.py` — Matplotlib static chart generator

## Data Flow

Grid Config → AStarPlanner.find_path() → path (list of tuples)
                                              ↓
                                    NavigationAgent(start, path)
                                              ↓
                                    environment.run_simulation(agent)
                                              ↓
                                    outputs/ (PNG, log, screenshots)

## A* Algorithm Details

f(n) = g(n) + h(n)
- g(n): actual cost from start to node n (each step = 1)
- h(n): Manhattan Distance to goal = |row_n - row_goal| + |col_n - col_goal|
- Admissible: never overestimates → guarantees optimal path
- Data structure: heapq min-heap for O(log n) priority queue operations
