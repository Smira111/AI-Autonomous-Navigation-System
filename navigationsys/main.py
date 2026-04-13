"""
AI-Based Autonomous Navigation System
=====================================
Main entry point for the simulation.
Integrates all modules: environment, perception, path planning, navigation, visualization.

Author: [Your Name]
GitHub: [Your GitHub URL]
"""

import sys
import os

# Add src to path
sys.path.insert(0, os.path.join(os.path.dirname(__file__), 'src'))

from simulation.environment import NavigationEnvironment
from src.path_planning.astar import AStarPlanner
from src.navigation.agent import NavigationAgent
from src.utils.logger import Logger

def main():
    print("=" * 60)
    print("  AI-Based Autonomous Navigation System")
    print("  Initializing simulation...")
    print("=" * 60)

    logger = Logger()

    # Initialize environment
    env = NavigationEnvironment(
        grid_rows=20,
        grid_cols=20,
        cell_size=40,
        fps=10
    )

    # Set start and goal
    start = (1, 1)
    goal  = (18, 18)

    # Place obstacles
    obstacles = [
        (3, 3), (3, 4), (3, 5),
        (7, 2), (7, 3), (7, 4), (7, 5),
        (5, 10), (6, 10), (7, 10), (8, 10),
        (10, 5), (10, 6), (10, 7),
        (12, 12), (13, 12), (14, 12), (14, 13), (14, 14),
        (15, 8), (16, 8), (16, 9),
        (2, 15), (3, 15), (4, 15), (4, 16),
        (9, 16), (9, 17), (10, 17),
        (17, 3), (17, 4), (18, 4),
    ]

    env.setup(start, goal, obstacles)

    # Path planning
    print("\n[PATH PLANNER] Running A* algorithm...")
    planner = AStarPlanner(env.grid)
    path = planner.find_path(start, goal)

    if path is None:
        print("[ERROR] No path found! Check obstacle placement.")
        return

    print(f"[PATH PLANNER] Path found! Steps: {len(path)}")
    logger.log_path(path)

    # Navigation agent
    agent = NavigationAgent(start, path)

    # Run simulation
    print("\n[SIMULATION] Starting visual simulation... Close window to exit.")
    env.run_simulation(agent)

    print("\n[DONE] Simulation complete. Check outputs/ folder for saved results.")


if __name__ == "__main__":
    main()
