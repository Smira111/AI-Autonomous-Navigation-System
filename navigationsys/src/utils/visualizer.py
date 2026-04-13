"""
src/utils/visualizer.py
========================
Static Visualization using Matplotlib.

Generates path planning charts that can be saved as PNG images
for GitHub documentation and README screenshots.

Run this standalone: python src/utils/visualizer.py
"""

import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
import numpy as np
import sys
import os

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '../../'))

from src.path_planning.astar import AStarPlanner


def create_grid_visualization(grid, path, start, goal, obstacles, save_path="outputs/path_visualization.png"):
    """
    Creates a professional Matplotlib visualization of the navigation path.

    Args:
        grid      (list): 2D grid
        path      (list): List of (row, col) waypoints
        start     (tuple): Start position
        goal      (tuple): Goal position
        obstacles (list): List of obstacle positions
        save_path (str): Where to save the PNG
    """
    rows = len(grid)
    cols = len(grid[0])

    fig, axes = plt.subplots(1, 2, figsize=(16, 8))
    fig.patch.set_facecolor('#1a1a2e')

    # --- Left plot: Grid with path ---
    ax = axes[0]
    ax.set_facecolor('#16213e')

    # Build color map
    color_grid = np.zeros((rows, cols, 3))
    for r in range(rows):
        for c in range(cols):
            color_grid[r, c] = [0.12, 0.15, 0.25]  # Free cell

    # Obstacles
    for (r, c) in obstacles:
        color_grid[r, c] = [0.9, 0.4, 0.1]

    # Path
    for (r, c) in path:
        if (r, c) != start and (r, c) != goal:
            color_grid[r, c] = [0.0, 0.7, 0.7]

    # Start
    color_grid[start[0], start[1]] = [0.2, 0.8, 0.3]
    # Goal
    color_grid[goal[0], goal[1]]   = [0.9, 0.2, 0.2]

    ax.imshow(color_grid, aspect='equal', interpolation='nearest')

    # Draw grid lines
    for x in range(cols + 1):
        ax.axvline(x - 0.5, color='#2a2a4a', linewidth=0.5)
    for y in range(rows + 1):
        ax.axhline(y - 0.5, color='#2a2a4a', linewidth=0.5)

    # Annotations
    ax.text(start[1], start[0], 'S', ha='center', va='center',
            fontsize=9, fontweight='bold', color='black')
    ax.text(goal[1], goal[0], 'G', ha='center', va='center',
            fontsize=9, fontweight='bold', color='white')

    # Path arrows
    for i in range(1, len(path)):
        pr, pc = path[i-1]
        nr, nc = path[i]
        ax.annotate("", xy=(nc, nr), xytext=(pc, pr),
                    arrowprops=dict(arrowstyle='->', color='yellow', lw=1.0))

    ax.set_title("A* Path Planning - Grid View", color='white', fontsize=14, pad=10)
    ax.set_xlabel("Column", color='#aaaaaa')
    ax.set_ylabel("Row", color='#aaaaaa')
    ax.tick_params(colors='#aaaaaa')

    # Legend
    legend_elements = [
        mpatches.Patch(color='#33cc55', label='Start (S)'),
        mpatches.Patch(color='#e63333', label='Goal (G)'),
        mpatches.Patch(color='#e06619', label='Obstacle'),
        mpatches.Patch(color='#00b3b3', label='Planned Path'),
    ]
    ax.legend(handles=legend_elements, loc='upper right',
              facecolor='#1a1a2e', labelcolor='white', fontsize=9)

    # --- Right plot: Path progress chart ---
    ax2 = axes[1]
    ax2.set_facecolor('#16213e')

    steps     = list(range(len(path)))
    rows_list = [p[0] for p in path]
    cols_list = [p[1] for p in path]

    ax2.plot(steps, rows_list, color='#00cccc', linewidth=2, label='Row position', marker='o', markersize=3)
    ax2.plot(steps, cols_list, color='#ffcc00', linewidth=2, label='Col position', marker='s', markersize=3)

    ax2.axhline(y=goal[0], color='#ff4444', linestyle='--', linewidth=1, alpha=0.7, label=f'Goal Row ({goal[0]})')
    ax2.axhline(y=goal[1], color='#ff8800', linestyle='--', linewidth=1, alpha=0.7, label=f'Goal Col ({goal[1]})')

    ax2.set_title("Navigation Progress Over Steps", color='white', fontsize=14, pad=10)
    ax2.set_xlabel("Step Number", color='#aaaaaa')
    ax2.set_ylabel("Grid Position (Row / Col)", color='#aaaaaa')
    ax2.tick_params(colors='#aaaaaa')
    ax2.spines['bottom'].set_color('#444466')
    ax2.spines['left'].set_color('#444466')
    ax2.spines['top'].set_color('#444466')
    ax2.spines['right'].set_color('#444466')
    ax2.legend(facecolor='#1a1a2e', labelcolor='white', fontsize=9)
    ax2.set_facecolor('#16213e')

    # Stats annotation
    stats_text = (
        f"Path Length: {len(path)} steps\n"
        f"Grid Size: {rows}x{cols}\n"
        f"Obstacles: {len(obstacles)}\n"
        f"Algorithm: A*\n"
        f"Start: {start} → Goal: {goal}"
    )
    ax2.text(0.02, 0.02, stats_text, transform=ax2.transAxes,
             fontsize=9, verticalalignment='bottom',
             color='#aaaaaa', bbox=dict(boxstyle='round', facecolor='#1a1a2e', alpha=0.8))

    plt.suptitle("AI-Based Autonomous Navigation System", color='white',
                 fontsize=16, fontweight='bold', y=1.01)
    plt.tight_layout()

    os.makedirs("outputs", exist_ok=True)
    plt.savefig(save_path, dpi=150, bbox_inches='tight', facecolor='#1a1a2e')
    plt.show()
    print(f"[SAVED] Visualization saved to {save_path}")


if __name__ == "__main__":
    # Standalone run - generates path visualization
    ROWS, COLS = 20, 20
    grid = [[0] * COLS for _ in range(ROWS)]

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

    for (r, c) in obstacles:
        grid[r][c] = 1

    start = (1, 1)
    goal  = (18, 18)

    planner = AStarPlanner(grid)
    path    = planner.find_path(start, goal)

    if path:
        print(f"Path found: {len(path)} steps")
        create_grid_visualization(grid, path, start, goal, obstacles)
    else:
        print("No path found!")
