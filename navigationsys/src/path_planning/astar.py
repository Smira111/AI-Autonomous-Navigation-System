"""
src/path_planning/astar.py
==========================
A* (A-Star) Path Planning Algorithm.

A* is a best-first search algorithm widely used in robotics and AI.
It finds the shortest path from start to goal while avoiding obstacles.

Heuristic used: Manhattan Distance (suitable for grid-based navigation)
Time Complexity: O(E log V) where E = edges, V = vertices
"""

import heapq
from src.utils.logger import Logger


class AStarPlanner:
    """
    A* Path Planner for 2D Grid environments.

    The grid uses 0 = free cell, 1 = obstacle.
    Movement: 4-directional (up, down, left, right)
    """

    def __init__(self, grid):
        """
        Args:
            grid (list of list): 2D grid where 0=free, 1=obstacle
        """
        self.grid   = grid
        self.rows   = len(grid)
        self.cols   = len(grid[0])
        self.logger = Logger()

    def heuristic(self, a, b):
        """
        Manhattan Distance heuristic.
        h(n) = |x1 - x2| + |y1 - y2|
        """
        return abs(a[0] - b[0]) + abs(a[1] - b[1])

    def get_neighbors(self, node):
        """
        Returns valid 4-directional neighbors of a cell.
        Skips cells outside bounds or marked as obstacles.
        """
        r, c = node
        directions = [(-1, 0), (1, 0), (0, -1), (0, 1)]  # Up, Down, Left, Right
        neighbors  = []

        for dr, dc in directions:
            nr, nc = r + dr, c + dc
            if 0 <= nr < self.rows and 0 <= nc < self.cols:
                if self.grid[nr][nc] == 0:  # Free cell
                    neighbors.append((nr, nc))

        return neighbors

    def find_path(self, start, goal):
        """
        Run A* search from start to goal.

        Args:
            start (tuple): (row, col) of start position
            goal  (tuple): (row, col) of goal position

        Returns:
            list of (row, col) tuples representing the path, or None if no path found
        """
        if self.grid[start[0]][start[1]] == 1:
            self.logger.log("ERROR: Start position is blocked!")
            return None

        if self.grid[goal[0]][goal[1]] == 1:
            self.logger.log("ERROR: Goal position is blocked!")
            return None

        # Priority queue: (f_score, node)
        open_set = []
        heapq.heappush(open_set, (0, start))

        # Track where each node came from
        came_from = {}

        # g_score[n] = cost from start to n
        g_score = {start: 0}

        # f_score[n] = g_score[n] + heuristic(n, goal)
        f_score = {start: self.heuristic(start, goal)}

        # Track visited nodes
        closed_set = set()

        nodes_explored = 0

        while open_set:
            _, current = heapq.heappop(open_set)

            if current in closed_set:
                continue

            closed_set.add(current)
            nodes_explored += 1

            # Goal reached
            if current == goal:
                path = self._reconstruct_path(came_from, current)
                self.logger.log(f"A* SUCCESS | Nodes explored: {nodes_explored} | Path length: {len(path)}")
                return path

            # Explore neighbors
            for neighbor in self.get_neighbors(current):
                if neighbor in closed_set:
                    continue

                tentative_g = g_score[current] + 1  # Cost of each step = 1

                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor]   = tentative_g
                    f_score[neighbor]   = tentative_g + self.heuristic(neighbor, goal)
                    heapq.heappush(open_set, (f_score[neighbor], neighbor))

        # No path found
        self.logger.log(f"A* FAILED | Nodes explored: {nodes_explored} | No path from {start} to {goal}")
        return None

    def _reconstruct_path(self, came_from, current):
        """Trace back from goal to start to reconstruct the path."""
        path = [current]
        while current in came_from:
            current = came_from[current]
            path.append(current)
        path.reverse()
        return path
