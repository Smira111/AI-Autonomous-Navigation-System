"""
src/navigation/agent.py
=======================
Navigation Agent.

The agent follows the planned path step by step.
It represents the autonomous vehicle/robot in the simulation.
"""

from src.utils.logger import Logger


class NavigationAgent:
    """
    Autonomous navigation agent that follows a pre-planned path.

    In a real system, this module would:
    - Read sensor data (LiDAR, camera)
    - Re-plan if new obstacles are detected
    - Send motor commands to hardware

    In simulation, it steps through the A* path.
    """

    def __init__(self, start, path):
        """
        Args:
            start (tuple): Starting (row, col)
            path  (list):  List of (row, col) waypoints from A*
        """
        self.start      = start
        self.path       = path
        self.position   = start
        self.path_index = 0
        self.logger     = Logger()
        self.history    = [start]

        self.logger.log(f"Agent initialized at {start}. Path has {len(path)} waypoints.")

    def step(self):
        """
        Move the agent one step along the path.
        Returns True if move was made, False if already at goal.
        """
        if self.reached_goal():
            return False

        self.path_index += 1
        if self.path_index < len(self.path):
            self.position = self.path[self.path_index]
            self.history.append(self.position)
            self.logger.log(f"Agent moved to {self.position}")
            return True

        return False

    def reached_goal(self):
        """Check if agent has reached the final waypoint."""
        return self.path_index >= len(self.path) - 1

    def get_progress(self):
        """Return progress as a percentage."""
        if len(self.path) == 0:
            return 100.0
        return (self.path_index / (len(self.path) - 1)) * 100

    def get_remaining_steps(self):
        """Return number of steps left to goal."""
        return max(0, len(self.path) - 1 - self.path_index)

    def reset(self):
        """Reset agent to start position."""
        self.position   = self.start
        self.path_index = 0
        self.history    = [self.start]
        self.logger.log("Agent reset to start.")
