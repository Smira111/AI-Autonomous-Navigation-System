"""
src/perception/lane_detector.py
================================
Simulated Lane Detection Module.

In a real system, this uses OpenCV to:
- Apply Gaussian blur to reduce noise
- Use Canny edge detection to find edges
- Apply Hough Transform to detect lane lines
- Compute lane center for steering correction

In simulation, this module returns a simulated lane center
based on the agent's column position in the grid.
"""

import math


class LaneDetector:
    """
    Simulated lane detection for grid-based environment.

    Models a corridor/road lane as the center columns of the grid.
    The agent should stay near the center for optimal lane keeping.
    """

    def __init__(self, grid_cols, lane_width=6):
        """
        Args:
            grid_cols  (int): Total columns in the grid
            lane_width (int): Width of the simulated lane in cells
        """
        self.grid_cols  = grid_cols
        self.lane_width = lane_width
        self.lane_center = grid_cols // 2

    def detect_lane_center(self, position):
        """
        Returns the deviation of the agent from lane center.

        Args:
            position (tuple): Current (row, col) of agent

        Returns:
            dict with lane_center, agent_col, deviation, status
        """
        _, col = position
        deviation = col - self.lane_center

        if abs(deviation) <= 1:
            status = "ON_LANE"
        elif abs(deviation) <= 3:
            status = "SLIGHT_DRIFT"
        else:
            status = "OFF_LANE"

        return {
            "lane_center": self.lane_center,
            "agent_col":   col,
            "deviation":   deviation,
            "status":      status
        }

    def get_steering_correction(self, position):
        """
        Returns steering correction value.
        Negative = steer left, Positive = steer right, 0 = straight.
        """
        lane_info = self.detect_lane_center(position)
        deviation = lane_info["deviation"]
        # Proportional correction (P-controller)
        correction = -deviation * 0.5
        return round(correction, 2)

    def is_in_lane(self, position):
        """Returns True if agent is within the lane boundaries."""
        lane_info = self.detect_lane_center(position)
        return abs(lane_info["deviation"]) <= self.lane_width // 2
