"""
src/perception/obstacle_detector.py
=====================================
Simulated Obstacle Detection Module.

In a real system, this uses:
- Ultrasonic sensors (HC-SR04) to measure distance to obstacles
- Camera + OpenCV for visual obstacle detection
- LiDAR for 360° point cloud scanning

In this simulation, it scans the grid around the agent and
reports nearby obstacles within a detection radius.
"""


class ObstacleDetector:
    """
    Simulated obstacle detector using grid-based proximity scanning.

    Detects obstacles within a given radius around the agent's position.
    This simulates what ultrasonic sensors or LiDAR would detect.
    """

    def __init__(self, grid, detection_radius=2):
        """
        Args:
            grid (list of list): 2D grid (0=free, 1=obstacle)
            detection_radius (int): How far (in cells) the sensor can detect
        """
        self.grid             = grid
        self.rows             = len(grid)
        self.cols             = len(grid[0])
        self.detection_radius = detection_radius

    def scan(self, position):
        """
        Scan surroundings for obstacles.

        Args:
            position (tuple): Current (row, col) of the agent

        Returns:
            dict with direction -> distance (in cells) or None if no obstacle
        """
        r, c = position
        results = {
            "front": None,
            "back":  None,
            "left":  None,
            "right": None
        }

        # Scan in each direction
        directions = {
            "front": (-1, 0),
            "back":  ( 1, 0),
            "left":  ( 0,-1),
            "right": ( 0, 1)
        }

        for direction, (dr, dc) in directions.items():
            for dist in range(1, self.detection_radius + 1):
                nr, nc = r + dr * dist, c + dc * dist
                if not (0 <= nr < self.rows and 0 <= nc < self.cols):
                    results[direction] = dist  # Wall detected
                    break
                if self.grid[nr][nc] == 1:
                    results[direction] = dist  # Obstacle detected
                    break

        return results

    def is_clear_ahead(self, position, direction="front"):
        """Check if the path directly ahead is clear."""
        scan_result = self.scan(position)
        return scan_result.get(direction) is None

    def get_obstacle_count(self, position):
        """Count how many sides have nearby obstacles."""
        scan_result = self.scan(position)
        return sum(1 for v in scan_result.values() if v is not None)

    def emergency_stop_needed(self, position):
        """
        Returns True if an obstacle is immediately adjacent (distance=1).
        Simulates an emergency brake trigger.
        """
        scan_result = self.scan(position)
        return any(v == 1 for v in scan_result.values() if v is not None)
