#!/usr/bin/env python3
import math
import numpy as np

def bresenham(x0, y0, x1, y1):
    """Return the grid cells on a line from (x0, y0) to (x1, y1), inclusive."""
    cells = []
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    step_x = 1 if x1 > x0 else -1
    step_y = 1 if y1 > y0 else -1
    error = dx - dy
    x, y = x0, y0
    while True:
        cells.append((x, y))
        if x == x1 and y == y1:
            break
        double_error = 2 * error
        if double_error > -dy:
            error -= dy
            x += step_x
        if double_error < dx:
            error += dx
            y += step_y
    return cells


class OccupancyGridMapper:

    L_OCC = 0.85
    L_FREE = -0.40
    L_MIN = -4.0
    L_MAX = 4.0

    def __init__(self, resolution=0.05, size_m=30.0, max_range=3.5,
                 beam_step=4):
        """Create an empty map centered on the odom origin (robot start)."""
        self.resolution = resolution
        self.width = int(round(size_m / resolution))
        self.height = self.width
        self.origin_x = -size_m / 2.0
        self.origin_y = -size_m / 2.0
        self.max_range = max_range
        self.beam_step = beam_step
        self.log_odds = np.zeros((self.height, self.width))

    def update(self, robot_x, robot_y, robot_yaw, scan,
               lidar_yaw_offset, lidar_x_offset=0.0):
        """Mark cells along each beam free and each beam's hit occupied."""
        lidar_x = robot_x + lidar_x_offset * math.cos(robot_yaw)
        lidar_y = robot_y + lidar_x_offset * math.sin(robot_yaw)
        start = self.world_to_cell(lidar_x, lidar_y)
        if start is None:
            return

        for i in range(0, len(scan.ranges), self.beam_step):
            r = scan.ranges[i]
            if math.isnan(r) or r < scan.range_min:
                continue

            # No return (inf) still means the path is free up to max_range
            hit = math.isfinite(r) and r < self.max_range
            length = r if hit else self.max_range

            angle = (robot_yaw + lidar_yaw_offset
                     + scan.angle_min + i * scan.angle_increment)
            end = self.world_to_cell(lidar_x + length * math.cos(angle),
                                     lidar_y + length * math.sin(angle),
                                     clamp=True)

            cells = bresenham(start[0], start[1], end[0], end[1])
            for col, row in cells[:-1]:
                self.add_evidence(col, row, self.L_FREE)
            last_col, last_row = cells[-1]
            self.add_evidence(last_col, last_row,
                              self.L_OCC if hit else self.L_FREE)

    def add_evidence(self, col, row, amount):
        """Add log-odds to one cell, clamped to [L_MIN, L_MAX]."""
        value = self.log_odds[row, col] + amount
        self.log_odds[row, col] = min(max(value, self.L_MIN), self.L_MAX)

    def world_to_cell(self, x, y, clamp=False):
        """Convert world meters to (col, row); None if off-map and not clamped."""
        col = int(math.floor((x - self.origin_x) / self.resolution))
        row = int(math.floor((y - self.origin_y) / self.resolution))
        if clamp:
            col = min(max(col, 0), self.width - 1)
            row = min(max(row, 0), self.height - 1)
        elif not (0 <= col < self.width and 0 <= row < self.height):
            return None
        return col, row

    def to_occupancy_data(self):
        """Return map as OccupancyGrid values: -1 unknown, 0 free, 100 occupied."""
        probability = 1.0 - 1.0 / (1.0 + np.exp(self.log_odds))
        data = np.round(probability * 100).astype(np.int8)
        data[self.log_odds == 0] = -1
        return data.reshape(-1)