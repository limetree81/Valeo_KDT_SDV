# WIP / stub - SIL only, not hardware-verified, pending review
"""occupancy_grid: hardware-free log-odds Bayesian occupancy grid core.

Pure logic, no ROS, no I/O -- unit-tested with synthetic point sets (see
test/test_occupancy_grid.py). The node wrapper (occupancy_grid_node.py) only
does ROS plumbing around this.

Algorithm and constants are from the plan, NOT invented:
  docs/project-report.md §3.4.4 / docs/modules/perception-yolo.md
  -> "LiDAR 스캔마다 셀(5cm) 점유 확률을 로그-오즈 베이지안으로 갱신하고 Ray
     Casting으로 자유 공간도 갱신한다(점유 +0.85, 자유 −0.40, 클리핑
     [−5.0,+5.0])". CPU-only, usable in the AI-excluded Fail-safe stage.

Frame caveat (확인 필요)
------------------------
Log-odds accumulates evidence ACROSS scans, which is only correct in a FIXED
frame. This core integrates points in whatever frame the caller supplies. The
node integrates in the LiDAR frame, so cross-scan accumulation is valid only
while the sensor is static; for a moving robot the integration frame must come
from localization (odom/map TF, 금경훈's domain) -- deferred, see the node
docstring.
"""

import numpy as np


def bresenham(r0, c0, r1, c1):
    """Integer cells on the line from (r0,c0) to (r1,c1), inclusive.

    Standard Bresenham; used for ray casting the free space between the sensor
    cell and each beam endpoint cell.
    """
    cells = []
    dr = abs(r1 - r0)
    dc = abs(c1 - c0)
    sr = 1 if r0 < r1 else -1
    sc = 1 if c0 < c1 else -1
    err = dc - dr
    r, c = r0, c0
    while True:
        cells.append((r, c))
        if r == r1 and c == c1:
            break
        e2 = 2 * err
        if e2 > -dr:
            err -= dr
            c += sc
        if e2 < dc:
            err += dc
            r += sr
    return cells


class LogOddsGrid:
    """Square log-odds grid centred on the sensor origin.

    grid[row, col]: row indexes +y, col indexes +x; cell (centre,centre) is the
    sensor. Log-odds 0 = unknown (p=0.5).
    """

    def __init__(self, size_m=10.0, resolution=0.05,
                 l_occ=0.85, l_free=-0.40, clip=5.0):
        self.resolution = float(resolution)
        self.size_cells = int(round(size_m / resolution))
        # OccupancyGrid origin = bottom-left corner, sensor at grid centre.
        self.origin_m = -0.5 * self.size_cells * self.resolution
        self.l_occ = float(l_occ)
        self.l_free = float(l_free)
        self.clip = float(clip)
        self.grid = np.zeros((self.size_cells, self.size_cells), dtype=float)
        # 관측된 셀 마스크: log-odds가 우연히 0.0으로 합산돼도(균형 free/occupied)
        # 미관측(unknown)으로 오분류하지 않도록, 실제 관측 여부를 따로 기록한다.
        self.touched = np.zeros((self.size_cells, self.size_cells), dtype=bool)

    def world_to_cell(self, x, y):
        col = int((x - self.origin_m) / self.resolution)
        row = int((y - self.origin_m) / self.resolution)
        return row, col

    def in_bounds(self, row, col):
        return 0 <= row < self.size_cells and 0 <= col < self.size_cells

    def _bump(self, row, col, delta):
        v = self.grid[row, col] + delta
        # clip to [-clip, +clip] (docs §3.4.4)
        self.grid[row, col] = max(-self.clip, min(self.clip, v))
        self.touched[row, col] = True

    def integrate_scan(self, points_xy, sensor_xy=(0.0, 0.0)):
        """Ray-cast each beam: cells before the endpoint -> free, endpoint -> occupied.

        Out-of-bounds cells are skipped (endpoint beyond the grid window still
        clears the free cells it crosses inside the window, but marks no hit).
        """
        sr, sc = self.world_to_cell(*sensor_xy)
        for x, y in points_xy:
            er, ec = self.world_to_cell(x, y)
            ray = bresenham(sr, sc, er, ec)
            for r, c in ray[:-1]:
                if self.in_bounds(r, c):
                    self._bump(r, c, self.l_free)
            r, c = ray[-1]
            if self.in_bounds(r, c):
                self._bump(r, c, self.l_occ)

    def to_occupancy(self):
        """log-odds -> nav_msgs/OccupancyGrid data: 0..100, unknown (==0) -> -1.

        Returned as a row-major (row 0 first) int8 array, matching the
        OccupancyGrid data layout (origin at the min-x/min-y corner).
        """
        p = 1.0 - 1.0 / (1.0 + np.exp(self.grid))   # log-odds -> probability
        occ = np.round(p * 100.0).astype(np.int8)
        occ[~self.touched] = -1                      # never observed -> unknown
        return occ
