# WIP / stub - SIL only, not hardware-verified, pending review
"""clustering: hardware-free LiDAR DBSCAN obstacle clustering core.

Pure functions, no ROS, no I/O -- so the geometry is unit-tested with synthetic
point sets (see test/test_clustering.py). The node wrapper
(lidar_clusterer_node.py) only does ROS plumbing around these.

Algorithm and constants are from the plan, NOT invented:
  docs/project-report.md §3.4.2 / docs/modules/perception-yolo.md
  -> DBSCAN(eps=0.3 m, min_samples=5) over the 2D LiDAR points; per cluster
     extract centroid (x,y) and a bounding box. CPU-only (sklearn), usable in
     the AI-excluded Fail-safe stage (project-report §3.5.2 level 3).
"""

import math
from dataclasses import dataclass

import numpy as np
from sklearn.cluster import DBSCAN


@dataclass
class Cluster:
    """One obstacle cluster, all in the LiDAR sensor frame (metres)."""
    cx: float          # centroid x
    cy: float          # centroid y
    min_x: float       # axis-aligned bounding box
    min_y: float
    max_x: float
    max_y: float
    count: int         # number of points in the cluster
    points: np.ndarray  # the cluster's member points, shape (count, 2)

    @property
    def width(self):   # bbox extent along x
        return self.max_x - self.min_x

    @property
    def height(self):  # bbox extent along y
        return self.max_y - self.min_y

    @property
    def range_m(self):    # straight-line distance from the sensor to the centroid
        return math.hypot(self.cx, self.cy)

    @property
    def bearing_rad(self):  # bearing of the centroid (0 = +x / straight ahead)
        return math.atan2(self.cy, self.cx)


def scan_to_xy(ranges, angle_min, angle_increment, range_min, range_max):
    """Convert a LaserScan range array to an Nx2 array of (x, y) points.

    Drops invalid returns: NaN/inf, and anything outside [range_min, range_max]
    (the sensor's own valid window, taken from the LaserScan message -- not a
    made-up clip). `ranges` is any 1-D sequence of floats.
    """
    ranges = np.asarray(ranges, dtype=float)
    n = ranges.shape[0]
    if n == 0:
        return np.empty((0, 2), dtype=float)

    angles = angle_min + np.arange(n) * angle_increment
    valid = np.isfinite(ranges) & (ranges >= range_min) & (ranges <= range_max)
    r = ranges[valid]
    a = angles[valid]
    xy = np.column_stack((r * np.cos(a), r * np.sin(a)))
    return xy


def filter_self_points(points, front_m=0.5, half_width_m=0.25, drop_rear=True):
    """Drop LiDAR returns from the vehicle body around the sensor.

    The mask removes rear points when requested and removes only the near
    vehicle-body rectangle in front of the sensor. Farther centreline obstacles
    are preserved.
    """
    points = np.asarray(points, dtype=float)
    if points.size == 0:
        return np.empty((0, 2), dtype=float)

    keep = np.ones(points.shape[0], dtype=bool)
    if drop_rear:
        keep &= points[:, 0] > 0.0
    if front_m > 0.0 and half_width_m > 0.0:
        self_box = (
            (points[:, 0] > 0.0)
            & (points[:, 0] <= front_m)
            & (np.abs(points[:, 1]) <= half_width_m)
        )
        keep &= ~self_box
    return points[keep]


def cluster_points(points, eps=0.3, min_samples=5):
    """DBSCAN-cluster an Nx2 point array into a list of Cluster.

    eps / min_samples default to the documented values (§3.4.2). DBSCAN noise
    (label -1) is discarded. Returns clusters sorted nearest-first by centroid
    range, so a downstream consumer sees the closest obstacle first.
    """
    points = np.asarray(points, dtype=float)
    if points.shape[0] < min_samples:
        return []  # cannot form even one core cluster

    labels = DBSCAN(eps=eps, min_samples=min_samples).fit_predict(points)

    clusters = []
    for label in set(labels):
        if label == -1:
            continue  # noise
        pts = points[labels == label]
        cx, cy = pts.mean(axis=0)
        clusters.append(Cluster(
            cx=float(cx), cy=float(cy),
            min_x=float(pts[:, 0].min()), min_y=float(pts[:, 1].min()),
            max_x=float(pts[:, 0].max()), max_y=float(pts[:, 1].max()),
            count=int(pts.shape[0]),
            points=pts,
        ))

    clusters.sort(key=lambda c: c.range_m)
    return clusters
