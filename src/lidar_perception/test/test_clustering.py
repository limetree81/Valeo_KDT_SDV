# WIP / stub - SIL only, not hardware-verified, pending review
"""Hardware-free unit tests for the LiDAR DBSCAN clustering core.

Synthetic point sets only -- no ROS spin, no real LiDAR. Covers: LaserScan ->
xy conversion (including invalid-return filtering), single/two-cluster DBSCAN
separation, noise rejection, centroid & bbox extraction, the documented
constants (§3.4.2 eps=0.3, min_samples=5), and nearest-first ordering.
"""

import math

import numpy as np
import pytest

from lidar_perception import clustering


# --- scan_to_xy -----------------------------------------------------------

def test_scan_to_xy_basic_geometry():
    # one return straight ahead (angle 0) at 2 m, one at +90 deg at 3 m
    ranges = [2.0, 3.0]
    xy = clustering.scan_to_xy(ranges, 0.0, math.pi / 2, 0.1, 10.0)
    assert xy.shape == (2, 2)
    assert xy[0] == pytest.approx([2.0, 0.0], abs=1e-9)
    assert xy[1] == pytest.approx([0.0, 3.0], abs=1e-9)


def test_scan_to_xy_drops_invalid_returns():
    # inf, nan, below range_min, above range_max all dropped; one valid kept.
    # The kept return is beam index 4, so its angle is 4*increment = 0.4 rad --
    # the angle must follow the original beam index, not the post-filter index.
    ranges = [float("inf"), float("nan"), 0.05, 99.0, 1.0]
    xy = clustering.scan_to_xy(ranges, 0.0, 0.1, 0.1, 10.0)
    assert xy.shape == (1, 2)
    assert xy[0] == pytest.approx([math.cos(0.4), math.sin(0.4)], abs=1e-9)


def test_scan_to_xy_empty():
    xy = clustering.scan_to_xy([], 0.0, 0.1, 0.1, 10.0)
    assert xy.shape == (0, 2)


# --- filter_self_points ---------------------------------------------------

def test_filter_self_points_drops_rear_and_near_vehicle_box():
    pts = np.array([
        [-1.0, 0.0],   # rear
        [0.3, 0.0],    # vehicle body box
        [0.3, 0.3],    # near but outside body half-width
        [2.0, 0.0],    # far centreline obstacle
    ])
    filtered = clustering.filter_self_points(
        pts, front_m=0.5, half_width_m=0.25, drop_rear=True)
    np.testing.assert_allclose(filtered, np.array([[0.3, 0.3], [2.0, 0.0]]))


def test_filter_self_points_can_keep_rear_when_configured():
    pts = np.array([[-1.0, 0.0], [0.3, 0.0], [2.0, 0.0]])
    filtered = clustering.filter_self_points(
        pts, front_m=0.5, half_width_m=0.25, drop_rear=False)
    np.testing.assert_allclose(filtered, np.array([[-1.0, 0.0], [2.0, 0.0]]))


# --- cluster_points -------------------------------------------------------

def _blob(cx, cy, n=8, spread=0.05, seed=0):
    """A tight deterministic blob of n points around (cx, cy)."""
    rng = np.random.default_rng(seed)
    return np.column_stack((
        cx + rng.uniform(-spread, spread, n),
        cy + rng.uniform(-spread, spread, n),
    ))


def test_single_cluster_centroid_and_bbox():
    pts = _blob(2.0, 1.0, n=10, spread=0.05, seed=1)
    clusters = clustering.cluster_points(pts, eps=0.3, min_samples=5)
    assert len(clusters) == 1
    c = clusters[0]
    assert c.count == 10
    assert (c.cx, c.cy) == pytest.approx((2.0, 1.0), abs=0.06)
    # bbox encloses every point
    assert c.min_x <= pts[:, 0].min() + 1e-9
    assert c.max_x >= pts[:, 0].max() - 1e-9
    assert c.width >= 0.0 and c.height >= 0.0


def test_cluster_exposes_member_points():
    # member points feed the PointCloud2 output -> must match count and lie
    # inside the reported bbox
    pts = _blob(2.0, 1.0, n=10, spread=0.05, seed=11)
    c = clustering.cluster_points(pts, eps=0.3, min_samples=5)[0]
    assert c.points.shape == (c.count, 2)
    assert (c.points[:, 0] >= c.min_x).all() and (c.points[:, 0] <= c.max_x).all()
    assert (c.points[:, 1] >= c.min_y).all() and (c.points[:, 1] <= c.max_y).all()


def test_two_separated_clusters():
    pts = np.vstack((_blob(2.0, 0.0, seed=2), _blob(2.0, 3.0, seed=3)))
    clusters = clustering.cluster_points(pts, eps=0.3, min_samples=5)
    assert len(clusters) == 2


def test_noise_below_min_samples_is_rejected():
    # 4 points only, with min_samples=5 -> no cluster
    pts = _blob(1.0, 1.0, n=4, seed=4)
    clusters = clustering.cluster_points(pts, eps=0.3, min_samples=5)
    assert clusters == []


def test_eps_separates_at_documented_value():
    # two blobs 0.5 m apart: with eps=0.3 they stay separate; their tight
    # spread (<0.05) keeps each blob internally connected.
    pts = np.vstack((_blob(1.0, 0.0, seed=5), _blob(1.0, 0.5, seed=6)))
    assert len(clustering.cluster_points(pts, eps=0.3, min_samples=5)) == 2
    # with a large eps they merge into one
    assert len(clustering.cluster_points(pts, eps=1.0, min_samples=5)) == 1


def test_clusters_sorted_nearest_first():
    far = _blob(5.0, 0.0, seed=7)
    near = _blob(1.0, 0.0, seed=8)
    clusters = clustering.cluster_points(np.vstack((far, near)), eps=0.3, min_samples=5)
    assert len(clusters) == 2
    assert clusters[0].range_m < clusters[1].range_m  # nearest first


def test_range_and_bearing():
    pts = _blob(0.0, 2.0, n=8, spread=0.01, seed=9)
    c = clustering.cluster_points(pts, eps=0.3, min_samples=5)[0]
    assert c.range_m == pytest.approx(2.0, abs=0.05)
    assert c.bearing_rad == pytest.approx(math.pi / 2, abs=0.05)  # +y -> +90 deg
