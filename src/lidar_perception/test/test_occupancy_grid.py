# WIP / stub - SIL only, not hardware-verified, pending review
"""Hardware-free unit tests for the log-odds occupancy grid core.

Synthetic points only -- no ROS, no real LiDAR. Covers: Bresenham ray cells,
world<->cell mapping, occupied/free updates with the documented constants
(§3.4.4 +0.85/-0.40/[-5,+5]/5cm), log-odds clipping, free-space ray casting,
cross-scan accumulation, and the log-odds -> OccupancyGrid (0..100, -1 unknown)
conversion.
"""

import math

import numpy as np
import pytest

from lidar_perception.occupancy_grid import LogOddsGrid, bresenham


# --- bresenham ------------------------------------------------------------

def test_bresenham_straight_and_endpoints():
    cells = bresenham(0, 0, 0, 4)
    assert cells[0] == (0, 0) and cells[-1] == (0, 4)
    assert cells == [(0, 0), (0, 1), (0, 2), (0, 3), (0, 4)]


def test_bresenham_diagonal():
    cells = bresenham(0, 0, 3, 3)
    assert cells[0] == (0, 0) and cells[-1] == (3, 3)
    assert len(cells) == 4


# --- grid setup -----------------------------------------------------------

def test_grid_dimensions_and_origin():
    g = LogOddsGrid(size_m=10.0, resolution=0.05)
    assert g.size_cells == 200            # 10 / 0.05
    assert g.origin_m == pytest.approx(-5.0)  # centred on sensor
    # sensor (0,0) maps to the centre cell
    assert g.world_to_cell(0.0, 0.0) == (100, 100)


def test_grid_uses_documented_constants():
    g = LogOddsGrid()
    assert (g.l_occ, g.l_free, g.clip) == (0.85, -0.40, 5.0)
    assert g.resolution == 0.05


# --- single beam: free ray + occupied endpoint ----------------------------

def test_single_beam_marks_free_then_occupied():
    g = LogOddsGrid(size_m=4.0, resolution=0.05)  # 80x80, origin -2
    g.integrate_scan([(1.0, 0.0)])                 # one hit 1 m ahead (+x)
    er, ec = g.world_to_cell(1.0, 0.0)
    sr, sc = g.world_to_cell(0.0, 0.0)
    assert g.grid[er, ec] == pytest.approx(0.85)   # endpoint occupied
    # a cell partway along the ray is free (negative)
    mid_c = (sc + ec) // 2
    assert g.grid[sr, mid_c] == pytest.approx(-0.40)


# --- accumulation + clipping ----------------------------------------------

def test_occupied_accumulates_and_clips():
    g = LogOddsGrid(size_m=2.0, resolution=0.05)
    er, ec = g.world_to_cell(0.5, 0.0)
    for _ in range(20):                # 20 * 0.85 = 17 -> clipped to +5
        g.integrate_scan([(0.5, 0.0)])
    assert g.grid[er, ec] == pytest.approx(5.0)


def test_free_accumulates_and_clips_negative():
    g = LogOddsGrid(size_m=2.0, resolution=0.05)
    sr, sc = g.world_to_cell(0.0, 0.0)
    # repeatedly cast a long ray; a cell near the sensor is repeatedly freed
    for _ in range(20):                # 20 * -0.40 = -8 -> clipped to -5
        g.integrate_scan([(0.9, 0.0)])
    assert g.grid[sr, sc + 1] == pytest.approx(-5.0)


def test_endpoint_out_of_bounds_skips_hit_but_frees_inside():
    g = LogOddsGrid(size_m=2.0, resolution=0.05)  # window radius 1 m
    g.integrate_scan([(5.0, 0.0)])                 # endpoint far outside grid
    sr, sc = g.world_to_cell(0.0, 0.0)
    assert g.grid[sr, sc + 1] == pytest.approx(-0.40)  # freed inside window
    # no cell reached +0.85 (the hit fell outside the window)
    assert g.grid.max() <= 0.0


# --- occupancy conversion -------------------------------------------------

def test_to_occupancy_unknown_occupied_free():
    g = LogOddsGrid(size_m=4.0, resolution=0.05)
    g.integrate_scan([(1.0, 0.0)])
    occ = g.to_occupancy()
    er, ec = g.world_to_cell(1.0, 0.0)
    sr, sc = g.world_to_cell(0.0, 0.0)
    # occupied cell -> p>0.5 -> >50
    assert occ[er, ec] > 50
    # a freed cell -> p<0.5 -> 0..49
    assert 0 <= occ[sr, (sc + ec) // 2] < 50
    # an untouched corner stays unknown (-1)
    assert occ[0, 0] == -1


def test_to_occupancy_shape_matches_grid():
    g = LogOddsGrid(size_m=4.0, resolution=0.05)
    occ = g.to_occupancy()
    assert occ.shape == (g.size_cells, g.size_cells)
    assert occ.dtype == np.int8
