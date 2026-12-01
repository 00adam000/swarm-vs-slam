"""Unit tests for pheromone_grid.grid_utils (pure NumPy, no ROS needed).

Run from the package root with ``python3 -m pytest test/ -v``, or through
colcon with ``colcon test --packages-select pheromone_grid``.
"""

import math

import numpy as np
import pytest

from pheromone_grid.grid_utils import (create_gaussian_kernel, decay_grid,
                                       deposit_at, evaporation_decay_constant,
                                       float_grid_to_occupancy_data,
                                       grid_dimensions, grid_to_world,
                                       sample_region_mean, stamp_grid,
                                       world_to_grid)

# Project grid: 20 m x 20 m, 0.20 m cells, centred on the origin.
RES = 0.20
OX, OY = -10.0, -10.0
W, H = 100, 100
MAX_VALUE = 1.0

NEST_POSES = {
    'robot_1': (-8.5, -9.2),
    'robot_2': (-8.5, -8.7),
    'robot_3': (-8.5, -8.2),
    'robot_4': (-8.5, -7.7),
    'robot_5': (-8.5, -7.2),
}


def w2g(x, y):
    """world_to_grid with the project geometry."""
    return world_to_grid(x, y, OX, OY, RES, W, H)


def g2w(row, col):
    """grid_to_world with the project geometry."""
    return grid_to_world(row, col, OX, OY, RES)


@pytest.fixture
def grid():
    return np.zeros((H, W), dtype=np.float32)


@pytest.fixture
def kernel():
    return create_gaussian_kernel(0.25, RES)


# ---------------------------------------------------------------------------
# Geometry
# ---------------------------------------------------------------------------

def test_grid_dimensions_are_100_by_100():
    # 20.0 / 0.2 is 99.999... in floating point; must still give 100.
    assert grid_dimensions(20.0, 20.0, RES) == (W, H)


def test_every_cell_centre_round_trips():
    for row in range(H):
        for col in range(W):
            x, y = g2w(row, col)
            assert w2g(x, y) == (row, col)


def test_world_points_round_trip_within_half_a_cell():
    # Dense sweep over the whole map (just inside the open upper edge).
    for x in np.linspace(-10.0, 10.0 - 1e-6, 157):
        for y in np.linspace(-10.0, 10.0 - 1e-6, 157):
            cell = w2g(float(x), float(y))
            assert cell is not None
            cx, cy = g2w(*cell)
            assert abs(cx - x) <= RES / 2 + 1e-9
            assert abs(cy - y) <= RES / 2 + 1e-9


def test_axes_orientation_rows_are_y_cols_are_x():
    assert w2g(-10.0, -10.0) == (0, 0)             # bottom-left corner
    assert w2g(9.99, -10.0) == (0, W - 1)          # +x -> last column
    assert w2g(-10.0, 9.99) == (H - 1, 0)          # +y -> last row
    assert g2w(0, 0) == pytest.approx((-9.9, -9.9))
    assert g2w(H - 1, W - 1) == pytest.approx((9.9, 9.9))


def test_nest_spawn_poses_map_to_distinct_cells():
    cells = {name: w2g(*xy) for name, xy in NEST_POSES.items()}
    assert all(c is not None for c in cells.values())
    assert len(set(cells.values())) == len(NEST_POSES)
    # Same x -> same column; spawn rows are increasing with y.
    assert {c[1] for c in cells.values()} == {7}
    rows = [cells[f'robot_{i}'][0] for i in range(1, 6)]
    assert rows == sorted(rows)
    assert cells['robot_1'] == (4, 7)


def test_nest_kernel_centres_do_not_overlap(grid, kernel):
    """Each spawn kernel's peak cell gets scent from that robot only."""
    for x, y in NEST_POSES.values():
        stamp_grid(grid, *w2g(x, y), kernel, 0.1, MAX_VALUE)
    for x, y in NEST_POSES.values():
        assert grid[w2g(x, y)] == pytest.approx(0.1)


# ---------------------------------------------------------------------------
# Out of bounds and edges
# ---------------------------------------------------------------------------

@pytest.mark.parametrize('x, y', [
    (10.0, 0.0), (0.0, 10.0),          # upper edges are open
    (-10.01, 0.0), (0.0, -10.01),
    (25.0, 25.0), (-50.0, 3.0),
    (math.nan, 0.0), (0.0, math.inf),
])
def test_out_of_bounds_world_to_grid_is_none(x, y):
    assert w2g(x, y) is None


@pytest.mark.parametrize('x, y', [(10.5, 0.0), (0.0, -11.0), (math.nan, 0.0)])
def test_out_of_bounds_sample_is_zero(grid, x, y):
    grid[:] = 0.7
    assert sample_region_mean(grid, x, y, 0.5, OX, OY, RES) == 0.0


@pytest.mark.parametrize('x, y', [
    (9.95, 9.95), (-9.95, -9.95), (9.95, -9.95), (-9.95, 9.95),
    (0.0, 9.95), (9.95, 0.0),
])
def test_edge_stamps_do_not_crash_and_stay_in_grid(grid, x, y):
    big_kernel = create_gaussian_kernel(1.0, RES)  # 11x11, overhangs a lot
    cell = w2g(x, y)
    assert cell is not None
    stamp_grid(grid, *cell, big_kernel, 0.5, MAX_VALUE)
    assert grid.shape == (H, W)
    assert grid[cell] == pytest.approx(0.5)
    assert 0.0 <= grid.min() and grid.max() <= MAX_VALUE


@pytest.mark.parametrize('row, col', [(-1, 50), (100, 50), (50, -1), (50, 100)])
def test_stamp_with_centre_just_outside_still_clips(grid, kernel, row, col):
    # Centre one cell off-grid: only the kernel's inner arm lands.
    stamp_grid(grid, row, col, kernel, 1.0, MAX_VALUE)
    assert np.count_nonzero(grid) == 1


def test_stamp_far_outside_does_nothing(grid, kernel):
    stamp_grid(grid, -50, -50, kernel, 1.0, MAX_VALUE)
    assert not grid.any()


def test_sample_near_edge_ignores_cells_outside(grid):
    grid[:] = 0.4
    # Disc mostly outside the map: mean of in-grid cells only.
    assert sample_region_mean(grid, -9.95, -9.95, 1.0, OX, OY, RES) == \
        pytest.approx(0.4)


# ---------------------------------------------------------------------------
# Kernel
# ---------------------------------------------------------------------------

def test_kernel_shape_peak_and_symmetry(kernel):
    assert kernel.shape == (3, 3)
    assert kernel[1, 1] == pytest.approx(1.0)
    assert kernel.max() == pytest.approx(1.0)
    assert np.allclose(kernel, kernel.T)
    assert np.allclose(kernel, kernel[::-1, ::-1])
    # Corners are 0.283 m away: outside the 0.25 m radius.
    assert kernel[0, 0] == 0.0
    assert kernel[0, 1] == pytest.approx(math.exp(-0.04 / (2 * 0.125 ** 2)))


def test_small_radius_gives_single_cell_kernel():
    assert create_gaussian_kernel(0.1, RES).shape == (1, 1)
    assert create_gaussian_kernel(0.0, RES).shape == (1, 1)


# ---------------------------------------------------------------------------
# Deposits, clamping, decay
# ---------------------------------------------------------------------------

def test_stamp_adds_amount_times_kernel(grid, kernel):
    stamp_grid(grid, 50, 50, kernel, 0.08, MAX_VALUE)
    assert grid[50, 50] == pytest.approx(0.08)
    assert grid[50, 51] == pytest.approx(0.08 * kernel[1, 2])
    assert np.count_nonzero(grid) == 5  # plus-shaped footprint


def test_repeated_stamps_clamp_at_max_value(grid, kernel):
    for _ in range(100):
        stamp_grid(grid, 50, 50, kernel, 0.4, MAX_VALUE)
    assert grid.max() == pytest.approx(MAX_VALUE)
    assert grid[50, 50] == pytest.approx(MAX_VALUE)


def test_decay_matches_exponential(grid):
    grid[10, 10] = 0.8
    decay_grid(grid, 0.01, 10.0, 0.001)
    assert grid[10, 10] == pytest.approx(0.8 * math.exp(-0.1), rel=1e-6)


def test_decay_half_life():
    k = 0.01
    g = np.full((2, 2), 1.0, dtype=np.float32)
    decay_grid(g, k, math.log(2) / k, 0.0)
    assert g[0, 0] == pytest.approx(0.5, rel=1e-6)


def test_decay_is_frame_rate_independent():
    one_step = np.full((3, 3), 0.9, dtype=np.float32)
    many_steps = one_step.copy()
    decay_grid(one_step, 0.005, 5.0, 0.0)
    for _ in range(25):
        decay_grid(many_steps, 0.005, 0.2, 0.0)
    assert np.allclose(one_step, many_steps, rtol=1e-5)


def test_decay_zeroes_below_threshold():
    g = np.array([[0.0005, 0.002]], dtype=np.float32)
    decay_grid(g, 0.01, 0.2, 0.001)
    assert g[0, 0] == 0.0
    assert g[0, 1] > 0.0


@pytest.mark.parametrize('dt', [0.0, -1.0])
def test_decay_ignores_non_positive_dt(dt):
    g = np.full((2, 2), 0.5, dtype=np.float32)
    decay_grid(g, 0.01, dt, 0.001)
    assert np.all(g == 0.5)


# ---------------------------------------------------------------------------
# OccupancyGrid conversion
# ---------------------------------------------------------------------------

def test_occupancy_data_is_row_major(grid):
    grid[2, 5] = 1.0     # row 2 (y), col 5 (x)
    grid[7, 0] = 0.5
    data = float_grid_to_occupancy_data(grid, MAX_VALUE)
    assert len(data) == W * H
    assert data[2 * W + 5] == 100
    assert data[7 * W + 0] == 50
    assert sum(1 for v in data if v) == 2


def test_occupancy_data_matches_world_cell(grid, kernel):
    x, y = NEST_POSES['robot_1']
    row, col = w2g(x, y)
    stamp_grid(grid, row, col, kernel, 1.0, MAX_VALUE)
    data = float_grid_to_occupancy_data(grid, MAX_VALUE)
    assert data[row * W + col] == 100
    assert data[407] == 100


def test_occupancy_data_range_and_type(grid):
    grid[:] = np.linspace(0.0, 1.0, W * H, dtype=np.float32).reshape(H, W)
    data = float_grid_to_occupancy_data(grid, MAX_VALUE)
    assert all(isinstance(v, int) for v in data[:10])
    assert min(data) == 0 and max(data) == 100
    assert -1 not in data


def test_occupancy_data_scales_with_max_value():
    g = np.array([[0.0, 1.0, 2.0]], dtype=np.float32)
    assert float_grid_to_occupancy_data(g, 2.0) == [0, 50, 100]


# ---------------------------------------------------------------------------
# INTERFACE.md grid: 0.25 m cells, 80 x 80, origin (-10, -10), saturation 10,
# evaporation as a fraction lost per second. Must match ant_sandbox's stub.
# ---------------------------------------------------------------------------

IF_RES, IF_N, IF_SAT, IF_EVAP = 0.25, 80, 10.0, 0.005


def stub_reference(deposits, steps):
    """Re-implementation of pheromone_stub's maths, for comparison."""
    layer = np.zeros((IF_N, IF_N))
    for x, y, amount in deposits:
        col = int(np.floor((x + 10.0) / IF_RES))
        row = int(np.floor((y + 10.0) / IF_RES))
        if 0 <= row < IF_N and 0 <= col < IF_N:
            layer[row, col] += amount
    for dt in steps:
        layer *= (1.0 - IF_EVAP) ** dt
    return np.clip(layer / IF_SAT * 100.0, 0.0, 100.0)


def test_interface_grid_is_80_by_80():
    assert grid_dimensions(20.0, 20.0, IF_RES) == (IF_N, IF_N)


@pytest.mark.parametrize('f', [0.0, 0.005, 0.02, 0.5])
def test_evaporation_fraction_matches_exponential(f):
    k = evaporation_decay_constant(f)
    for dt in (0.5, 1.0, 7.3):
        assert math.exp(-k * dt) == pytest.approx((1.0 - f) ** dt)


@pytest.mark.parametrize('f', [-0.1, 1.0, 2.0])
def test_evaporation_fraction_rejects_invalid(f):
    with pytest.raises(ValueError):
        evaporation_decay_constant(f)


def test_deposit_at_adds_to_one_cell_and_drops_outside():
    layer = np.zeros((IF_N, IF_N))
    single = create_gaussian_kernel(0.0, IF_RES)
    assert deposit_at(layer, 0.1, 0.1, 2.5, -10, -10, IF_RES, single)
    assert layer[40, 40] == pytest.approx(2.5) and layer.sum() == 2.5
    # Outside the map: dropped, never clamped to the edge.
    for x, y in [(10.0, 0.0), (-10.01, 5.0), (3.0, 25.0)]:
        assert not deposit_at(layer, x, y, 1.0, -10, -10, IF_RES, single)
    assert layer.sum() == pytest.approx(2.5)


def test_no_storage_cap_like_the_stub():
    layer = np.zeros((IF_N, IF_N))
    single = create_gaussian_kernel(0.0, IF_RES)
    for _ in range(30):
        deposit_at(layer, 0.0, 0.0, 1.0, -10, -10, IF_RES, single)
    assert layer.max() == pytest.approx(30.0)          # stored above saturation
    assert max(float_grid_to_occupancy_data(layer, IF_SAT)) == 100  # reads 100


def test_matches_pheromone_stub_end_to_end():
    rng = np.random.default_rng(1)
    deposits = [(float(x), float(y), float(a)) for x, y, a in zip(
        rng.uniform(-11, 11, 400), rng.uniform(-11, 11, 400),
        rng.uniform(0, 3, 400))]
    steps = [0.5] * 40 + [0.37, 1.2]
    expected = stub_reference(deposits, steps)

    layer = np.zeros((IF_N, IF_N))
    single = create_gaussian_kernel(0.0, IF_RES)
    for x, y, a in deposits:
        deposit_at(layer, x, y, a, -10, -10, IF_RES, single)
    k = evaporation_decay_constant(IF_EVAP)
    for dt in steps:
        decay_grid(layer, k, dt, 0.0)
    ours = np.array(float_grid_to_occupancy_data(layer, IF_SAT)).reshape(IF_N, IF_N)
    # Published values agree to within 1 (we round, the stub truncates).
    assert np.max(np.abs(ours - expected)) <= 1.0
