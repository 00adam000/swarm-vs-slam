"""Pure Python + NumPy helpers for the shared pheromone grid.

This module has NO ROS dependencies so it can be unit-tested with plain
pytest. Everything here works on a 2D float32 NumPy array indexed as
``grid[row, col]``. The indexing matches ROS ``nav_msgs/OccupancyGrid``:

* ``col`` grows along +x (world), starting at ``origin_x``.
* ``row`` grows along +y (world), starting at ``origin_y``.
* Row 0 is the *bottom* edge of the map (smallest y), NOT the top as in an
  image. Flattening the array in C (row-major) order gives exactly the
  ``OccupancyGrid.data`` layout ``data[row * width + col]``.

"World" in function names means "the grid's frame" (``nest`` by default,
see the repo INTERFACE.md). The pheromone grid only stores scent values
derived from robots' own pose estimates. It never holds obstacle or LiDAR
information.
"""

import math
from typing import Optional, Tuple

import numpy as np


# ---------------------------------------------------------------------------
# Geometry
# ---------------------------------------------------------------------------

def grid_dimensions(width_m: float, height_m: float,
                    resolution: float) -> Tuple[int, int]:
    """Return ``(width_cells, height_cells)`` for a metric map size.

    ``round`` is used instead of ``int`` because float division can land
    just below an integer (e.g. 20.0 / 0.2 -> 99.99999999999999).
    """
    if resolution <= 0.0:
        raise ValueError('resolution must be > 0')
    width_cells = int(round(width_m / resolution))
    height_cells = int(round(height_m / resolution))
    if width_cells <= 0 or height_cells <= 0:
        raise ValueError('grid must have at least one cell in each axis')
    return width_cells, height_cells


def world_to_grid(x: float, y: float,
                  origin_x: float, origin_y: float, resolution: float,
                  width_cells: int, height_cells: int
                  ) -> Optional[Tuple[int, int]]:
    """Convert a world-frame point to ``(row, col)``.

    Returns ``None`` if the point is outside the grid or not finite.
    Cell ``(row, col)`` covers the half-open box
    ``x in [origin_x + col*res, origin_x + (col+1)*res)`` and
    ``y in [origin_y + row*res, origin_y + (row+1)*res)``.
    """
    if not (math.isfinite(x) and math.isfinite(y)):
        return None
    col = int(math.floor((x - origin_x) / resolution))
    row = int(math.floor((y - origin_y) / resolution))
    if 0 <= row < height_cells and 0 <= col < width_cells:
        return row, col
    return None


def grid_to_world(row: int, col: int,
                  origin_x: float, origin_y: float,
                  resolution: float) -> Tuple[float, float]:
    """Return the world-frame centre ``(x, y)`` of cell ``(row, col)``."""
    x = origin_x + (col + 0.5) * resolution
    y = origin_y + (row + 0.5) * resolution
    return x, y


# ---------------------------------------------------------------------------
# Deposit kernel
# ---------------------------------------------------------------------------

def create_gaussian_kernel(radius_m: float, resolution: float) -> np.ndarray:
    """Build a circular Gaussian deposit kernel with a peak of 1.0.

    The kernel is square with side ``2*r + 1`` cells, where
    ``r = floor(radius_m / resolution)``. Cells whose centres lie farther than
    ``radius_m`` from the centre are set to 0 (a circular footprint).
    ``sigma = radius_m / 2``, so the weight at the rim is ``exp(-2) ~= 0.135``.

    With ``radius_m = 0.25`` and ``resolution = 0.20`` this is a 3x3 "plus"
    shape (the diagonals are 0.283 m away, outside the radius): centre 1.0,
    4-neighbours ~0.278.

    If ``radius_m < resolution``, the result is a single-cell ``[[1.0]]`` kernel.
    """
    if resolution <= 0.0:
        raise ValueError('resolution must be > 0')
    if radius_m <= 0.0:
        return np.ones((1, 1), dtype=np.float32)

    r_cells = int(math.floor(radius_m / resolution + 1e-9))
    if r_cells == 0:
        return np.ones((1, 1), dtype=np.float32)

    offsets = np.arange(-r_cells, r_cells + 1, dtype=np.float64) * resolution
    dx, dy = np.meshgrid(offsets, offsets)  # dy varies along rows
    dist_sq = dx * dx + dy * dy

    sigma = radius_m / 2.0
    kernel = np.exp(-dist_sq / (2.0 * sigma * sigma))
    kernel[dist_sq > radius_m * radius_m + 1e-12] = 0.0
    kernel /= kernel.max()  # centre is exactly 1.0 already; guard anyway
    return kernel.astype(np.float32)


def stamp_grid(grid: np.ndarray, row: int, col: int, kernel: np.ndarray,
               amount: float, max_value: float) -> np.ndarray:
    """Add ``amount * kernel`` centred on ``(row, col)``, in place.

    The kernel is clipped where it overhangs the grid border (robots near
    the maze walls). Only the touched region is clamped to
    ``[0.0, max_value]``. Returns ``grid`` for convenience.
    """
    if amount == 0.0:
        return grid

    k_h, k_w = kernel.shape
    half_h, half_w = k_h // 2, k_w // 2
    g_h, g_w = grid.shape

    # Grid-space window the kernel would cover.
    r0, r1 = row - half_h, row + half_h + 1
    c0, c1 = col - half_w, col + half_w + 1

    # Clip that window to the grid.
    gr0, gr1 = max(r0, 0), min(r1, g_h)
    gc0, gc1 = max(c0, 0), min(c1, g_w)
    if gr0 >= gr1 or gc0 >= gc1:
        return grid  # no overlap at all

    # Matching slice of the kernel.
    kr0, kc0 = gr0 - r0, gc0 - c0
    kr1, kc1 = kr0 + (gr1 - gr0), kc0 + (gc1 - gc0)

    region = grid[gr0:gr1, gc0:gc1]  # view, so edits write through
    region += amount * kernel[kr0:kr1, kc0:kc1]
    np.clip(region, 0.0, max_value, out=region)
    return grid


# ---------------------------------------------------------------------------
# Evaporation
# ---------------------------------------------------------------------------

def decay_grid(grid: np.ndarray, decay_rate: float, dt: float,
               zero_threshold: float) -> np.ndarray:
    """Exponential evaporation in place: ``grid *= exp(-decay_rate * dt)``.

    ``dt`` is the elapsed (sim) time in seconds since the last decay, so the
    evaporation speed does not depend on the timer period. Values below
    ``zero_threshold`` are set to exactly 0 so old trails disappear fully
    instead of lingering as tiny non-zero values. A ``dt`` that is not
    positive (e.g. ``/clock`` jumped backwards) is ignored.
    """
    if dt <= 0.0 or decay_rate <= 0.0:
        if zero_threshold > 0.0:
            grid[grid < zero_threshold] = 0.0
        return grid
    grid *= np.float32(math.exp(-decay_rate * dt))
    if zero_threshold > 0.0:
        grid[grid < zero_threshold] = 0.0
    return grid


def evaporation_decay_constant(fraction_per_sec: float) -> float:
    """Convert "fraction lost per second" into the rate used by decay_grid.

    INTERFACE.md (and Adam's stub) define evaporation as a fraction lost per
    second, applied as ``grid *= (1 - f) ** dt``. That equals
    ``exp(-k * dt)`` with ``k = -ln(1 - f)``, which is what decay_grid uses.
    """
    if not 0.0 <= fraction_per_sec < 1.0:
        raise ValueError('evaporation fraction must be in [0, 1)')
    return -math.log1p(-fraction_per_sec)


def deposit_at(grid: np.ndarray, x: float, y: float, amount: float,
               origin_x: float, origin_y: float, resolution: float,
               kernel: np.ndarray, max_value: float = math.inf) -> bool:
    """Add ``amount`` (times ``kernel``) at grid-frame point (x, y), in place.

    Returns False, and changes nothing, if (x, y) is outside the grid. Such
    deposits are dropped, not clamped to the edge, so scent never piles up
    along the border (INTERFACE.md). With a 1x1 kernel this is exactly
    "add amount to the containing cell", as in Adam's stub.
    """
    h, w = grid.shape
    cell = world_to_grid(x, y, origin_x, origin_y, resolution, w, h)
    if cell is None:
        return False
    stamp_grid(grid, cell[0], cell[1], kernel, amount, max_value)
    return True


# ---------------------------------------------------------------------------
# Sampling (used by frontier scoring in slam_trail_swarm)
# ---------------------------------------------------------------------------

def sample_region_mean(grid: np.ndarray, x: float, y: float, radius_m: float,
                       origin_x: float, origin_y: float,
                       resolution: float) -> float:
    """Mean scent of cells whose centres lie within ``radius_m`` of ``(x, y)``.

    Returns 0.0 if ``(x, y)`` is outside the grid. Cells beyond the grid
    border are left out of the mean, so they do not dilute it. If the radius
    is smaller than the distance to any cell centre, the containing cell's
    value is returned.
    """
    g_h, g_w = grid.shape
    centre = world_to_grid(x, y, origin_x, origin_y, resolution, g_w, g_h)
    if centre is None:
        return 0.0
    row, col = centre

    r_cells = max(0, int(math.ceil(max(radius_m, 0.0) / resolution)))
    r0, r1 = max(row - r_cells, 0), min(row + r_cells + 1, g_h)
    c0, c1 = max(col - r_cells, 0), min(col + r_cells + 1, g_w)

    rows = np.arange(r0, r1)
    cols = np.arange(c0, c1)
    cx = origin_x + (cols + 0.5) * resolution
    cy = origin_y + (rows + 0.5) * resolution
    dx, dy = np.meshgrid(cx - x, cy - y)  # shape (len(rows), len(cols))
    mask = (dx * dx + dy * dy) <= radius_m * radius_m

    if not mask.any():
        return float(grid[row, col])
    return float(grid[r0:r1, c0:c1][mask].mean())


# ---------------------------------------------------------------------------
# ROS message conversion
# ---------------------------------------------------------------------------

def float_grid_to_occupancy_data(grid: np.ndarray, max_value: float) -> list:
    """Scale ``[0.0, max_value]`` floats to an int8 list in ``[0, 100]``.

    The output is flattened in C (row-major) order, which is the
    ``OccupancyGrid.data`` layout ``data[row * width + col]``. No ``-1``
    (unknown) values are ever produced: an unscented cell is 0.
    """
    if max_value <= 0.0:
        raise ValueError('max_value must be > 0')
    scaled = np.rint(grid * (100.0 / max_value))
    np.clip(scaled, 0, 100, out=scaled)
    return scaled.astype(np.int8).ravel(order='C').tolist()
