"""Pure Python + NumPy frontier detection and scoring (no ROS imports).

Used by ``hybrid_frontier_node`` and unit-tested in
``test/test_hybrid_frontier.py``.

Conventions (same as nav_msgs/OccupancyGrid):
    grid[row, col], with ``col`` along the map's +x and ``row`` along +y.
    Values: -1 = unknown, 0..(occupied_threshold-1) = free,
    >= occupied_threshold = occupied.

Everything here works on ONE robot's private SLAM map. Nothing merges
maps or reads another robot's data.
"""

from collections import deque
from dataclasses import dataclass, field
import math
from typing import Iterable, List, Optional, Sequence, Tuple

import numpy as np

OCCUPIED_THRESHOLD = 50


# ---------------------------------------------------------------------------
# Data classes
# ---------------------------------------------------------------------------

@dataclass
class Frontier:
    """One connected frontier cluster in the robot's private map frame."""

    rows: np.ndarray
    cols: np.ndarray
    xs: np.ndarray            # map-frame x of each cell centre
    ys: np.ndarray            # map-frame y of each cell centre
    centroid: Tuple[float, float]
    # Navigation target: the member cell closest to the centroid. The plain
    # centroid of a curved or L-shaped frontier can lie inside a wall or in
    # unknown space, which Nav2 would reject.
    goal: Tuple[float, float]

    @property
    def size(self) -> int:
        return int(self.rows.size)

    def distance_to(self, x: float, y: float) -> float:
        """Smallest distance from (x, y) to any cell of this frontier."""
        return float(np.min(np.hypot(self.xs - x, self.ys - y)))


@dataclass
class ScoreWeights:
    w_size: float = 1.0
    w_dist: float = 1.5
    w_scent: float = 15.0
    max_size_cap: int = 50


@dataclass
class ScoredFrontier:
    frontier: Frontier
    score: float
    scent: float
    dist: float
    grid_goal: Tuple[float, float] = field(default=(0.0, 0.0))  # in the pheromone grid frame


# ---------------------------------------------------------------------------
# Map handling
# ---------------------------------------------------------------------------

def occupancy_to_array(data: Iterable[int], width: int,
                       height: int) -> np.ndarray:
    """OccupancyGrid.data (row-major) -> int8 array of shape (height, width)."""
    arr = np.asarray(data, dtype=np.int8)
    if arr.size != width * height:
        raise ValueError(f'map data has {arr.size} cells, expected '
                         f'{width} x {height} = {width * height}')
    return arr.reshape(height, width)


def frontier_mask(grid: np.ndarray,
                  occupied_threshold: int = OCCUPIED_THRESHOLD) -> np.ndarray:
    """Boolean mask of frontier cells.

    A frontier cell is FREE, has at least one 4-connected UNKNOWN neighbour,
    and has NO 8-connected OCCUPIED neighbour. Cells outside the map count
    as neither unknown nor occupied.
    """
    g = np.asarray(grid)
    free = (g >= 0) & (g < occupied_threshold)
    unknown = g == -1
    occupied = g >= occupied_threshold
    h, w = g.shape

    pu = np.pad(unknown, 1, constant_values=False)
    has_unknown_4 = (pu[:-2, 1:-1] | pu[2:, 1:-1] |
                     pu[1:-1, :-2] | pu[1:-1, 2:])

    po = np.pad(occupied, 1, constant_values=False)
    has_occupied_8 = np.zeros_like(occupied)
    for dr in range(3):
        for dc in range(3):
            if dr == 1 and dc == 1:
                continue
            has_occupied_8 |= po[dr:dr + h, dc:dc + w]

    return free & has_unknown_4 & ~has_occupied_8


_NEIGHBOURS_8 = [(-1, -1), (-1, 0), (-1, 1), (0, -1),
                 (0, 1), (1, -1), (1, 0), (1, 1)]


def cluster_cells(mask: np.ndarray,
                  min_cells: int = 1) -> List[Tuple[np.ndarray, np.ndarray]]:
    """Group True cells into 8-connected clusters using BFS.

    8-connectivity is used so diagonal frontier lines stay in one cluster.
    Returns a list of ``(rows, cols)`` arrays, keeping only clusters with
    at least ``min_cells`` cells. Clusters are ordered by their first
    cell in row-major order, so results are deterministic.
    """
    rs, cs = np.nonzero(mask)
    remaining = set(zip(rs.tolist(), cs.tolist()))
    clusters = []
    for start in zip(rs.tolist(), cs.tolist()):
        if start not in remaining:
            continue
        remaining.discard(start)
        queue = deque([start])
        members = []
        while queue:
            r, c = queue.popleft()
            members.append((r, c))
            for dr, dc in _NEIGHBOURS_8:
                nb = (r + dr, c + dc)
                if nb in remaining:
                    remaining.discard(nb)
                    queue.append(nb)
        if len(members) >= min_cells:
            arr = np.array(members, dtype=np.int64)
            clusters.append((arr[:, 0], arr[:, 1]))
    return clusters


def cells_to_xy(rows: np.ndarray, cols: np.ndarray,
                origin_x: float, origin_y: float, origin_yaw: float,
                resolution: float) -> Tuple[np.ndarray, np.ndarray]:
    """Cell centres -> map-frame (x, y), honouring the map origin's yaw."""
    lx = (np.asarray(cols, dtype=np.float64) + 0.5) * resolution
    ly = (np.asarray(rows, dtype=np.float64) + 0.5) * resolution
    c, s = math.cos(origin_yaw), math.sin(origin_yaw)
    return origin_x + c * lx - s * ly, origin_y + s * lx + c * ly


def extract_frontiers(grid: np.ndarray, origin_x: float, origin_y: float,
                      origin_yaw: float, resolution: float, min_cells: int,
                      occupied_threshold: int = OCCUPIED_THRESHOLD
                      ) -> List[Frontier]:
    """Detect, cluster and locate frontiers on one private map."""
    frontiers = []
    for rows, cols in cluster_cells(frontier_mask(grid, occupied_threshold),
                                    min_cells):
        xs, ys = cells_to_xy(rows, cols, origin_x, origin_y, origin_yaw,
                             resolution)
        cx, cy = float(xs.mean()), float(ys.mean())
        nearest = int(np.argmin(np.hypot(xs - cx, ys - cy)))
        frontiers.append(Frontier(
            rows=rows, cols=cols, xs=xs, ys=ys, centroid=(cx, cy),
            goal=(float(xs[nearest]), float(ys[nearest]))))
    return frontiers


# ---------------------------------------------------------------------------
# Geometry helpers
# ---------------------------------------------------------------------------

def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Yaw (rotation about +z) of a quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def transform_2d(x: float, y: float, tx: float, ty: float,
                 yaw: float) -> Tuple[float, float]:
    """Apply a planar rigid transform: rotate by ``yaw``, then translate."""
    c, s = math.cos(yaw), math.sin(yaw)
    return tx + c * x - s * y, ty + s * x + c * y


# ---------------------------------------------------------------------------
# Scoring
# ---------------------------------------------------------------------------

def frontier_score(size: int, dist: float, scent: float,
                   weights: ScoreWeights) -> float:
    """score = w_size*min(size, cap) - w_dist*dist - w_scent*scent.

    ``scent`` is the mean explore pheromone around the frontier, in [0, 1].
    """
    return (weights.w_size * min(size, weights.max_size_cap)
            - weights.w_dist * dist
            - weights.w_scent * scent)


def is_blacklisted(x: float, y: float,
                   points: Sequence[Tuple[float, float]],
                   radius: float) -> bool:
    """True if (x, y) is within ``radius`` of any blacklisted point."""
    r2 = radius * radius
    return any((x - bx) ** 2 + (y - by) ** 2 <= r2 for bx, by in points)


def score_and_rank(frontiers: Sequence[Frontier],
                   scents: Sequence[float],
                   grid_goals: Sequence[Tuple[float, float]],
                   robot_xy: Tuple[float, float],
                   weights: ScoreWeights,
                   blacklist: Sequence[Tuple[float, float]] = (),
                   blacklist_radius: float = 0.6,
                   min_goal_dist: float = 0.0) -> List[ScoredFrontier]:
    """Score every usable frontier and return them best-first.

    Frontiers whose goal is blacklisted, or closer than ``min_goal_dist`` to
    the robot, are dropped. ``scents[i]`` and ``grid_goals[i]`` belong to
    ``frontiers[i]``.
    """
    rx, ry = robot_xy
    ranked = []
    for f, scent, ggoal in zip(frontiers, scents, grid_goals):
        gx, gy = f.goal
        if is_blacklisted(gx, gy, blacklist, blacklist_radius):
            continue
        dist = math.hypot(gx - rx, gy - ry)
        if dist < min_goal_dist:
            continue
        ranked.append(ScoredFrontier(
            frontier=f, score=frontier_score(f.size, dist, scent, weights),
            scent=scent, dist=dist, grid_goal=ggoal))
    ranked.sort(key=lambda s: s.score, reverse=True)
    return ranked


def find_cluster_near(ranked: Sequence[ScoredFrontier], x: float, y: float,
                      radius: float) -> Optional[ScoredFrontier]:
    """The ranked frontier with a cell within ``radius`` of (x, y), if any.

    Used to decide whether the active goal is still on a live frontier.
    If several match, the closest one is returned.
    """
    best, best_d = None, radius
    for s in ranked:
        d = s.frontier.distance_to(x, y)
        if d <= best_d:
            best, best_d = s, d
    return best


def new_goal_candidates(ranked: Sequence[ScoredFrontier],
                        min_goal_dist: float) -> List[ScoredFrontier]:
    """Frontiers allowed as a NEW goal, best-first.

    Frontiers closer than ``min_goal_dist`` to the robot are skipped while
    farther ones exist, so the robot does not dither over tiny moves. If
    only close ones are left they are all allowed, so the robot never
    stops while frontiers remain. (The active goal is never dropped for
    being close; see hybrid_frontier_node.)
    """
    far = [s for s in ranked if s.dist >= min_goal_dist]
    return far if far else list(ranked)