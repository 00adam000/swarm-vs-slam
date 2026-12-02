"""Unit tests for frontier detection, clustering and scent-penalised scoring.

Pure NumPy (pheromone_grid.frontier_utils + grid_utils); no ROS needed.
"""

import math

import numpy as np
import pytest

from pheromone_grid.frontier_utils import (ScoreWeights, cells_to_xy,
                                           cluster_cells, extract_frontiers,
                                           find_cluster_near, frontier_mask,
                                           new_goal_candidates,
                                           frontier_score, is_blacklisted,
                                           occupancy_to_array, score_and_rank,
                                           transform_2d, yaw_from_quaternion)
from pheromone_grid.grid_utils import (create_gaussian_kernel,
                                       sample_region_mean, stamp_grid,
                                       world_to_grid)

FREE, UNK, OCC = 0, -1, 100
RES = 0.05
WEIGHTS = ScoreWeights(w_size=1.0, w_dist=1.5, w_scent=15.0, max_size_cap=50)


def make_map(h, w, fill=UNK):
    return np.full((h, w), fill, dtype=np.int8)


def frontier_cells(mask):
    return set(zip(*map(np.ndarray.tolist, np.nonzero(mask))))


# ---------------------------------------------------------------------------
# Frontier detection
# ---------------------------------------------------------------------------

def test_occupancy_to_array_row_major_and_size_check():
    data = [0, 1, 2, 3, 4, 5]  # width 3, height 2
    arr = occupancy_to_array(data, 3, 2)
    assert arr.shape == (2, 3)
    assert arr[1, 0] == 3 and arr.dtype == np.int8
    with pytest.raises(ValueError):
        occupancy_to_array(data, 4, 2)


def test_free_unknown_boundary_is_frontier():
    g = make_map(10, 10)
    g[:, :5] = FREE           # left half known free, right half unknown
    mask = frontier_mask(g)
    assert frontier_cells(mask) == {(r, 4) for r in range(10)}


def test_thresholds_49_free_50_occupied():
    g = make_map(5, 5)
    g[2, 2] = 49              # free, touches unknown on 4 sides
    assert frontier_mask(g)[2, 2]
    g[2, 2] = 50              # occupied -> never a frontier
    assert not frontier_mask(g).any()


def test_unknown_must_be_4_connected():
    g = np.full((5, 5), FREE, dtype=np.int8)
    g[0, 0] = UNK             # only a diagonal neighbour of (1, 1)
    mask = frontier_mask(g)
    assert not mask[1, 1]
    assert mask[0, 1] and mask[1, 0]


def test_cells_next_to_obstacles_are_excluded_8_connected():
    g = make_map(10, 10)
    g[:, :5] = FREE
    g[5, 3] = OCC             # diagonal neighbour of (4,4) and (6,4)
    mask = frontier_mask(g)
    for r in (4, 5, 6):
        assert not mask[r, 4]
    assert mask[3, 4] and mask[7, 4]


def test_fully_known_map_has_no_frontiers():
    g = np.full((8, 8), FREE, dtype=np.int8)
    g[0, :] = OCC
    assert not frontier_mask(g).any()


def test_map_border_is_not_treated_as_unknown():
    g = np.full((4, 4), FREE, dtype=np.int8)
    assert not frontier_mask(g).any()


# ---------------------------------------------------------------------------
# BFS clustering
# ---------------------------------------------------------------------------

def test_two_separate_segments_give_two_clusters():
    mask = np.zeros((10, 10), dtype=bool)
    mask[0:4, 2] = True
    mask[6:10, 2] = True
    clusters = cluster_cells(mask)
    assert sorted(len(r) for r, _ in clusters) == [4, 4]


def test_diagonal_cells_join_one_cluster():
    mask = np.zeros((6, 6), dtype=bool)
    for i in range(6):
        mask[i, i] = True
    clusters = cluster_cells(mask)
    assert len(clusters) == 1 and len(clusters[0][0]) == 6


def test_min_cells_filters_small_clusters():
    mask = np.zeros((10, 10), dtype=bool)
    mask[0, 0:3] = True       # 3 cells
    mask[5, 0:7] = True       # 7 cells
    assert [len(r) for r, _ in cluster_cells(mask, min_cells=5)] == [7]
    assert len(cluster_cells(mask, min_cells=1)) == 2


def test_clusters_cover_every_frontier_cell_exactly_once():
    rng = np.random.default_rng(0)
    mask = rng.random((40, 40)) < 0.3
    clusters = cluster_cells(mask)
    cells = [(r, c) for rows, cols in clusters for r, c in zip(rows, cols)]
    assert len(cells) == len(set(cells)) == int(mask.sum())


# ---------------------------------------------------------------------------
# Frontier geometry
# ---------------------------------------------------------------------------

def test_extract_frontiers_centroid_and_goal_in_map_frame():
    g = make_map(10, 10)
    g[:, :5] = FREE
    fs = extract_frontiers(g, origin_x=-1.0, origin_y=2.0, origin_yaw=0.0,
                           resolution=RES, min_cells=5)
    assert len(fs) == 1
    f = fs[0]
    assert f.size == 10
    # Column 4 centre: x = -1 + 4.5 * 0.05; rows 0..9 -> mean row 4.5.
    assert f.centroid == pytest.approx((-1.0 + 4.5 * RES, 2.0 + 5.0 * RES))
    assert f.goal[0] == pytest.approx(f.centroid[0])
    assert abs(f.goal[1] - f.centroid[1]) <= RES / 2 + 1e-9


def test_goal_is_a_member_cell_for_l_shaped_frontier():
    mask = np.zeros((20, 20), dtype=bool)
    mask[0:10, 0] = True
    mask[0, 0:10] = True
    (rows, cols), = cluster_cells(mask)
    xs, ys = cells_to_xy(rows, cols, 0.0, 0.0, 0.0, RES)
    cx, cy = xs.mean(), ys.mean()
    # The centroid is off the L (inside the corner region).
    assert not np.any(np.isclose(xs, cx) & np.isclose(ys, cy))
    # extract_frontiers picks a real member cell as the goal.
    g = make_map(20, 20)
    g[mask] = FREE
    for f in extract_frontiers(g, 0.0, 0.0, 0.0, RES, min_cells=5):
        assert any(np.isclose(f.xs, f.goal[0]) & np.isclose(f.ys, f.goal[1]))


def test_cells_to_xy_respects_origin_yaw():
    xs, ys = cells_to_xy(np.array([0]), np.array([1]), 1.0, 1.0,
                         math.pi / 2, 1.0)
    # Local (1.5, 0.5) rotated by 90 deg -> (-0.5, 1.5), plus origin.
    assert (xs[0], ys[0]) == pytest.approx((0.5, 2.5))


def test_distance_to_uses_nearest_cell():
    g = make_map(10, 10)
    g[:, :5] = FREE
    f, = extract_frontiers(g, 0.0, 0.0, 0.0, 1.0, min_cells=5)
    assert f.distance_to(4.5, 0.5) == pytest.approx(0.0)
    assert f.distance_to(4.5, -2.5) == pytest.approx(3.0)


# ---------------------------------------------------------------------------
# Transforms
# ---------------------------------------------------------------------------

def test_yaw_from_quaternion():
    for yaw in (0.0, 0.3, -1.2, math.pi / 2, 3.0):
        q = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
        assert yaw_from_quaternion(*q) == pytest.approx(yaw)


def test_transform_2d_matches_world_to_map_static_tf():
    # slam_trail_swarm: world -> robot_1/map is the static spawn pose.
    assert transform_2d(1.0, 0.0, -8.5, -9.2, 0.0) == \
        pytest.approx((-7.5, -9.2))
    assert transform_2d(1.0, 0.0, -8.5, -9.2, math.pi / 2) == \
        pytest.approx((-8.5, -8.2))


# ---------------------------------------------------------------------------
# Scoring
# ---------------------------------------------------------------------------

def test_score_formula_and_size_cap():
    assert frontier_score(10, 2.0, 0.2, WEIGHTS) == \
        pytest.approx(10 - 3.0 - 3.0)
    assert frontier_score(500, 0.0, 0.0, WEIGHTS) == pytest.approx(50.0)


def _two_identical_frontiers():
    g = make_map(40, 40)
    g[0:10, 0:20] = FREE       # opening A at column 19 (rows 0..9)
    g[30:40, 0:20] = FREE      # opening B at column 19 (rows 30..39)
    fs = extract_frontiers(g, 0.0, 0.0, 0.0, RES, min_cells=5)
    assert len(fs) == 2
    # Equidistant robot: halfway between the two openings.
    robot = (0.5, 1.0)
    return fs, robot


def test_scent_flips_the_ranking():
    fs, robot = _two_identical_frontiers()
    goals = [f.goal for f in fs]
    unscented = score_and_rank(fs, [0.0, 0.0], goals, robot, WEIGHTS)
    assert unscented[0].score == pytest.approx(unscented[1].score)

    ranked = score_and_rank(fs, [0.8, 0.0], goals, robot, WEIGHTS)
    assert ranked[0].frontier is fs[1]
    assert ranked[0].score - ranked[1].score == pytest.approx(15.0 * 0.8)


def test_strong_scent_outweighs_a_small_distance_advantage():
    near = 1.0                 # m, but heavily scented
    far = 3.0                  # m, unscented
    s_near = frontier_score(20, near, 0.9, WEIGHTS)
    s_far = frontier_score(20, far, 0.0, WEIGHTS)
    assert s_far > s_near      # 1.5*2 m = 3 < 15*0.9 = 13.5
    # But without scent the near one wins.
    assert frontier_score(20, near, 0.0, WEIGHTS) > s_far


def test_blacklist_and_min_goal_dist_filter_candidates():
    fs, robot = _two_identical_frontiers()
    goals = [f.goal for f in fs]
    ranked = score_and_rank(fs, [0.0, 0.0], goals, robot, WEIGHTS,
                            blacklist=[fs[0].goal], blacklist_radius=0.6)
    assert [r.frontier for r in ranked] == [fs[1]]
    assert score_and_rank(fs, [0.0, 0.0], goals, fs[0].goal, WEIGHTS,
                          min_goal_dist=0.3)[0].frontier is fs[1]


def test_is_blacklisted_radius():
    assert is_blacklisted(1.0, 1.0, [(1.5, 1.0)], 0.6)
    assert not is_blacklisted(1.0, 1.0, [(1.7, 1.0)], 0.6)
    assert not is_blacklisted(1.0, 1.0, [], 0.6)


def test_find_cluster_near_tracks_active_goal():
    fs, robot = _two_identical_frontiers()
    ranked = score_and_rank(fs, [0.0, 0.0], [f.goal for f in fs], robot,
                            WEIGHTS)
    gx, gy = fs[0].goal
    assert find_cluster_near(ranked, gx + 0.1, gy, 0.6).frontier is fs[0]
    assert find_cluster_near(ranked, gx + 5.0, gy, 0.6) is None


# ---------------------------------------------------------------------------
# Scent sampling on the shared grid (world frame)
# ---------------------------------------------------------------------------

def test_scent_sampled_at_world_goal_penalises_trail():
    scent = np.zeros((100, 100), dtype=np.float32)
    kernel = create_gaussian_kernel(0.25, 0.2)
    # A teammate's trail along y = -5 from x = -5 to x = 0.
    for x in np.arange(-5.0, 0.01, 0.2):
        stamp_grid(scent, *world_to_grid(x, -5.0, -10, -10, 0.2, 100, 100),
                   kernel, 1.0, 1.0)
    on_trail = sample_region_mean(scent, -2.5, -5.0, 0.75, -10, -10, 0.2)
    off_trail = sample_region_mean(scent, -2.5, 3.0, 0.75, -10, -10, 0.2)
    # One full-strength trail line fills ~1/4 of a 0.75 m disc -> ~0.25.
    assert on_trail > 0.2 and off_trail == 0.0
    assert frontier_score(20, 2.0, off_trail, WEIGHTS) > \
        frontier_score(20, 2.0, on_trail, WEIGHTS)


# ---------------------------------------------------------------------------
# New-goal candidates (fix for the "goal cancelled when close" stall)
# ---------------------------------------------------------------------------

def test_new_goal_candidates_skip_close_frontiers_while_far_ones_exist():
    fs, _ = _two_identical_frontiers()
    robot = fs[0].goal                    # standing on frontier 0
    ranked = score_and_rank(fs, [0.0, 0.0], [f.goal for f in fs], robot,
                            WEIGHTS)
    assert len(ranked) == 2               # close frontiers are kept in ranked
    cands = new_goal_candidates(ranked, 0.5)
    assert [c.frontier for c in cands] == [fs[1]]


def test_new_goal_candidates_fall_back_when_only_close_ones_left():
    fs, _ = _two_identical_frontiers()
    only_close = [fs[0]]
    robot = (fs[0].goal[0] + 0.2, fs[0].goal[1])   # 0.2 m from the frontier
    ranked = score_and_rank(only_close, [0.0], [fs[0].goal], robot, WEIGHTS)
    cands = new_goal_candidates(ranked, 0.5)
    assert [c.frontier for c in cands] == [fs[0]]   # robot keeps going
    assert new_goal_candidates([], 0.5) == []


def test_active_goal_still_found_when_robot_is_close():
    # The stall: the robot got within min_goal_dist of its goal, the goal's
    # frontier was filtered out, and the goal was wrongly seen as explored.
    fs, _ = _two_identical_frontiers()
    gx, gy = fs[0].goal
    robot = (gx - 0.25, gy)               # drove 0.25 m of a 0.5 m goal
    ranked = score_and_rank(fs, [0.0, 0.0], [f.goal for f in fs], robot,
                            WEIGHTS)      # no min_goal_dist filter here
    assert find_cluster_near(ranked, gx, gy, 0.6).frontier is fs[0]