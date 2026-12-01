# Task 3: tuning Nav2 in maze_1, maze_2 and maze_3

Package: `swarm_slam` (SLAM part, Group 3, "One expensive robot or a cheap swarm?").
ROS 2 Jazzy, Gazebo Harmonic, slam_toolbox (online async), Nav2 (NavFn + Regulated Pure Pursuit).

## 1. Setup

| Item | Value |
|---|---|
| Robot | 1 cheap robot (`setup:=slam_swarm num_robots:=1`), 3.5 m lidar, start at world (-8.5, -9.2) |
| Odometry | **drifted**: Adam's `odom_drift` via `drift.launch.py` (noise 5 %, seed 0) + `odom_drift_tf` |
| SLAM | `slam_bringup.launch.py lidar_range:=3.5 odom_frame:=odom_drift odom_topic:=odom_drift` |
| Driver | `scripts/drive_route.py`: a fixed list of waypoints per maze (room centres, corridor ends) |
| Runner | `scripts/explore_run.sh MAZE 3.5 30 TAG route`: starts everything, waits for the route to end, saves the map, runs `map_report.py`, counts Nav2 events from the logs, writes `summary.txt` |
| Speed limits | 0.2 m/s, 1.0 rad/s (team limits) |
| VM | Ubuntu 24.04 arm64 in UTM, 6 cores, sim headless with software OpenGL, near real time |

The route driver is used on purpose: it gives every setting the same goals, so differences
come from Nav2, not from the explorer's choices. (The explorer has its own short-lidar issue,
reported to the pheromone_grid owner; see `slam_tuning.md` section 11.)

Before the baseline, the robot outline was corrected: the Task 1 footprint was the body only
(0.30 x 0.24 m), but the wheels reach y = +/-0.155 m (swarm_sim `robot.urdf.xacro`:
`wheel_sep` 0.28 m, wheel width 0.03 m), so the footprint is now 0.30 x 0.31 m.

## 2. Results (one run per maze and setting)

| Maze | Setting | Waypoints | Time (sim) | Coverage | Collision stops | Recoveries | Planner failures | Failed goals | Outside maze | Odometry error at end |
|---|---|---|---|---|---|---|---|---|---|---|
| maze_1 corridors | baseline | 9/9 | 684 s | 87.1 % | 19 | 1 | 5 | 4 | 6.48 m2 | 0.42 m, +0.8 deg |
| maze_1 | tuned1 | 9/9 | 1646 s | 93.0 % | 0 | 0 | 0 | 0 (3 timeouts) | 3.95 m2 | 1.30 m, -0.5 deg |
| maze_1 | **tuned2** | **9/9** | **500 s** | **92.7 %** | **0** | **0** | **0** | 1 | 2.21 m2 | 0.74 m, +3.0 deg |
| maze_2 rooms + doors | baseline (old route) | 4/10 | 518 s, then stuck | 36.1 % | 230 | 21 | 45 | 9 | 0 | 0.26 m, +2.5 deg |
| maze_2 | tuned1 | 18/18 | 394 s | 57.6 % | 0 | 0 | 0 | 0 | 0 | 1.14 m, -5.8 deg |
| maze_2 | **tuned2** | **18/18** | **367 s** | **61.0 %** | **0** | **0** | **0** | **0** | 0.91 m2 | 0.76 m, -3.5 deg |
| maze_3 open + pillars | baseline | 2/8 | 556 s, then stuck | 27.8 % | 14 | 13 | 47 | 4 | 0 | 0.63 m, -4.5 deg |
| maze_3 | tuned1 | 8/8 | 851 s | 64.2 % | 67 | 3 | 4 | 0 (1 timeout) | 0.37 m2 | 1.19 m, +4.4 deg |
| maze_3 | **tuned2** | **8/8** | **462 s** | **73.0 %** | **0** | **0** | **0** | **0** | 2.01 m2 | 0.27 m, +0.4 deg |

Coverage = free map area / reachable free floor (maze_1 383.52, maze_2 343.75, maze_3 374.57 m2).
"Collision stops" = Regulated Pure Pursuit's "detected collision ahead" (the robot stops
before contact; there was no contact in any run). Raw summaries: `task3_results/`.

| maze_2 baseline (stuck at the door to the centre room) | maze_2 tuned2 |
|---|---|
| ![](figures/task3_maze_2_baseline.png) | ![](figures/task3_maze_2_tuned2.png) |

| maze_1 tuned2 | maze_3 tuned2 |
|---|---|
| ![](figures/task3_maze_1_tuned2.png) | ![](figures/task3_maze_3_tuned2.png) |

## 3. Finding 1: the planning map ended where the SLAM map ended

**What we saw.** In maze_2 the robot mapped the left column of rooms and then stopped at the
door into the 7 m wide centre room; in maze_3 it stopped in the open pillar field. Every later
waypoint ended with "the map does not grow towards it" (36.1 % and 27.8 % coverage).

**Why.** Two effects together:
* The global costmap was not rolling and had a static layer. Nav2's `StaticLayer::processMap`
  then resizes the whole costmap to the size of each new SLAM map, so NavFn rejects any goal
  past the edge of the SLAM map.
* The 3.5 m lidar cannot push the SLAM map into a big open area: beams that hit nothing mark no
  free space in slam_toolbox (`slam_tuning.md`, Finding 1), and from a doorway the far walls of
  a 7 m room are out of range. So the map, and with it the planning area, stops at the door.

**Fix (tuned1).** The global costmap is a **rolling window of 42 x 42 m** (it holds the whole
20 x 20 m maze from any position) at **0.1 m** (420 x 420 cells, so NavFn stays fast), updated
**3 Hz** instead of 1 Hz. Goals in unseen space are now valid, and the robot drives into new
rooms. maze_2: 4/10 -> 18/18 waypoints; maze_3: 2/8 -> 8/8.

Also in tuned1: inflation radius 0.35 -> **0.55 m** and cost scaling 4.0 -> **3.0** in both
costmaps (paths keep further from walls and door posts; the centre of a 1.5 m door is still
cost-free), the route sends waypoints straight to Nav2 (no hops inside the SLAM map; `--hops`
restores the old behaviour), and the maze_2 route goes through the door centres (the old route's
straight legs ran into the wall ends beside two doors: 56 and 57 collision stops there).

## 4. Finding 2: the planner avoided unknown space

**What we saw.** With tuned1, maze_1 took 1646 s instead of 684 s. On the three 16 m corridor
legs the robot left the corridor it was meant to follow and went back into the corridor it had
already mapped (for example it was at (12.1, 13.3) in the map frame while heading along y = 17.2).
There it found no way back up, reported "failed to make progress" and was cancelled after 300 s.

**Why.** With `track_unknown_space: true` the planner gives unknown cells nearly the cost of an
obstacle. With a 3.5 m lidar the middle of the corridor ahead is still unknown, so a detour
through the known corridor looked cheaper than driving straight on.

**Fix (tuned2).** `track_unknown_space: false` in the global costmap: unknown space counts as
free for planning ("optimistic" planning, the usual choice when exploring). Walls still enter
the plan as soon as the lidar sees them (obstacle layer, 3 Hz), and the local costmap and the
controller's collision check still stop the robot before any wall. Result: corridor legs take
82-87 s (the minimum at 0.2 m/s is 80 s), maze_1 500 s, and **no collision stops, recoveries or
planner failures in any of the three mazes**.

## 5. Final Nav2 settings (changed from Task 1)

| Parameter | Task 1 | Final (tuned2) | Why |
|---|---|---|---|
| footprint | 0.30 x 0.24 m | 0.30 x 0.31 m | include the wheels |
| global costmap `rolling_window`, `width`/`height` | false (size of the SLAM map) | true, 42 x 42 m | goals in unseen space must be valid (Finding 1) |
| global costmap `resolution` | 0.05 m | 0.1 m | keeps the larger costmap and NavFn fast |
| global costmap `update_frequency` | 1 Hz | 3 Hz | new walls reach the plan sooner |
| global costmap `track_unknown_space` | true | false | no detours around unknown space (Finding 2) |
| inflation radius / cost scaling (both costmaps) | 0.35 m / 4.0 | 0.55 m / 3.0 | keep paths away from walls and door posts |

Unchanged: Regulated Pure Pursuit (0.2 m/s, rotate to heading 1.0 rad/s, collision detection on),
NavFn (`allow_unknown: true`, tolerance 0.5 m), goal tolerance 0.30 m (heading ignored), local
costmap 3 x 3 m rolling at 0.05 m.

## 6. Limitations

* One run per maze and setting, no repeats; drift differs between runs (same seed, but the
  noise depends on how the robot moves).
* Scripted routes, not the explorer. Route coverage depends on where the waypoints are; maze_2's
  baseline used the old 10-waypoint route.
* Coverage under-counts what the 3.5 m lidar saw: big rooms keep "unknown" corners because beams
  that hit nothing mark nothing.
* The SLAM maps are slightly rotated (up to about 2-3 degrees), which is where the few square
  metres "outside the maze" come from; this is a SLAM effect, not Nav2.
* Every run log ends with slam_toolbox exiting with code -6. This happens while the runner shuts
  everything down (it is the last line, after all other nodes have finished), not while driving.
* The expensive robot (12 m lidar) was tested in Task 4 with the Task 1 Nav2 settings; it should
  be re-run with these final settings.

## 7. How to reproduce

```bash
# final settings are in config/nav2_base.yaml; build swarm_slam, then for each maze:
bash ~/team_ws/src/swarm-vs-slam/swarm_slam/scripts/explore_run.sh maze_1 3.5 30 tuned2 route
bash ~/team_ws/src/swarm-vs-slam/swarm_slam/scripts/explore_run.sh maze_2 3.5 30 tuned2 route
bash ~/team_ws/src/swarm-vs-slam/swarm_slam/scripts/explore_run.sh maze_3 3.5 30 tuned2 route
# results: ~/slam_runs/explore/<run>/summary.txt, map.pgm, map_view.png, *.log
```

## 8. Viva questions

* *Why did the robot stop at the doors in maze_2?* The planning map was the size of the SLAM map,
  and the short lidar could not extend the SLAM map into a 7 m room, so Nav2 had nowhere valid to
  send it. A rolling 42 m planning window fixed it.
* *Is it safe to treat unknown space as free?* For planning, yes: it is only a guess about where
  to go. Driving is still checked against what the lidar sees right now (local costmap and the
  controller's collision check); the robot never touched a wall in any run.
* *Why 0.1 m resolution for the global costmap?* 42 m at 0.05 m would be 840 x 840 cells; at 0.1 m
  it is 420 x 420, a quarter of the work for NavFn, and a 1.5 m door is still 15 cells wide.
