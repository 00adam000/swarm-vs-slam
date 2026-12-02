# Task 2: tuning slam_toolbox for the cheap robot's 3.5 m lidar

Package: `swarm_slam` (SLAM part, Group 3, "One expensive robot or a cheap swarm?").
ROS 2 Jazzy, Gazebo Harmonic, slam_toolbox 2.8 (online async), Nav2 1.3.
All source-code statements below were checked in the Jazzy sources of slam_toolbox (its
Karto library), Nav2 and gz-sensors.

## 1. Setup

| Item | Value |
|---|---|
| World | `maze_1` (serpentine, 4 m wide corridors, 20 x 20 m) |
| Robots | 1 (`setup:=slam_swarm num_robots:=1`, robot_1 starts at world (-8.5, -9.2), yaw 0) |
| Lidar | 3.5 m, 360 beams, 10 Hz (the cheap robot) |
| Odometry | **clean** Gazebo wheel odometry (`robot_1/odom`), no drift |
| SLAM + Nav2 | `slam_bringup.launch.py num_robots:=1 lidar_range:=3.5` (0.2 m/s, 1.0 rad/s) |
| Driver | `scripts/drive_route.py maze_1`: 9 waypoints (the far end of every corridor) |
| VM | Ubuntu 24.04 arm64 in UTM, 6 cores, 9.7 GB RAM, sim headless with software OpenGL |

**Why a special driver.** Nav2's global costmap is resized to the current SLAM map by its
static layer (no parameter stops this), and NavFn rejects any goal outside it
("Goal Coordinates ... was outside bounds") before its goal tolerance is used. So a waypoint
the robot has not mapped yet cannot be sent as a goal. `drive_route.py` therefore sends
*hops*: the cell inside the current map, nearest to the waypoint, at least 0.35 m from any
wall and 0.55 m from the map edge. When the waypoint itself is inside the map it is sent
directly. Nav2 and SLAM are not changed by this, so the real explorer later (frontier goals,
always inside the map) is unaffected.

**What is measured (no ground truth is used):**

- **map->odom correction**, printed after every waypoint. slam_toolbox publishes
  map -> odom = how far it moves the robot away from what odometry says. With clean
  odometry the right answer is almost zero, so this correction *is* SLAM's own error
  (assuming Gazebo's wheel odometry is close to the truth, which it is apart from tiny slip).
- **Coverage** = free area in the SLAM map / reachable free floor of the maze
  (383.52 m2 for maze_1: 19.85 x 19.85 m inside the outer walls minus the inner walls,
  worked out from the wall boxes in `swarm_sim/worlds/maze_1.sdf`).
- **Known cells outside the maze.** The walls are 1 m high and the lidar scans 0.15 m above the floor,
  so it can never see past the outer walls. Any known cell outside them is a map error.
- **slam_toolbox CPU** (average since start, from `ps`) and Nav2 success per waypoint.

`scripts/map_report.py` reads a saved map (`.pgm` + `.yaml`) and prints size, origin, known
area, coverage and the outside-maze count, and writes a `_view.png`.

## 2. Finding 1: beams that hit nothing mark nothing

**What we saw.** First run (old values, hops only on known free cells): 0/9 waypoints, the map
stopped at 164 x 79 cells (5.0 % coverage). The picture showed a white corridor behind the
robot and grey (unknown) straight ahead (figure 1).

**Why.** slam_toolbox's Karto ignores any reading at or beyond the scan's `range_max`
(`OccupancyGrid::AddScan`: `rangeReading >= maxRange` -> "ignore these readings"). A beam that
hits nothing (inf, or exactly range_max) therefore marks **no free space at all**. In a 4 m
corridor seen from the middle, only beams more than about 35 degrees off the corridor axis hit a
wall within 3.5 m, so a wedge straight ahead stays unknown until the robot drives into it.
The old driver only chose known *free* cells for hops, found none ahead, and gave up.

**Why we did NOT fake the missing readings.** The tempting fix is a scan relay that turns
"no hit" into "3.45 m" so Karto draws free space there (Cartographer has a setting for this,
`missing_data_ray_length`). In slam_toolbox that would be harmful: Karto's scan matcher uses
**every finite reading**, including those beyond `max_laser_range`
(`ScanMatcher::FindValidPoints` and `GridIndexLookup::ComputeOffsets` both use the unfiltered
point list; only inf/NaN are skipped). The fake 3.45 m readings would become a circle of
imaginary walls around the robot in every scan and would pull each match towards the previous
one. `max_laser_range` only clips readings for *drawing* the map, not for matching.

**Fix.** Hops may also go into **unknown** cells inside the map. NavFn already plans through
unknown space (`allow_unknown: true`). SLAM and Nav2 are unchanged.

## 3. Finding 2: corridor degeneracy (the map slides along corridors)

**What we saw.** Baseline (old values, new driver): 1/9 waypoints, and with *perfect*
odometry slam_toolbox moved the robot up to **2.24 m backwards along the corridor**
(map->odom x = -2.24 m), 0.38 m sideways and about 2 degrees. 104 known cells lay outside the
maze (figure 2).

**How slam_toolbox weighs odometry against the scan.** Each new scan is matched in a small
window around the pose that odometry predicts (last corrected pose + odometry delta).
Every candidate pose gets

    score = scan_fit x distance_penalty x angle_penalty
    distance_penalty = max(1 - 0.2 * d^2 / distance_variance_penalty^2, minimum_distance_penalty)
    angle_penalty    = max(1 - 0.2 * dtheta^2 / angle_variance_penalty^2, minimum_angle_penalty)

where d and dtheta are how far the candidate is from the odometry prediction (Karto
`ScanMatcher`, gain 0.2; the ROS values are standard deviations that Karto squares).
So `*_variance_penalty` means "how far odometry may be wrong": **smaller = trust odometry
more**; a higher `minimum_*_penalty` floor = trust odometry less. Loop closures are matched
without these penalties.

**Why it slides.** A scan is matched against the last 10 scans, which all lie *behind* the
robot. Its newest wall points ahead have nothing to match yet, so shifting the scan slightly
backwards always fits a little better. In a plain corridor nothing else pushes back, and with
`distance_variance_penalty: 0.5` odometry had almost no say: a 10 cm shift cost only 0.8 % of
the score. Small backward shifts added up to 2.24 m. When the robot later drove the other way,
part of it came back, which fits this explanation.

| distance_variance_penalty | 2 cm off | 5 cm | 10 cm | 15 cm |
|---|---|---|---|---|
| 0.5 (old) | 0.03 % | 0.2 % | 0.8 % | 1.8 % |
| 0.3 (Karto's own default) | 0.09 % | 0.6 % | 2.2 % | 5 % |
| **0.1 (new)** | **0.8 %** | **5 %** | **20 %** | **45 %** |

**Fix (Run 1).** `distance_variance_penalty` 0.5 -> 0.1, `angle_variance_penalty` 1.0 -> 0.35,
search window `correlation_search_space_dimension` 0.5 -> 0.3. Result: 9/9 waypoints and the
slide along corridors dropped from 2.24 m to at most 0.74 m.

## 4. Finding 3: heading drift that built up leg by leg

**What we saw in Run 1.** The heading correction changed by about -2 to -3 degrees on each
leftward corridor leg and +1 to +2 degrees on each rightward one, reaching **-5.8 degrees**.
The sideways error (+1.35 m) follows from it: 5.8 degrees over 16 m is about 1.6 m. Each
leg starts with a U-turn through the gap, and with one reading per waypoint we cannot say
whether the turn or the corridor after it caused most of it. With a 0.35 rad (20 degree)
heading prior, a 2 degree change cost only 0.2 % of the score, so small per-scan biases
were free to add up.

**Fix (Run 2).** `angle_variance_penalty` 0.35 -> 0.1 rad (about 6 degrees). A 0.6 degree
correction (one step of realistic heading drift) still costs only 0.2 %, 2 degrees costs 2.4 %,
and beyond about 4 degrees the 0.9 floor caps the cost at 10 %, so a real large slip can still
be corrected. Result: heading stayed between +0.8 and +3.2 degrees and **no longer
accumulated** (end +1.8 degrees instead of -4.6), the slide along corridors stayed under
0.3 m, and the map covered 83.1 % of the maze (figure 3).

## 5. Parameters

Only these five values changed; every robot (cheap and expensive) uses the same file, only
`max_laser_range` follows the lidar.

| Parameter | Old (Task 1) | Run 1 | Run 2 (final) | Why |
|---|---|---|---|---|
| `distance_variance_penalty` | 0.5 | 0.1 | 0.1 | stop the slide along plain corridors; a 2 cm correction still costs < 1 % |
| `angle_variance_penalty` | 1.0 | 0.35 | 0.1 | stop heading building up leg by leg; 0.6 deg still costs 0.2 % |
| `correlation_search_space_dimension` | 0.5 | 0.3 | 0.3 | +/-0.15 m (Karto's default) is plenty for ~1 cm odometry error per step; limits the worst slide |
| `map_update_interval` | 2.0 | 5.0 | 5.0 | the map is rebuilt from all scans each time; the robot moves 1 m in 5 s |
| `loop_search_space_dimension` | 8.0 | 4.0 | 4.0 | +/-2 m covers the error after a loop; 8 m around a 3.5 m scan invites false matches |

Kept on purpose: `max_laser_range` = lidar range (lower only throws away real wall hits);
`resolution` 0.05 (1.5 m doors = 30 cells); `minimum_travel_heading` 0.3 and `minimum_travel_distance` 0.3, the latter changed to 0.15 on 1 Dec, see section 11 (scans
0.3 m apart still overlap > 90 %); scan buffer 10 scans (the last 3 m, inside the range);
`loop_search_maximum_distance` 3.0 and `loop_match_minimum_chain_size` 10 (guards against
look-alike corridors); `minimum_distance_penalty` 0.5 and `minimum_angle_penalty` 0.9;
smear 0.1; `link_match_minimum_response_fine` 0.1.

## 6. Results (maze_1, 3.5 m lidar, clean odometry, one run each)

| | Stuck run | Baseline (v2) | Run 1 | Run 2 (final) |
|---|---|---|---|---|
| slam values | old | old | Run 1 | Run 2 |
| Driver hops | known free only | free + unknown | free + unknown | free + unknown |
| Waypoints reached | 0/9 | 1/9 | 9/9 | **9/9** |
| Sim time | 104 s (gave up) | 683 s | 707 s | 689 s |
| slam_toolbox CPU | 6.4 % | 6.5 % | 6.9 % | 6.6 % |
| Map size (cells) | 164 x 79 | 361 x 170 | 409 x 424 | 402 x 414 |
| Known area | 20.25 m2 | 114.83 m2 | not saved | 333.68 m2 |
| Coverage | 5.0 % | 28.3 % | not saved | **83.1 %** |
| Known cells outside the maze | 0 | 104 (0.26 m2) | not saved | 1851 (4.63 m2) |
| Worst correction along x | -0.11 m | **-2.24 m** | -0.74 m | -0.29 m |
| Worst correction along y | +0.03 m | +0.38 m | +1.35 m | -0.68 m |
| Heading correction range | -0.4..+0.6 deg | -1.7..-2.1 deg | -1.4..-5.8 deg | +0.8..+3.2 deg |
| Heading at the end | -0.4 deg | -1.8 deg | -4.6 deg | +1.8 deg |

Notes: the stuck run hardly moved, so its small errors mean little. The outside-maze count is
not comparable between runs that mapped different amounts: the baseline only mapped the
bottom 8.5 m, Run 2 mapped the whole maze, and a small heading error displaces the far end of
the map most. Run 1's map was lost when the VM froze at the map-saving step; `drive_route.py`
now saves the map after every waypoint (`--save`).

## 7. Figures

Figure 1: the stuck run (before the unknown-hop fix): unknown wedge straight ahead.

![stuck run](figures/task2_maze1_stuck_before_hopfix.png)

Figure 2: the baseline (old values): the map slides along the corridors.

![baseline](figures/task2_maze1_baseline.png)

Figure 3: Run 2 (final values): the whole maze, small residual rotation at the top.

![run 2](figures/task2_maze1_run2_final.png)

The Task 1 TF tree (`frames_*.pdf`) is also in `figures/`.

## 8. Limitations

- **Residual heading error of 1-3 degrees.** About 0.6 m over 20 m, which is where the
  4.63 m2 of known cells beyond the top wall come from (map height 20.70 m instead of 20.15 m).
- **Clean odometry only.** The final runs will use drifting odometry (`odom_drift`). The
  odometry prior was chosen so realistic per-step drift (about 1 cm, 0.6 degrees) still costs
  under 1 %, but this must be re-checked with drift.
- **Only maze_1 was tested, one run per setting**, no repeats.
- **Map coverage under-counts what a short lidar "saw".** Beams that hit nothing mark no free
  space, so open areas stay unknown longer for the 3.5 m robot than for the 12 m robot. For
  comparing setups, coverage from the ground-truth path (the team's logger) avoids this.
- **The VM froze under load** twice (a first baseline attempt, and Run 1 at the map-saving step).
  Running the sim with `nice -n 10` and saving the map during the drive avoided it in Run 2.
- The changes to `map_update_interval` and the loop window had no measurable CPU effect with
  one robot (6.4-6.9 % in all runs); they are kept for the 3-5 robot runs.

**Not yet tested (future work):** maze_2 (rooms; it has a sealed room, reachable free floor
343.75 m2), maze_3 (pillars, 374.57 m2), the same values with the 12 m lidar
(`setup:=expensive`, `lidar_range:=12.0`), drifting odometry, and the next candidates if
sliding returns: `link_match_minimum_response_fine` (those links are scored without the
odometry penalty) and the smear deviation.

## 9. How to reproduce one run

Terminal 1 (sim):
`LIBGL_ALWAYS_SOFTWARE=1 nice -n 10 ros2 launch swarm_sim sim.launch.py setup:=slam_swarm num_robots:=1 world:=maze_1 headless:=true`

Terminal 2 (SLAM + Nav2):
`ros2 launch swarm_slam slam_bringup.launch.py num_robots:=1 lidar_range:=3.5`

Terminal 3 (drive, saving the map after every waypoint):
`scripts/drive_route.py maze_1 --save ~/slam_runs/maze_1_run | tee ~/slam_runs/maze_1_run.log`

Then stop everything and run `scripts/map_report.py ~/slam_runs/maze_1_run maze_1`.

## 10. Viva questions

**Why not treat "no hit" as free space up to 3.5 m?**
In slam_toolbox the scan matcher uses every finite reading. Fake 3.45 m readings would act as
imaginary walls in scan matching and bend the map. The robot really does not know what is
ahead, so the honest map leaves it unknown, and I let Nav2 plan into unknown space instead.

**Why did the map slide with perfect odometry?**
In a plain corridor every position along it looks the same to a 3.5 m lidar, and each scan
is matched against scans behind it, which biases it slightly backwards. Odometry should break
that tie, but with the default `distance_variance_penalty` of 0.5 m it had almost no weight.

**Doesn't trusting odometry more defeat the point of SLAM?**
No. The penalty is quadratic: a correction of a couple of centimetres or under a degree,
the size of real drift per step, costs almost nothing, so SLAM still corrects drift wherever
the walls give information. Only large jumps that the walls cannot justify are resisted.
Along a featureless corridor nothing can correct drift anyway; the question is only whether
SLAM adds its own error on top.

**How do you know the map is wrong without ground truth?**
With clean odometry, slam_toolbox's map->odom correction should be about zero, so its size is
SLAM's error. And the lidar cannot see past the outer walls, so any known cell outside the maze
is an error.

**Why the hop driver instead of sending the waypoints directly?**
Nav2's static layer sizes the global costmap to the SLAM map and NavFn rejects goals outside
it, so goals must lie inside the known map. That is also how the real frontier explorer
behaves, so testing this way does not change Nav2.

**Is it fair to the 12 m robot if you tuned for 3.5 m?**
Every robot uses the same file; only `max_laser_range` follows the lidar. The changes make
SLAM trust odometry in the same way for both. The 12 m check has not been run yet, so I
cannot claim it works there until it is tested.

## 11. Update 1 Dec 2026: `minimum_travel_distance` 0.3 -> 0.15, and Task 4

### Why the change

* slam_toolbox only passes a scan on to Karto once the robot has moved at least
  sqrt(0.8) x `minimum_travel_distance` since the last scan it used. Its own scan filter checks
  **distance only**; `minimum_travel_heading` is only checked later, inside Karto. With 0.3 the
  robot had to move 0.27 m, and turning on the spot never added a scan.
* Found in the first Task 4 run (expensive robot, 12 m lidar, Zayan Ajward's
  `hybrid_frontier_node`):
  1. After the first scan the map had only 3.0 m2 free. It looked like a starburst: beyond about
     3 m the 1-degree beams are further apart than the 5 cm cells, and Karto only marks a cell
     free after 2 beams pass through it (`min_pass_through` 2).
  2. The explorer's first goal was 0.5 m away. The robot drove 0.25 m, then the goal was inside
     the explorer's `min_goal_dist` (0.5 m), so it was cancelled and the robot stopped.
  3. 0.25 m is 2 cm short of 0.27 m, so no second scan was ever added. The map, and with it the
     explorer's choice, stayed frozen for 15 minutes.
  4. Two spins on the spot (more than 2 rad each) added no scan, which confirms that turning
     alone never updates the map.
* With 0.15 (0.13 m effective) a new scan arrives about every 0.7 s at 0.2 m/s, and the robot
  can no longer stop just under the threshold. slam_toolbox CPU stayed low.
* The Task 2 results (section 6) were measured with 0.3. Task 3 re-runs the 3.5 m robot with 0.15.

### Task 4: the expensive robot explores maze_1 on its own

| Item | Value |
|---|---|
| Sim | `sim.launch.py setup:=expensive world:=maze_1 headless:=true` (12 m lidar) |
| SLAM + Nav2 | `slam_bringup.launch.py num_robots:=1 lidar_range:=12.0` |
| Explorer | `hybrid_swarm_coordination.launch.py num_robots:=1 w_scent:=0.0 launch_bringup:=false` (pheromone_grid, no scent) |
| Odometry | **clean** Gazebo odometry (the odom_drift adapter is not built yet) |
| End | explorer reported "no reachable frontiers" after goal id #60 (ids go up by 2 per goal, so about 30 frontier goals) |
| Time | about 8 minutes wall clock, from the explorer log (the sim ran close to real time) |
| Map | 400 x 402 cells = 20.00 x 20.10 m |
| Known area | 392.89 m2 (free 375.46, occupied 17.43), unknown 9.12 m2 |
| Coverage | free 375.46 / reachable free floor 383.52 m2 = **97.9 %** |
| Known cells outside the maze | 0 |

![Task 4 map](figures/task4_expensive_maze1.png)

What the explorer needs from `swarm_slam`, and gets: the topic `/robot_1/map`, the TF
`robot_1/map -> robot_1/base_link` (slam_toolbox + Gazebo odometry), the TF `nest -> robot_1/map`
(via `world`, static, from swarm_sim) and the action `/robot_1/navigate_to_pose` (Nav2).
The explorer reads only this robot's own map: no maps are merged.

Limitations: one run, clean odometry. The `outside the grid` warnings in that run come from the
pheromone grid's default origin (-10, -10) in `nest`, which misses most of the maze; they do not
affect this run because `w_scent` is 0. Reported to the pheromone_grid owner.

Viva question: *Why did spinning the robot not update the map?* Because slam_toolbox's scan filter
only looks at the distance travelled since the last scan it used. A robot that turns but does not
move never gets a new scan into the map.

## 12. Drifted odometry (1 Dec 2026)

INTERFACE.md says the SLAM robots must use odometry built from `/robot_N/odom_drift`, the same
noise model the ant swarm uses. Until now every run used clean Gazebo odometry.

### How it works

* `launch/drift.launch.py` starts, for each robot, Adam's `ant_sandbox/odom_drift` node with the
  **same settings and seeds as his `maze.launch.py`** (noise_v 0.05, noise_w 0.05,
  heading_drift_per_m 0.0, seed 0 + k, start pose relative to the nest). Ants and SLAM robots
  therefore get identical noise.
* `swarm_slam/odom_drift_tf.py` (new node) turns the topic `/robot_N/odom_drift` into a TF.
  Gazebo already publishes `robot_N/odom -> robot_N/base_link`, and a frame can have only one
  parent, so the node publishes the frame above it:

  `robot_N/map -(slam_toolbox)-> robot_N/odom_drift -(odom_drift_tf)-> robot_N/odom -(Gazebo)-> robot_N/base_link`

  It picks `odom_drift -> odom` so that the whole chain `odom_drift -> base_link` equals the
  drifted pose (re-anchored once so that it starts where Gazebo's odometry starts). The drifted
  pose and Gazebo's pose are paired by time stamp (Adam's node copies the stamp).
* `slam_bringup.launch.py ... odom_frame:=odom_drift odom_topic:=odom_drift` makes slam_toolbox,
  the Nav2 costmaps and the controller use the drifted odometry. The explorer and the trail
  depositor read the robot's pose through TF, so they also see only drifted odometry corrected
  by this robot's own SLAM. Ground truth is not read anywhere on the robot side.

Run order: `sim.launch.py` -> `drift.launch.py num_robots:=N` ->
`slam_bringup.launch.py num_robots:=N ... odom_frame:=odom_drift odom_topic:=odom_drift` -> explorer.

### Task 4 again, with drift: expensive robot, maze_1, 12 m lidar, w_scent 0

| | Clean odometry (section 11) | Drifted odometry |
|---|---|---|
| Frontier goals sent | about 30 (last id #60) | 35 |
| First goal -> "no reachable frontiers" | about 8 min (estimated) | 430 s = 7.2 min (wall clock, sim near real time) |
| Map | 400 x 402 cells | 399 x 404 cells |
| Known area | 392.89 m2 | 391.90 m2 |
| Coverage of the reachable floor (383.52 m2) | **97.9 %** | **97.9 %** |
| Known cells outside the maze | 0 | 0 |
| Map edge past the bottom outer wall | none | 0.09 m (y -10.16 against -10.075) |
| Odometry error at the end | 0 (clean) | heading +1.51 deg; `odom_drift -> odom` offset 0.246 m |

![Task 4 with drift](figures/task4_expensive_maze1_drift.png)

Reading: with the team's default noise (5 % on speed and turn rate, no constant heading bias)
the 12 m lidar keeps the map almost exactly as good as with perfect odometry. The only visible
sign of drift is a 9 cm overshoot at one outer wall. SLAM corrected the 1.5 deg heading error and
the robot still explored the whole maze.

Note on the error figure: in this run the node logged the translation of the `odom_drift -> odom`
frame (0.246 m), not the robot's own position error. The two differ because the frame is rotated
by the heading error. From this commit on, the node logs the robot's real position and heading
error (drifted pose minus Gazebo pose).

Next: the same run with the cheap robot (3.5 m lidar, Task 3), where the scan matcher has less
to work with, and a stress test with `heading_drift_per_m` above 0 (value to agree with Adam so
both setups use it).
