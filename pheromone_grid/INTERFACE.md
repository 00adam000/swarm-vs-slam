# pheromone_grid

This package implements the **"Pheromone grid"** section of the repo's
top-level `INTERFACE.md`, plus the setup 4 (SLAM + trails) coordination.
The top-level `INTERFACE.md` is the contract; this file only adds
package-specific details.

## Nodes

| Executable | Runs in | What it does |
|---|---|---|
| `pheromone_grid_node` | setups 2 and 4 | The shared grid. Drop-in replacement for `ant_sandbox`'s `pheromone_stub` (same topics, parameters and maths). |
| `slam_trail_depositor` | setup 4, one per robot | Sends this robot's explored-trail deposits from its own SLAM pose, in `nest`. |
| `hybrid_frontier_node` | setup 4, one per robot | Chooses frontiers from this robot's private SLAM map, penalised by `/pheromone/explored`. Sends Nav2 goals. |
| `dummy_swarm_pub` | offline tests only | Fake deposits from 3 robots (no Gazebo, no TF). |

## Grid (as in INTERFACE.md)

| Topic | Type | Notes |
|---|---|---|
| `/pheromone/deposit` (in) | `swarm_interfaces/PheromoneDeposit` | `header.frame_id` must equal `grid_frame` (`nest`). `trail_type` 0 = EXPLORED, 1 = TARGET. Out-of-grid, wrong-frame, unknown-type, NaN or negative deposits are dropped with a throttled warning. |
| `/pheromone/explored` (out) | `nav_msgs/OccupancyGrid` | 0..100 (100 = `saturation` units), `grid_frame`, `publish_rate` Hz, reliable + transient local. |
| `/pheromone/target` (out) | `nav_msgs/OccupancyGrid` | Same format. |

Parameters (`config/pheromone_params.yaml`):

| Parameter | Default | Meaning |
|---|---|---|
| `grid_frame` | `nest` | Frame of deposits and published grids |
| `resolution` | `0.25` | m per cell |
| `width_m`, `height_m` | `20.0` | Grid size (80 x 80 cells) |
| `origin_x`, `origin_y` | `-10.0` | Grid corner in `grid_frame` |
| `explored_evaporation_rate` | `0.005` | Fraction lost per second |
| `target_evaporation_rate` | `0.005` | Fraction lost per second |
| `saturation` | `10.0` | Units that read as 100 |
| `publish_rate` | `2.0` | Hz |
| `deposit_radius_m` | `0.0` | 0 = whole amount into one cell (INTERFACE.md); > 0 spreads it over a small disc |

Each deposit adds `amount` to the cell containing (x, y); each tick every
cell is multiplied by `(1 - rate) ** dt`. Cells can hold more than
`saturation` (they read 100), exactly as in the stub.

> **Open question (INTERFACE.md):** swarm_sim puts the nest at world
> (-8.5, -8.2), so a grid at origin (-10, -10) in `nest` covers world x
> from -18.5 to 1.5 and y from -18.2 to 1.8. To cover the maze
> (world -10..10) in `nest`, set `origin_x: -1.5`, `origin_y: -1.8`.

## Setup 4: deposits and reads

* `slam_trail_depositor` looks up TF `nest -> robot_N/base_link`, which is
  `nest -> world -> robot_N/map` (static start pose) then
  `robot_N/map -> robot_N/odom -> robot_N/base_link` (the robot's own SLAM
  estimate). It sends `deposit_amount` (0.5) every `deposit_period_sec`
  (0.5 s) while moving, and nothing while standing still or while the pose is
  missing or stale. No ground truth, no other robot's data.
* `hybrid_frontier_node` converts each frontier from `robot_N/map` into
  `nest` with the same start pose, and samples `/pheromone/explored` there
  (mean within 0.75 m, as a fraction of saturation, 0..1).
* Frontier score: `w_size * min(size, 50) - w_dist * dist - w_scent * P`
  (`w_scent` 15.0; `w_scent:=0.0` gives the same explorer without scent).
* The pheromone is never put into Nav2's costmap. It only changes which
  frontier is chosen. Maps are never merged.

## Launch

| Setup | Command (after `sim.launch.py`) |
|---|---|
| 2 trail_swarm | `ros2 launch pheromone_grid pheromone_grid.launch.py` + ant controller |
| 4 slam_trail_swarm | `ros2 launch pheromone_grid hybrid_swarm_coordination.launch.py num_robots:=N` |
| 4 without scent | add `w_scent:=0.0` |

`robot_bringup.launch.py` (slam_toolbox + Nav2 per robot) is a stopgap
until the SLAM owner's bringup exists; `launch_bringup:=false` turns it off.
Its speed limits default to the ant controller's 0.2 m/s and 1.0 rad/s.
