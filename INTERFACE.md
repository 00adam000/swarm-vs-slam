# Interface contract (draft)

Status: draft from Adam (ant controller), for review by Ningyu (simulation), Zayan (pheromone grid), Muhammad (SLAM) and Mingyuan (logging).
Anything not listed here is internal to one package and can change freely.

> **For Muhammad (SLAM):** every SLAM robot (setups 1, 3 and 4) must get its odometry from `/robot_N/odom_drift`, not from the clean `/robot_N/odom`. This is a decision, not a proposal: it is how odometry drift reaches every setup equally (professor's point 2). slam_toolbox takes odometry from TF, so we still need to agree who publishes a per-robot odometry TF built from `odom_drift`, and under which frame names.

> **For Zayan (pheromone grid):** the final map is confirmed (see "Map" below). The grid must cover all of it: 80 x 80 cells of 0.25 m, origin (-10, -10) in `nest`, so x and y run from -10 to 10 m. Keep size and origin as parameters, not constants: the ant controller reads resolution, width, height and origin from every `OccupancyGrid` it receives and assumes no fixed size. A drifting robot can believe it is outside the map; the sandbox stub drops such deposits with a warning instead of clamping them to the edge, so scent never piles up along the border.

## Map

Confirmed by Mingyuan: the ground plane is 20 m x 20 m, centred at the world origin. Bounds: x and y from -10 to 10 m.

## Frames

| Frame | Meaning |
|---|---|
| `nest` | Shared frame for all robots. Origin at the nest centre, x/y on the floor. The trail grid lives in this frame. |
| `robot_N/base_link` | Robot body, centre of the chassis. |
| `robot_N/lidar_link` | Lidar sensor. |
| `robot_N/odom` | Gazebo's own (clean) wheel odometry frame. Only used by the drift node and logging. |

Every robot knows its start pose in `nest` (it starts at the nest). After that it only knows where it is from its own (drifting) odometry. No simulator ground truth is used for anything a robot decides or deposits.

## Per-robot topics (namespace `/robot_N`, N = 1..5)

| Topic | Type | Publisher | Notes |
|---|---|---|---|
| `/robot_N/cmd_vel` | `geometry_msgs/Twist` | controller | Same speed limits for every setup. |
| `/robot_N/scan` | `sensor_msgs/LaserScan` | Gazebo via bridge | 360 samples, 10 Hz. Range: cheap 3.5 m, expensive 12 m. |
| `/robot_N/odom` | `nav_msgs/Odometry` | Gazebo via bridge | Clean wheel odometry. For logging only (and as the drift node's input). No robot, controller or SLAM stack reads it. |
| `/robot_N/odom_drift` | `nav_msgs/Odometry` | drift node | Pose in `nest` frame with injected drift. The only odometry for every robot in every setup: the ant controller, trail deposits and reads, and slam_toolbox in setups 1, 3 and 4. |
| `/robot_N/target_detected` | `std_msgs/Bool` | target sensor node | True when the robot's own sensor sees the target (limited range, line of sight). See "Target sensor" below. |

## Target sensor

What every target sensor (the sandbox stub now, Ningyu's real one later) must assume, so all setups detect the target the same way:

- Field of view: 360° around the robot.
- Range: `detect_range` metres, measured from the lidar to the target's surface (stub default 1.5 m). Same value in every setup.
- Line of sight required: a wall between the robot and the target blocks detection. The stub checks this with the robot's own lidar ray towards the target.
- The robot only receives the `Bool` on `/robot_N/target_detected`. It never receives the target's position or its own true pose, and "found" means the first `true` it receives.

## Ground truth

| Topic | Type | Publisher | Notes |
|---|---|---|---|
| `/ground_truth/robot_N` | `geometry_msgs/PoseStamped` | Gazebo pose publisher via bridge | The simulator's true pose of robot N in the world frame. Used only by the target sensor stub (to play the simulator's part) and by metrics logging. Never read by any robot, controller or SLAM stack. |

## Pheromone grid

What the grid needs from a robot, and nothing more: for each deposit, a position `(x, y)` in `nest`, an amount, the robot id and the trail type. The position is the robot's own pose estimate in `nest`: `odom_drift` for ant robots, the robot's own SLAM pose for SLAM + trails robots. Neither uses ground truth, so drift moves where scent is laid.

| Topic | Type | Direction | Notes |
|---|---|---|---|
| `/pheromone/deposit` | `swarm_interfaces/PheromoneDeposit` | robots → grid | `header.frame_id` must be `nest`. `trail_type` is `EXPLORED` (0) or `TARGET` (1). |
| `/pheromone/explored` | `nav_msgs/OccupancyGrid` | grid → robots | Values 0–100, `nest` frame, 2 Hz, transient-local QoS. |
| `/pheromone/target` | `nav_msgs/OccupancyGrid` | grid → robots | Same format. |

Reading: a robot looks up cells around the same pose it deposits with, so drift also moves where scent is read.

Default grid parameters: 0.25 m cells, 22 m x 22 m (88 x 88 cells), origin (-2.5, -2.8) in `nest`, so the grid covers the whole map plus a 1 m margin for drifted deposits. Evaporation as a fraction lost per second (default 0.0008), a cell reads 100 when it holds `saturation` units (default 10).

## What each setup uses

| Setup | Lidar | Own SLAM map | Deposits trails | Reads trails | Pose used for trails |
|---|---|---|---|---|---|
| 1 Expensive robot | 12 m | yes | no | no | n/a |
| 2 Trail swarm | 3.5 m | no | yes | yes | `odom_drift` |
| 3 SLAM swarm | 3.5 m | yes | no | no | n/a |
| 4 SLAM + trails swarm | 3.5 m | yes | yes | yes | own SLAM pose, converted to `nest` |

Setup 4: each robot deposits and reads with its own SLAM pose, converted into `nest` using its known start pose (its SLAM map starts where the robot started). Only deposits go to the grid; no map, scan or SLAM pose is shared with other robots, and maps are never merged. This keeps trail-grid localisation separate from SLAM map sharing (professor's point 3).

## Open questions

- Ningyu: target sensor type and topic, nest position per world, how drift settings are passed per setup.
- Ningyu and Zayan: the grid lives in `nest`, so origin (-10, -10) only matches the map bounds while the nest is at the world origin with the same axes. If a world puts the nest elsewhere, the grid origin must move to (-10 - nest_x, -10 - nest_y), or the nest stays at the world origin in every world.
- Muhammad: who publishes the per-robot odometry TF built from `odom_drift` for slam_toolbox, and the frame names (see note at the top).
- Muhammad and Ningyu: speed limits shared by every setup. The ant controller uses 0.2 m/s forward and 1.0 rad/s turning for now; Nav2's limits in setups 1, 3 and 4 must match whatever we agree.
- Mingyuan: ground truth for metrics comes from `/ground_truth/robot_N` and is logged by a separate logger node only, never read by robots.
