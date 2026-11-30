# swarm_sim — Group 3 simulation package

Owner: Ningyu Shang. Ubuntu 24.04, ROS 2 Jazzy and Gazebo Harmonic.

## Build

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-robot-state-publisher \
                 ros-jazzy-tf2-ros ros-jazzy-tf2-tools ros-jazzy-teleop-twist-keyboard
mkdir -p ~/swarm_ws/src && cd ~/swarm_ws/src   # put swarm_sim/ here
cd ~/swarm_ws && source /opt/ros/jazzy/setup.bash
colcon build --symlink-install && source install/setup.bash
```

## Run

```bash
ros2 launch swarm_sim sim.launch.py setup:=trail_swarm num_robots:=5 world:=maze_1
```

| Argument | Values | Default |
|---|---|---|
| `setup` | `expensive`, `trail_swarm`, `slam_swarm`, `slam_trail_swarm` | `trail_swarm` |
| `num_robots` | 1–5 (forced to 1 for `expensive`) | 3 |
| `world` | `maze_1`, `maze_2`, `maze_3` | `maze_1` |
| `target_x`, `target_y` | metres in the world frame | per maze, see `config/maze_bounds.yaml` |
| `headless` | `true` / `false` | `false` |

## Interface contract (for teammates)

**Worlds:** every maze is the same 20 m × 20 m box, with x and y in [-10, 10]. The numbers are in `config/maze_bounds.yaml`. Read them from that file instead of hard-coding them. Floor plans are in `tools/maze_preview.png`.

**Robots:** they are named `robot_1` … `robot_5`. The `expensive` setup uses `robot_1` only. Start poses (x0, y0, θ0) are in `config/nest_poses.yaml`.

| Topic per robot | Type | Direction |
|---|---|---|
| `/robot_i/scan` | sensor_msgs/LaserScan | Gazebo → ROS |
| `/robot_i/odom` | nav_msgs/Odometry | Gazebo → ROS |
| `/robot_i/cmd_vel` | geometry_msgs/Twist | ROS → Gazebo |
| `/robot_i/joint_states` | sensor_msgs/JointState | Gazebo → ROS |

Use `/clock` with `use_sim_time: true`.

**TF:** all frames go on the global `/tf` and `/tf_static`, prefixed with the robot name.

```
trail_swarm:  world → robot_i/odom → robot_i/base_link → robot_i/lidar_link
SLAM setups:  world → robot_i/map  → robot_i/odom → robot_i/base_link → ...
                       (static, this pkg) (slam_toolbox)    (Gazebo DiffDrive)
also:         world → nest,   world → target
```

slam_toolbox must use `map_frame: robot_i/map`, `odom_frame: robot_i/odom` and `base_frame: robot_i/base_link`. The map origin is the robot's start pose, which is slam_toolbox's default behaviour.

**Robot variants:** both variants have the same body, wheels and DiffDrive. The lidar has 360 beams at 10 Hz, with a range of 3.5 m on the cheap robot and 12 m on the expensive one (`config/robot_types.yaml`). Controllers must all respect the same agreed maximum speed.

## Changing the mazes

Edit the `MAZES` dict in `tools/make_mazes.py`, then run `python3 tools/make_mazes.py` and rebuild. The script regenerates `worlds/*.sdf`, `config/maze_bounds.yaml` and the preview image. It fails if a spawn or target point is too close to a wall. Do not edit the `.sdf` files by hand.

## Not done yet

- Odometry drift noise (Assignment 1 model)
- Mid-run robot shutdown
- Target-found detection
