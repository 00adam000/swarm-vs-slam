# Task 5: SLAM-side metrics per robot per run

The team logger measures coverage, time to target and searched-twice for every setup from
ground truth. `swarm_slam` adds the SLAM-only numbers, one CSV row per robot per run:

| Column | Meaning |
|---|---|
| `run_id` | the team format `<setup>_<world>_n<robots>_s<seed>`, plus `_drift` or `_fail` for the extra tests, e.g. `slam_swarm_maze_2_n3_s0` (passed in as a parameter, so rows join with the team logger) |
| `robot` | robot_1 .. robot_N |
| `map_coverage_pct` | free area of the robot's **own** SLAM map / reachable free floor of the maze (maze_1 383.52, maze_2 343.75, maze_3 374.57 m2), same definition as `scripts/map_report.py` |
| `max_corr_xy_m` | largest SLAM correction during the run: x-y length of TF `robot_N/map -> robot_N/odom_drift`, sampled at 2 Hz (the map origin is the start pose, so this is how far SLAM had to move the drifted odometry) |
| `goals_succeeded` | Nav2 NavigateToPose goals of this robot that ended SUCCEEDED (`/robot_N/navigate_to_pose/_action/status`) |
| `slam_cpu_pct` | average CPU of this robot's slam_toolbox process over the run, 100 = one full core (`/proc`) |
| `nav2_cpu_pct` | the same for this robot's Nav2 processes together (controller, planner, behaviours, velocity smoother, bt_navigator, lifecycle manager) |
| `sim_start_s`, `sim_end_s` | simulation time (s) of the first and last sample, to match the team logger's time window |

Nothing here reads ground truth or another robot's data.

## How to use

With the sim and `slam_bringup.launch.py` running, start it before the robots move and press
Ctrl+C when the run ends:

```bash
ros2 run swarm_slam slam_metrics --ros-args -p run_id:=<run_id> -p num_robots:=3 \
    -p maze:=maze_2 -p use_sim_time:=true
# -> ~/slam_runs/metrics/<run_id>.csv  (rewritten every 10 s and on Ctrl+C)
# with clean odometry add: -p odom_frame:=odom
```

`scripts/explore_run.sh` starts it automatically (one robot) and copies the CSV to
`~/slam_runs/metrics/`. To join all runs into one table:

```bash
awk 'FNR == 1 && NR != 1 {next} 1' ~/slam_runs/metrics/*.csv > all_slam_metrics.csv
```

## Notes

* CPU is averaged over wall-clock time from when the node started (the VM runs the sim near
  real time). On the 6-core VM, 100 % = one core.
* `max_corr_xy_m` uses the latest TF at each sample; very short spikes between samples are not
  seen.
* Coverage under-counts what a 3.5 m lidar saw (beams that hit nothing mark no free space).
