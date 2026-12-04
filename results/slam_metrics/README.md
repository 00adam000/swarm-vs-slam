# SLAM drift correction (repeat runs)

Four repeat runs of the maze_1 heading-drift test (0.01 rad/m), seeds 0 and 3, setups 1 (`expensive`) and 3
(`slam_swarm`), with Muhammad's read-only `slam_metrics` node switched on. Same frozen code; the node only logs
and does not change robot behaviour.

`slam_metrics.csv` has one row per robot. `max_corr_xy_m` is the largest correction slam_toolbox applied to the
drifted odometry (the map -> odom_drift transform). It reached 7.3 and 8.3 m for the expensive robot and
1.6 to 19.7 m for the swarm robots, so scan matching corrected the drift.

These runs also show that SLAM-swarm runs are not repeatable: with the same seed on the same host, coverage
changed by -35.9 and +55.3 points against the robustness runs in `results/robustness/`, while the expensive robot
changed by -0.1 and -2.6 points.

To reproduce: extract the frozen code, add the launch option with `add_slam_metrics.py`, rebuild, and add
`slam_metrics:=true` to the robustness command:

```bash
python3 results/slam_metrics/add_slam_metrics.py ~/swarm_ws/src/swarm_experiments/launch/experiment.launch.py
```
