# swarm-vs-slam

Intelligent Robotics, Group 3. ROS 2 Jazzy + Gazebo Harmonic.

**Question:** for search and rescue in a maze, is one expensive robot better than a swarm of cheap ones?
Every setup uses the same robot body and speeds; only the lidar and the computing differ.
Robots start at a nest with known start poses (shared `nest` frame), there is no map merging,
and "found" uses the robots' own sensors, never simulator ground truth.

## The 4 setups

| # | Name (`setup:=`) | Robots | Lidar | Map | Coordination |
|---|---|---|---|---|---|
| 1 | `expensive` | 1 | 12 m | own SLAM map (slam_toolbox + Nav2) | frontier exploration |
| 2 | `trail_swarm` | 3 or 5 | 3.5 m | none | shared pheromone trails |
| 3 | `slam_swarm` | 3 or 5 | 3.5 m | own SLAM map each | frontier exploration, no trails |
| 4 | `slam_trail_swarm` | 3 or 5 | 3.5 m | own SLAM map each | frontiers weighted by shared trails |

Every robot in every setup gets its odometry from `/robot_N/odom_drift` (drifted pose in `nest`),
including slam_toolbox. Clean odometry and ground truth are used only for logging.
The full topic, frame and message contract is in [INTERFACE.md](INTERFACE.md).

## Packages

| Package | Owner | What it does |
|---|---|---|
| `swarm_sim/` | Ningyu | maze worlds, cheap/expensive robot models, spawning up to 5 namespaced robots, ros_gz_bridge |
| `swarm_interfaces/` | Adam | shared messages (`PheromoneDeposit`) |
| `ant_controller/` | Adam | map-less trail robot: lidar wall avoidance, exploring by scent, return to nest with the target trail |
| `ant_sandbox/` | Adam | odometry drift, target sensor, clock throttle, maze launch and the stage 1 tuning arena |
| `pheromone_grid/` | Zayan | shared pheromone grid: deposits, evaporation, RViz view, scent for SLAM frontiers |
| `swarm_slam/` | Muhammad | slam_toolbox + Nav2 per robot, frontier explorer, SLAM tuning notes in `swarm_slam/docs/` |
| `swarm_experiments` | Mingyuan | one-trial launch, metrics logger, robot killer, batch runner (in `swarm_code_frozen_2026-12-02.tar.gz`) |

`swarm_code_frozen_2026-12-02.tar.gz` is the exact code all results were run with
(all packages above plus `swarm_experiments`).

## Build (Docker)

ROS is only needed inside the container. The image is built from [.devcontainer/Dockerfile](.devcontainer/Dockerfile).

```bash
docker build -t ros2_ws-dev .devcontainer
mkdir -p ~/swarm_ws && tar -xzf swarm_code_frozen_2026-12-02.tar.gz -C ~/swarm_ws
docker run --rm --user 1000:1000 -v ~/swarm_ws:/ws -w /ws ros2_ws-dev \
  bash -c 'source /opt/ros/jazzy/setup.bash && colcon build --symlink-install'
```

Gazebo needs the GPU inside the container, so the run commands below add
`--device /dev/dri --group-add $(stat -c %g /dev/dri/renderD128) --group-add $(stat -c %g /dev/dri/card1)`.
Without both group flags Gazebo cannot open the GPU and crashes.

## Run one trial

```bash
GPU="--device /dev/dri --group-add $(stat -c %g /dev/dri/renderD128) --group-add $(stat -c %g /dev/dri/card1)"
docker run --rm --user 1000:1000 --network none -e GZ_IP=127.0.0.1 $GPU \
  -v ~/swarm_ws:/ws -v ~/swarm_runs:/runs -w /ws ros2_ws-dev bash -c '
  source /opt/ros/jazzy/setup.bash && source install/setup.bash &&
  ros2 launch swarm_experiments experiment.launch.py setup:=2 world:=maze_1 num_robots:=3 seed:=1 \
    run_id:=test_trial runs_dir:=/runs duration:=900 headless:=true software_render:=false'
```

Useful options: `heading_drift_per_m:=0.01` (odometry drift), `kill_robot:=robot_1 kill_time:=300`
(switch a robot off mid-run), `ant_scent_gain:=0.0` (trail robots ignore the scent).
The trial ends by itself after `duration` sim seconds and writes `/runs/test_trial/result.json`.

## Run a batch

Same `docker run` as above, with this command inside:

```bash
python3 src/swarm_experiments/scripts/run_batch.py --setups 1 2 3 4 --worlds maze_1 maze_2 maze_3 \
  --seeds 0 1 2 3 4 --duration 900 --runs-dir /runs --min-rtf 0.4 software_render:=false
```

Runs go one after another, runs already in `summary.csv` are skipped (safe to restart), and `--dry-run`
lists the plan. A trial is valid only if its average real-time factor is 0.4 or more.
Add `--heading-drift 0.01` or `--fail robot_1@300` for the robustness runs.

## Results

All results are in [results/](results/README.md), one folder per experiment.

## Analysis

The statistics, figures and cost model are in [analysis/](analysis/README.md) and need only Python
(pandas, scipy, matplotlib). To recompute every number in the paper:

```bash
python3 analysis/paper_stats.py --results results --costs analysis/costs.csv
```

## Report

The four-page report is [report/Group3_report.pdf](report/Group3_report.pdf); its LaTeX source and figures are in
`report/latex/` (compile with XeLaTeX).

## Team

- Ningyu Shang: simulation
- Zayan Ajward: pheromone grid
- Adam: ant controller
- Muhammad Zayan Zahid: SLAM, Nav2 and frontier exploration
- Mingyuan Bi: cost model, logging, trial runner, statistics, paper
