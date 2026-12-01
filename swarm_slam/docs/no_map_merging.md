# Task 6: every SLAM robot keeps its own map (maps are never merged)

Package: `swarm_slam` (SLAM part, Group 3, "One expensive robot or a cheap swarm?").
The project compares one expensive robot with a cheap swarm. For the comparison to be fair,
each swarm robot may only use **its own** map: no robot may read, receive or combine another
robot's map. This document shows that this holds, by design and in a live run.

## 1. What "not merged" means here

| Shared between robots? | What | Why it is allowed |
|---|---|---|
| **No** | occupancy maps (`/robot_N/map`), pose graphs, scans, odometry, costmaps | each robot builds and plans on its own map only |
| Yes | `/clock` | simulation time for every node |
| Yes | `/tf`, `/tf_static` (one topic) | every frame has the robot's name in front (`robot_N/...`), so the trees never join below `world` |
| Yes (setups 2 and 4 only) | `/pheromone/explored`, `/pheromone/target` | a decaying scent value per 0.25 m cell in the `nest` frame, not walls or free space; it only changes which frontier a robot picks and is never put into a Nav2 costmap (pheromone_grid INTERFACE.md) |

The static transform `world -> robot_N/map` from swarm_sim is the robot's **known start pose**
at the nest (INTERFACE.md). It lets a robot express its own position in the nest frame for the
pheromone grid. No map data travels along it, and no node ever combines two maps with it.

## 2. By design (in the code)

* `slam_bringup.launch.py` starts **one slam_toolbox per robot**, in that robot's namespace
  (`/robot_N/slam_toolbox`). `config_gen.py` gives each one its own frames
  (`robot_N/map`, `robot_N/odom`, `robot_N/base_link`), its own scan topic `/robot_N/scan` and
  its own output `map_name: /robot_N/map`.
* Each robot's Nav2 (planner, controller, costmaps, bt_navigator) runs in the same namespace and
  reads only `/robot_N/map` and `/robot_N/scan`.
* The explorer (`pheromone_grid/hybrid_frontier_node`, one per robot) subscribes only to
  `/<robot_name>/map` and sends goals only to `/<robot_name>/navigate_to_pose`. The trail
  depositor reads only its own robot's TF.
* No map-merging package (for example `multirobot_map_merge`) is installed, launched or depended on.

## 3. In a live run (evidence)

Taken on 1 Dec 2026 with 3 SLAM robots (`slam_bringup.launch.py num_robots:=3`).
Raw output: [`task6_evidence.txt`](task6_evidence.txt).

| Check | Result |
|---|---|
| Map topics | exactly three: `/robot_1/map`, `/robot_2/map`, `/robot_3/map` (plus each robot's own costmap topics) |
| Shared `/map` topic | **none** ("NO shared /map topic") |
| Who publishes `/robot_N/map` | 1 publisher: `slam_toolbox` in namespace `/robot_N`, for each N |
| Who reads `/robot_N/map` | 1 subscriber: `global_costmap` in `/robot_N/global_costmap`, for each N (no robot reads another robot's map) |
| SLAM or merge nodes | only `/robot_1/slam_toolbox`, `/robot_2/slam_toolbox`, `/robot_3/slam_toolbox`; no merge node |
| TF | three separate chains `robot_N/map -> robot_N/odom -> robot_N/base_link`, one per robot, joined only at `world` by the static start poses |

In the Task 4 run the explorer was a second reader of `/robot_1/map`, in the same robot's
namespace (`/robot_1/hybrid_frontier_node`). That is still the robot's own map.

![TF tree with 3 robots](figures/task6_tf_3robots.png)

(Also as a PDF: [`figures/task6_tf_3robots.pdf`](figures/task6_tf_3robots.pdf).)

## 4. How to repeat the check

With the sim and `slam_bringup.launch.py num_robots:=3` running:

```bash
ros2 daemon stop; ros2 daemon start
ros2 topic list | grep map
for n in 1 2 3; do ros2 topic info -v /robot_$n/map; done
ros2 topic list | grep -x "/map" || echo "NO shared /map topic"
ros2 node list | grep -iE "slam|merg"
ros2 run tf2_tools view_frames      # writes frames_<date>.pdf / .gv
```

Pass if: every `/robot_N/map` has exactly one publisher (`/robot_N/slam_toolbox`), every reader
is in the same `/robot_N` namespace, there is no `/map`, and there is no merge node.

## 5. Viva questions

* *Isn't `world -> robot_N/map` a way of merging the maps?* No. It is only the known start pose
  at the nest. It never moves, it carries no map data, and no node combines two maps with it.
  Each robot plans in its own map frame.
* *The pheromone grid is shared. Isn't that shared mapping?* It shares a scent strength per
  0.25 m cell, which fades over time. It says "someone has been here", not where the walls are,
  and it is never put into a costmap, so a robot still has to map every wall itself.
* *Could a robot see another robot's map through `/tf`?* No. `/tf` carries poses, not maps, and
  every frame is prefixed with its robot's name.
