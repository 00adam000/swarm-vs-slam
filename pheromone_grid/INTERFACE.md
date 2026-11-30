sssssdf
# pheromone_grid – Interface for teammates

Node: `pheromone_grid_node` (executable `ros2 run pheromone_grid pheromone_grid_node`)

The grid holds **only scent**. It is built from each robot's *estimated*
pose (TF `world -> robot_i/base_link`) and the mode string below. It contains
**no obstacle, LiDAR or SLAM map data**: an unscented cell is `0`, never `-1`.

---

## Published topics

| Topic                | Type                      | Frame   | Rate             |
|----------------------|---------------------------|---------|------------------|
| `/pheromone/explore` | `nav_msgs/msg/OccupancyGrid` | `world` | `update_hz` (5 Hz) |
| `/pheromone/return`  | `nav_msgs/msg/OccupancyGrid` | `world` | `update_hz` (5 Hz) |

**QoS:** `RELIABLE`, `TRANSIENT_LOCAL`, `KEEP_LAST` depth 1.
Subscribe with `TRANSIENT_LOCAL` (recommended) to get the latest grid as soon as
you connect, or with `VOLATILE` to get only the next one. Both are compatible.

```python
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
```

### Grid metadata (`msg.info`, identical for both layers)

| Field | Value |
|-------|-------|
| `resolution` | `0.20` m/cell |
| `width` × `height` | `100` × `100` cells |
| `origin.position` | `(-10.0, -10.0, 0.0)`: the **corner** of cell (0, 0) |
| `origin.orientation` | identity (`w = 1`) |

### Indexing

* `col` runs along **+x**, `row` along **+y**. Row 0 is the **bottom** (y = -10).
* `msg.data[row * width + col]`
* World point → cell: `col = floor((x + 10) / 0.2)`, `row = floor((y + 10) / 0.2)`
* Cell → world centre: `x = -10 + 0.2 * (col + 0.5)`, `y = -10 + 0.2 * (row + 0.5)`

```python
import numpy as np
grid = np.asarray(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
strength = grid[row, col] / 100.0        # 0.0 .. 1.0
```

### Values

* `0..100` = `100 * scent / max_value` (`max_value = 1.0`).
* Deposits use a Gaussian footprint of radius `0.25` m, scaled by elapsed time:
  explore `0.4 /s`, return `0.6 /s` at the centre, capped at 100.
* Exponential evaporation per layer: explore `0.01 /s` (half-life ≈ 69 s),
  return `0.005 /s` (half-life ≈ 139 s). Values below `0.001` are zeroed.
* A robot that stays still keeps adding scent at its cell until the cap.

---

## Subscribed topic (Adam's ant controller → grid)

| Topic | Type | Values |
|-------|------|--------|
| `/robot_i/pheromone_mode` | `std_msgs/msg/String` | `explore`, `return`, `both`, `none` |

* Case and surrounding spaces are ignored (`" Return "` → `return`).
* **Default is `explore`** until a message arrives (so `slam_trail_swarm` needs
  no publisher).
* The mode **persists** until a new valid message arrives. Publishing on change
  is enough; republishing at ~1 Hz is harmless and safer.
* Invalid strings are ignored (the previous mode stays) with a throttled warning.
* QoS: `RELIABLE`, `VOLATILE`, depth 10 (any default publisher works).

| Mode | Deposits into |
|------|---------------|
| `explore` | `/pheromone/explore` |
| `return` | `/pheromone/return` |
| `both` | both layers |
| `none` | nothing (the grid still evaporates) |

---

## When a robot does **not** deposit

* TF `world -> robot_i/base_link` is missing or detached (e.g. before
  `slam_toolbox` starts in SLAM setups).
* The latest TF is older than `robot_timeout_sec` (2.0 s): a killed or frozen
  robot stops stamping immediately.
* Its estimated pose is outside `[-10, 10] m` (odometry drift past the walls).

The node logs once when each robot starts or stops depositing.

---

## Notes

* Uses `use_sim_time: true` by default (`/clock` from `swarm_sim`).
* No reset service: the experiments runner restarts nodes between trials.
* Robots tracked are set by the `robot_names` parameter
  (default `['robot_1', 'robot_2', 'robot_3']`).
