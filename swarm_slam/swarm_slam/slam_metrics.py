"""slam_metrics - SLAM-side metrics per robot per run, for the team's results table (Task 5).

One CSV row per robot:
    run_id, robot, map_coverage_pct, max_corr_xy_m, goals_succeeded, slam_cpu_pct, nav2_cpu_pct,
    sim_start_s, sim_end_s

    map_coverage_pct  free area of the robot's OWN SLAM map (/robot_N/map, cells 0..49) divided
                      by the maze's reachable free floor (same definition as map_report.py)
    max_corr_xy_m     largest SLAM correction seen during the run: the x-y length of the TF
                      robot_N/map -> robot_N/<odom_frame> (the map origin is the start pose, so
                      this is how far SLAM had to move the odometry estimate), sampled at 2 Hz
    goals_succeeded   Nav2 NavigateToPose goals of this robot that ended SUCCEEDED
                      (from /robot_N/navigate_to_pose/_action/status)
    slam_cpu_pct      average CPU of this robot's slam_toolbox process over the run
                      (100 = one full core), from /proc
    nav2_cpu_pct      the same for this robot's Nav2 processes together (controller, planner,
                      behaviours, velocity smoother, bt_navigator, lifecycle manager)
    sim_start_s,      simulation time (s) when this node started and when the row was last
    sim_end_s         written, so rows can be matched to the team logger's time window

Usage (with the sim and slam_bringup running; Ctrl+C at the end of the run):
    ros2 run swarm_slam slam_metrics --ros-args -p run_id:=maze_2_slam_n3_seed0 \
        -p num_robots:=3 -p maze:=maze_2 -p use_sim_time:=true
The CSV (default ~/slam_runs/metrics/<run_id>.csv) is rewritten every 10 s and on Ctrl+C,
so a crash loses at most 10 s. Only this robot's own topics and TF are read: no ground truth.
"""

import csv
import math
import os
import time

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

# reachable free floor per maze in m2 (map_report.py: flood fill of each maze from the nest)
REACHABLE_M2 = {'maze_1': 383.52, 'maze_2': 343.75, 'maze_3': 374.57}
NAV2_EXES = ('controller_server', 'planner_server', 'behavior_server', 'velocity_smoother',
             'bt_navigator', 'lifecycle_manager')
COLUMNS = ['run_id', 'robot', 'map_coverage_pct', 'max_corr_xy_m', 'goals_succeeded',
           'slam_cpu_pct', 'nav2_cpu_pct', 'sim_start_s', 'sim_end_s']
TICK = os.sysconf('SC_CLK_TCK')


def _proc_ticks(pid):
    """utime + stime of a process in clock ticks, or None if it is gone."""
    try:
        with open(f'/proc/{pid}/stat') as f:
            fields = f.read().rsplit(')', 1)[1].split()
        return int(fields[11]) + int(fields[12])
    except (OSError, IndexError, ValueError):
        return None


def _find_pids(robots):
    """{robot: {pid: 'slam' | 'nav2'}} for the robots' processes (matched by ROS namespace)."""
    found = {r: {} for r in robots}
    wanted = {f'__ns:=/{r}': r for r in robots}
    for entry in os.listdir('/proc'):
        if not entry.isdigit():
            continue
        try:
            with open(f'/proc/{entry}/cmdline', 'rb') as f:
                args = f.read().split(b'\0')
        except OSError:
            continue
        cmd = [a.decode(errors='ignore') for a in args if a]
        robot = next((wanted[a] for a in cmd if a in wanted), None)
        if robot is None:
            continue
        exe = os.path.basename(cmd[0])
        if exe in ('async_slam_toolbox_node', 'sync_slam_toolbox_node'):
            found[robot][int(entry)] = 'slam'
        elif exe in NAV2_EXES:
            found[robot][int(entry)] = 'nav2'
    return found


class RobotStats:
    def __init__(self, robot):
        self.robot = robot
        self.free_m2 = None
        self.max_corr = 0.0
        self.succeeded = set()
        self.first_ticks = {}   # pid -> ticks when first seen
        self.last_ticks = {}    # pid -> latest ticks
        self.kind = {}          # pid -> 'slam' | 'nav2'

    def cpu_pct(self, kind, elapsed_wall):
        if elapsed_wall <= 0:
            return 0.0
        used = sum(self.last_ticks[p] - self.first_ticks[p] for p in self.kind if self.kind[p] == kind)
        return 100.0 * used / TICK / elapsed_wall


class SlamMetrics(Node):
    def __init__(self):
        super().__init__('slam_metrics')
        p = self.declare_parameter
        self.run_id = p('run_id', '').value or time.strftime('run_%Y%m%d_%H%M%S')
        n = int(p('num_robots', 1).value)
        self.maze = p('maze', 'maze_1').value
        self.odom_suffix = p('odom_frame', 'odom_drift').value
        out = p('output', '').value or f'~/slam_runs/metrics/{self.run_id}.csv'
        self.output = os.path.expanduser(out)
        if self.maze not in REACHABLE_M2:
            raise RuntimeError(f'maze must be one of {sorted(REACHABLE_M2)}, got {self.maze}')
        self.reachable = REACHABLE_M2[self.maze]
        self.robots = [f'robot_{k}' for k in range(1, n + 1)]
        self.stats = {r: RobotStats(r) for r in self.robots}

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        status_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for r in self.robots:
            self.create_subscription(OccupancyGrid, f'/{r}/map',
                                     lambda m, r=r: self._on_map(r, m), map_qos)
            self.create_subscription(GoalStatusArray, f'/{r}/navigate_to_pose/_action/status',
                                     lambda m, r=r: self._on_status(r, m), status_qos)

        self.wall0 = time.monotonic()
        self.sim0 = None
        self.create_timer(0.5, self._sample)
        self.create_timer(10.0, self.write)
        self.get_logger().info(f'run_id={self.run_id} robots={self.robots} maze={self.maze} '
                               f'odom_frame=robot_N/{self.odom_suffix} -> {self.output}')

    def _sim_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_map(self, robot, msg):
        free = sum(1 for v in msg.data if 0 <= v < 50)
        self.stats[robot].free_m2 = free * msg.info.resolution ** 2

    def _on_status(self, robot, msg):
        for s in msg.status_list:
            if s.status == GoalStatus.STATUS_SUCCEEDED:
                self.stats[robot].succeeded.add(bytes(s.goal_info.goal_id.uuid))

    def _sample(self):
        if self.sim0 is None and self._sim_now() > 0:
            self.sim0 = self._sim_now()
        pids = _find_pids(self.robots)
        for r, st in self.stats.items():
            try:
                t = self.tf.lookup_transform(f'{r}/map', f'{r}/{self.odom_suffix}', Time())
                d = math.hypot(t.transform.translation.x, t.transform.translation.y)
                st.max_corr = max(st.max_corr, d)
            except TransformException:
                pass
            for pid, kind in pids[r].items():
                ticks = _proc_ticks(pid)
                if ticks is None:
                    continue
                if pid not in st.first_ticks:
                    st.first_ticks[pid] = ticks
                    st.kind[pid] = kind
                st.last_ticks[pid] = ticks

    def rows(self):
        elapsed = time.monotonic() - self.wall0
        sim_end = self._sim_now()
        out = []
        for r, st in self.stats.items():
            cov = '' if st.free_m2 is None else f'{100.0 * st.free_m2 / self.reachable:.1f}'
            out.append({
                'run_id': self.run_id, 'robot': r, 'map_coverage_pct': cov,
                'max_corr_xy_m': f'{st.max_corr:.3f}', 'goals_succeeded': len(st.succeeded),
                'slam_cpu_pct': f'{st.cpu_pct("slam", elapsed):.1f}',
                'nav2_cpu_pct': f'{st.cpu_pct("nav2", elapsed):.1f}',
                'sim_start_s': '' if self.sim0 is None else f'{self.sim0:.1f}',
                'sim_end_s': f'{sim_end:.1f}',
            })
        return out

    def write(self):
        os.makedirs(os.path.dirname(self.output) or '.', exist_ok=True)
        tmp = self.output + '.tmp'
        with open(tmp, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=COLUMNS)
            w.writeheader()
            w.writerows(self.rows())
        os.replace(tmp, self.output)


def main(args=None):
    rclpy.init(args=args)
    node = SlamMetrics()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node._sample()
        except Exception:   # the ROS context may already be shut down by Ctrl+C
            pass
        node.write()
        for row in node.rows():
            print(','.join(str(row[c]) for c in COLUMNS), flush=True)
        node.get_logger().info(f'wrote {node.output}')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
