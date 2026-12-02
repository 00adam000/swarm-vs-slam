"""Hybrid SLAM + pheromone frontier explorer for the slam_trail_swarm setup.

One instance runs per robot (parameter ``robot_name``).

Inputs (and ONLY these):
    /<robot_name>/map     nav_msgs/OccupancyGrid  this robot's PRIVATE SLAM map
    /pheromone/explored   nav_msgs/OccupancyGrid  shared explored trail (nest)
    TF                    <robot>/map -> <robot>/base_link   (robot pose)
                          nest -> <robot>/map   (static: known start pose)

Outputs:
    /<robot_name>/navigate_to_pose   nav2_msgs/action/NavigateToPose goals
    /<robot_name>/frontiers_viz      visualization_msgs/MarkerArray

Rules this node keeps:
    * Maps are never merged or shared. Frontiers come only from this robot's
      own map. Teammates influence it only through the explored trail,
      which is built from each robot's own pose estimates
      (/pheromone/deposit, see INTERFACE.md). This robot's own deposits are
      sent by slam_trail_depositor.
    * The pheromone is NOT put into Nav2's costmap. It only lowers the score
      of candidate frontier destinations, so a robot can still drive back
      through its own fresh trail to get out of a dead end.

Each ``replan_period_sec``:
    1. Detect and cluster frontiers on the private map.
    2. Look up the robot pose (map frame) and nest -> map (TF).
    3. Sample the explored scent P(f) around each frontier goal, converted
       into the grid frame with the robot's known start pose.
    4. score = w_size*min(size, cap) - w_dist*dist - w_scent*P(f).
    5. Idle -> send the best goal. Active -> cancel and switch if the goal
       is no longer on a frontier, or if it is heavily scented
       (P > scent_preempt_threshold) while the robot is still more than
       preempt_min_dist_m away and another frontier now scores higher.
Rejected and aborted goals are blacklisted for ``blacklist_timeout_sec``.
"""

from dataclasses import dataclass
from enum import Enum
import math
from typing import List, Optional, Tuple

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from pheromone_grid.frontier_utils import (ScoredFrontier, ScoreWeights,
                                           extract_frontiers,
                                           find_cluster_near,
                                           new_goal_candidates,
                                           occupancy_to_array, score_and_rank,
                                           transform_2d, yaw_from_quaternion)
from pheromone_grid.ros_utils import apply_default_use_sim_time
from pheromone_grid.grid_utils import sample_region_mean

WARN_THROTTLE_SEC = 10.0
# A goal that Nav2 has neither accepted nor rejected after this long is
# treated as rejected (e.g. bt_navigator restarted).
GOAL_RESPONSE_TIMEOUT_SEC = 10.0


class GoalState(Enum):
    IDLE = 0      # no goal
    PENDING = 1   # sent, waiting for accept / reject
    ACTIVE = 2    # accepted by Nav2, robot is driving


@dataclass
class ActiveGoal:
    seq: int
    map_xy: Tuple[float, float]
    grid_xy: Tuple[float, float]
    sent_time: Time


@dataclass
class Pose2D:
    x: float
    y: float
    yaw: float


class HybridFrontierNode(Node):
    """Frontier explorer: private SLAM map + shared explored trail."""

    def __init__(self) -> None:
        super().__init__('hybrid_frontier_node')
        apply_default_use_sim_time(self, default=True)
        self._load_parameters()

        self.map_frame = f'{self.robot}/{self.map_frame_suffix}'
        self.base_frame = f'{self.robot}/{self.base_frame_suffix}'

        # Latest inputs (processed on the replan timer, not in callbacks).
        self.map_msg: Optional[OccupancyGrid] = None
        self.scent_grid: Optional[np.ndarray] = None    # 0..1 of saturation
        self.scent_info = None                          # MapMetaData

        # Goal bookkeeping. ``goal_seq`` increases for every goal sent or
        # dropped, so callbacks from older goals can be recognised and
        # ignored.
        self.goal_state = GoalState.IDLE
        self.goal_seq = 0
        self.goal_handle = None
        self.active_goal: Optional[ActiveGoal] = None
        # Blacklisted goals as (x_map, y_map, expiry_time).
        self.blacklist: List[Tuple[float, float, Time]] = []

        # ---- Subscriptions: own map + shared explore trail ONLY ----------
        latched = QoSProfile(
            depth=1,
            history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, f'/{self.robot}/map',
                                 self._on_map, latched)
        self.create_subscription(OccupancyGrid, self.scent_topic,
                                 self._on_scent, latched)

        # ---- TF -----------------------------------------------------------
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # ---- Nav2 + visualisation -----------------------------------------
        self.nav_client = ActionClient(self, NavigateToPose,
                                       f'/{self.robot}/navigate_to_pose')
        self.viz_pub = self.create_publisher(
            MarkerArray, f'/{self.robot}/frontiers_viz', 10)

        self.timer = self.create_timer(self.replan_period, self._replan)
        self.get_logger().info(
            f'[{self.robot}] hybrid frontier explorer: map=/{self.robot}/map, '
            f'scent={self.scent_topic}, weights(size={self.weights.w_size}, '
            f'dist={self.weights.w_dist}, scent={self.weights.w_scent}), '
            f'replan={self.replan_period:.1f} s, use_sim_time='
            f'{self.get_parameter("use_sim_time").value}')

    # ------------------------------------------------------------------
    # Parameters
    # ------------------------------------------------------------------

    def _load_parameters(self) -> None:
        p = self.declare_parameter
        self.robot = str(p('robot_name', 'robot_1').value).strip('/ ')
        self.grid_frame = p('grid_frame', 'nest').value
        self.map_frame_suffix = p('map_frame_suffix', 'map').value
        self.base_frame_suffix = p('base_frame_suffix', 'base_link').value
        self.scent_topic = p('scent_topic', '/pheromone/explored').value

        self.weights = ScoreWeights(
            w_size=float(p('w_size', 1.0).value),
            w_dist=float(p('w_dist', 1.5).value),
            w_scent=float(p('w_scent', 15.0).value),
            max_size_cap=int(p('max_size_cap', 50).value))
        self.min_frontier_cells = int(p('min_frontier_cells', 5).value)
        self.scent_radius = float(p('scent_sample_radius_m', 0.75).value)
        self.replan_period = float(p('replan_period_sec', 3.0).value)
        self.preempt_threshold = float(p('scent_preempt_threshold', 0.6).value)
        self.preempt_min_dist = float(p('preempt_min_dist_m', 1.5).value)
        self.blacklist_radius = float(p('blacklist_radius_m', 0.6).value)
        self.blacklist_timeout = float(p('blacklist_timeout_sec', 60.0).value)
        self.min_goal_dist = float(p('min_goal_dist_m', 0.5).value)

        if not self.robot:
            raise ValueError('robot_name must be set (e.g. robot_1)')
        if self.replan_period <= 0.0:
            raise ValueError('replan_period_sec must be > 0')

    # ------------------------------------------------------------------
    # Subscriptions
    # ------------------------------------------------------------------

    def _on_map(self, msg: OccupancyGrid) -> None:
        self.map_msg = msg  # processed in _replan

    def _on_scent(self, msg: OccupancyGrid) -> None:
        if msg.header.frame_id != self.grid_frame:
            self.get_logger().warn(
                f'{self.scent_topic} is in frame "{msg.header.frame_id}", '
                f'expected "{self.grid_frame}"; ignoring.',
                throttle_duration_sec=WARN_THROTTLE_SEC)
            return
        grid = occupancy_to_array(msg.data, msg.info.width, msg.info.height)
        # 0..100 -> 0..1. Clamp just in case: -1 would mean "unknown".
        self.scent_grid = np.clip(grid, 0, 100).astype(np.float32) / 100.0
        self.scent_info = msg.info

    # ------------------------------------------------------------------
    # TF helpers (all failures return None so slam_toolbox start-up is safe)
    # ------------------------------------------------------------------

    def _lookup_2d(self, target: str, source: str
                   ) -> Optional[Tuple[float, float, float]]:
        """(x, y, yaw) of ``source`` in ``target``, or None if not ready."""
        try:
            tf = self.tf_buffer.lookup_transform(target, source, Time())
        except TransformException as exc:
            self.get_logger().info(
                f'[{self.robot}] waiting for TF {target} -> {source} '
                f'({type(exc).__name__})',
                throttle_duration_sec=WARN_THROTTLE_SEC)
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        return t.x, t.y, yaw_from_quaternion(q.x, q.y, q.z, q.w)

    # ------------------------------------------------------------------
    # Main loop
    # ------------------------------------------------------------------

    def _replan(self) -> None:
        now = self.get_clock().now()
        self._expire_blacklist(now)
        self._check_pending_timeout(now)

        if self.map_msg is None:
            self.get_logger().info(
                f'[{self.robot}] waiting for /{self.robot}/map',
                throttle_duration_sec=WARN_THROTTLE_SEC)
            return
        robot_tf = self._lookup_2d(self.map_frame, self.base_frame)
        grid_from_map = self._lookup_2d(self.grid_frame, self.map_frame)
        if robot_tf is None or grid_from_map is None:
            return
        robot = Pose2D(*robot_tf)

        # Every usable frontier, however close: used to decide whether the
        # active goal is still on a frontier. Only new goals respect
        # min_goal_dist (with a fallback), so a goal is never cancelled
        # just because the robot has got close to it.
        ranked = self._rank_frontiers(robot, grid_from_map)
        candidates = new_goal_candidates(ranked, self.min_goal_dist)
        self._manage_goal(ranked, candidates, robot, now)
        self._publish_markers(candidates)

    def _rank_frontiers(self, robot: Pose2D,
                        grid_from_map: Tuple[float, float, float]
                        ) -> List[ScoredFrontier]:
        """Detect frontiers on the private map and score them best-first.

        Blacklisted frontiers are left out; close ones are kept (see
        new_goal_candidates).
        """
        info = self.map_msg.info
        try:
            grid = occupancy_to_array(self.map_msg.data, info.width,
                                      info.height)
        except ValueError as exc:
            self.get_logger().warn(f'[{self.robot}] bad map: {exc}',
                                   throttle_duration_sec=WARN_THROTTLE_SEC)
            return []
        o = info.origin
        frontiers = extract_frontiers(
            grid, o.position.x, o.position.y,
            yaw_from_quaternion(o.orientation.x, o.orientation.y,
                                o.orientation.z, o.orientation.w),
            info.resolution, self.min_frontier_cells)

        tx, ty, tyaw = grid_from_map
        grid_goals = [transform_2d(f.goal[0], f.goal[1], tx, ty, tyaw)
                      for f in frontiers]
        scents = [self._scent_at(gx, gy) for gx, gy in grid_goals]
        return score_and_rank(
            frontiers, scents, grid_goals, (robot.x, robot.y), self.weights,
            blacklist=[(bx, by) for bx, by, _ in self.blacklist],
            blacklist_radius=self.blacklist_radius,
            min_goal_dist=0.0)

    def _scent_at(self, gx: float, gy: float) -> float:
        """Mean explored scent (0..1) around a grid-frame point; 0 if no grid."""
        if self.scent_grid is None:
            self.get_logger().warn(
                f'[{self.robot}] no {self.scent_topic} yet; scoring '
                f'without scent.', throttle_duration_sec=WARN_THROTTLE_SEC)
            return 0.0
        info = self.scent_info
        return sample_region_mean(
            self.scent_grid, gx, gy, self.scent_radius,
            info.origin.position.x, info.origin.position.y, info.resolution)

    def _manage_goal(self, ranked: List[ScoredFrontier],
                     candidates: List[ScoredFrontier], robot: Pose2D,
                     now: Time) -> None:
        """Decide whether to keep, replace or start a Nav2 goal.

        ``ranked``: every usable frontier (to check the active goal).
        ``candidates``: frontiers allowed as a new goal, best-first.
        """
        best = candidates[0] if candidates else None

        if self.goal_state == GoalState.ACTIVE and self.active_goal:
            gx, gy = self.active_goal.map_xy
            current = find_cluster_near(ranked, gx, gy, self.blacklist_radius)
            if current is None:
                # Our map now covers the goal: the frontier there is gone.
                self.get_logger().info(
                    f'[{self.robot}] goal ({gx:.2f}, {gy:.2f}) explored; '
                    f'replanning.')
                self._cancel_goal()
            else:
                goal_scent = self._scent_at(*self.active_goal.grid_xy)
                dist = math.hypot(gx - robot.x, gy - robot.y)
                if (goal_scent > self.preempt_threshold
                        and dist > self.preempt_min_dist
                        and best is not None and best is not current):
                    self.get_logger().info(
                        f'[{self.robot}] goal scented (P={goal_scent:.2f} > '
                        f'{self.preempt_threshold}) {dist:.1f} m away; '
                        f'switching to a better frontier.')
                    self._cancel_goal()

        if self.goal_state == GoalState.IDLE:
            if best is None:
                self.get_logger().info(
                    f'[{self.robot}] no reachable frontiers (exploration '
                    f'may be complete).', throttle_duration_sec=WARN_THROTTLE_SEC)
                return
            self._send_goal(best, robot, now)

    # ------------------------------------------------------------------
    # Nav2 goal handling
    # ------------------------------------------------------------------

    def _send_goal(self, target: ScoredFrontier, robot: Pose2D,
                   now: Time) -> None:
        if not self.nav_client.server_is_ready():
            self.get_logger().warn(
                f'[{self.robot}] Nav2 action server '
                f'/{self.robot}/navigate_to_pose not ready.',
                throttle_duration_sec=WARN_THROTTLE_SEC)
            return

        gx, gy = target.frontier.goal
        yaw = math.atan2(gy - robot.y, gx - robot.x)  # face travel direction
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.header.stamp = now.to_msg()
        goal.pose.pose.position.x = gx
        goal.pose.pose.position.y = gy
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.goal_seq += 1
        seq = self.goal_seq
        self.active_goal = ActiveGoal(seq=seq, map_xy=(gx, gy),
                                      grid_xy=target.grid_goal,
                                      sent_time=now)
        self.goal_state = GoalState.PENDING
        self.get_logger().info(
            f'[{self.robot}] goal #{seq} -> ({gx:.2f}, {gy:.2f}) '
            f'score={target.score:.1f} size={target.frontier.size} '
            f'dist={target.dist:.1f} m P={target.scent:.2f}')
        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(
            lambda f, s=seq: self._on_goal_response(f, s))

    def _on_goal_response(self, future, seq: int) -> None:
        try:
            handle = future.result()
        except Exception as exc:  # noqa: BLE001 - any transport error
            handle = None
            self.get_logger().warn(f'[{self.robot}] goal #{seq} send '
                                   f'failed: {exc}')

        if seq != self.goal_seq:
            # Superseded while waiting: make sure it does not run.
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
            return

        if handle is None or not handle.accepted:
            self.get_logger().warn(f'[{self.robot}] goal #{seq} rejected; '
                                   f'blacklisting.')
            self._blacklist_active_goal()
            self._reset_goal()
            return

        self.goal_handle = handle
        self.goal_state = GoalState.ACTIVE
        handle.get_result_async().add_done_callback(
            lambda f, s=seq: self._on_result(f, s))

    def _on_result(self, future, seq: int) -> None:
        if seq != self.goal_seq:
            return  # result of a goal we already replaced
        try:
            status = future.result().status
        except Exception:  # noqa: BLE001
            status = GoalStatus.STATUS_ABORTED

        if status == GoalStatus.STATUS_SUCCEEDED:
            # Reached. Blacklist the spot too: if a frontier is still there,
            # the robot cannot see past it, so do not choose it again.
            self.get_logger().info(f'[{self.robot}] goal #{seq} reached.')
            self._blacklist_active_goal()
        elif status == GoalStatus.STATUS_CANCELED:
            self.get_logger().info(f'[{self.robot}] goal #{seq} canceled.')
        else:
            self.get_logger().warn(f'[{self.robot}] goal #{seq} failed '
                                   f'(status {status}); blacklisting.')
            self._blacklist_active_goal()
        self._reset_goal()

    def _cancel_goal(self) -> None:
        """Cancel the current goal and forget it (callbacks are ignored)."""
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        # Bumping the sequence makes the old goal's callbacks no-ops; a goal
        # still PENDING is cancelled in _on_goal_response if accepted.
        self.goal_seq += 1
        self._reset_goal()

    def _reset_goal(self) -> None:
        self.goal_state = GoalState.IDLE
        self.goal_handle = None
        self.active_goal = None

    def _check_pending_timeout(self, now: Time) -> None:
        g = self.active_goal
        if (self.goal_state == GoalState.PENDING and g is not None and
                (now - g.sent_time).nanoseconds * 1e-9
                > GOAL_RESPONSE_TIMEOUT_SEC):
            self.get_logger().warn(f'[{self.robot}] goal #{g.seq}: no '
                                   f'response from Nav2; blacklisting.')
            self._blacklist_active_goal()
            self.goal_seq += 1
            self._reset_goal()

    # ------------------------------------------------------------------
    # Blacklist
    # ------------------------------------------------------------------

    def _blacklist_active_goal(self) -> None:
        if self.active_goal is None:
            return
        expiry = self.get_clock().now() + Duration(
            seconds=self.blacklist_timeout)
        x, y = self.active_goal.map_xy
        self.blacklist.append((x, y, expiry))

    def _expire_blacklist(self, now: Time) -> None:
        self.blacklist = [b for b in self.blacklist if b[2] > now]

    # ------------------------------------------------------------------
    # RViz markers
    # ------------------------------------------------------------------

    def _publish_markers(self, ranked: List[ScoredFrontier]) -> None:
        """Candidates (green = unscented, red = scented), goal, blacklist."""
        arr = MarkerArray()
        clear = Marker()
        clear.header.frame_id = self.map_frame
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)

        def base(ns: str, mid: int, mtype: int) -> Marker:
            m = Marker()
            # Zero stamp = "use the latest TF" in RViz (no extrapolation).
            m.header.frame_id = self.map_frame
            m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
            m.pose.orientation.w = 1.0
            return m

        for i, s in enumerate(ranked):
            gx, gy = s.frontier.goal
            scent = min(max(s.scent, 0.0), 1.0)
            cap = max(self.weights.max_size_cap, 1)
            size = 0.15 + 0.25 * min(s.frontier.size, cap) / cap

            sphere = base('candidates', i, Marker.SPHERE)
            sphere.pose.position.x, sphere.pose.position.y = gx, gy
            sphere.pose.position.z = 0.1
            sphere.scale.x = sphere.scale.y = sphere.scale.z = size
            sphere.color.r, sphere.color.g = scent, 1.0 - scent
            sphere.color.b, sphere.color.a = 0.0, 0.9
            arr.markers.append(sphere)

            text = base('scores', i, Marker.TEXT_VIEW_FACING)
            text.pose.position.x, text.pose.position.y = gx, gy
            text.pose.position.z = 0.45
            text.scale.z = 0.18
            text.color.r = text.color.g = text.color.b = text.color.a = 1.0
            text.text = f'{s.score:.1f} (P={s.scent:.2f})'
            arr.markers.append(text)

            cells = base('frontier_cells', i, Marker.CUBE_LIST)
            res = self.map_msg.info.resolution
            cells.scale.x = cells.scale.y = res
            cells.scale.z = 0.02
            cells.color.r, cells.color.g, cells.color.b = 1.0, 0.85, 0.0
            cells.color.a = 0.8
            for x, y in zip(s.frontier.xs.tolist(), s.frontier.ys.tolist()):
                cells.points.append(Point(x=x, y=y, z=0.0))
            arr.markers.append(cells)

        if self.active_goal is not None:
            gx, gy = self.active_goal.map_xy
            goal = base('active_goal', 0, Marker.CYLINDER)
            goal.pose.position.x, goal.pose.position.y = gx, gy
            goal.pose.position.z = 0.25
            goal.scale.x = goal.scale.y = 0.45
            goal.scale.z = 0.5
            goal.color.r, goal.color.g, goal.color.b = 0.0, 0.8, 1.0
            goal.color.a = 0.6
            arr.markers.append(goal)

        for i, (bx, by, _) in enumerate(self.blacklist):
            cube = base('blacklist', i, Marker.CUBE)
            cube.pose.position.x, cube.pose.position.y = bx, by
            cube.pose.position.z = 0.05
            cube.scale.x = cube.scale.y = 0.25
            cube.scale.z = 0.1
            cube.color.r = cube.color.g = cube.color.b = 0.5
            cube.color.a = 0.8
            arr.markers.append(cube)

        self.viz_pub.publish(arr)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = HybridFrontierNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()