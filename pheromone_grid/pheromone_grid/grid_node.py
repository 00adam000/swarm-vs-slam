"""Shared two-layer virtual pheromone grid for the swarm setups.

Publishes:
    /pheromone/explore  (nav_msgs/OccupancyGrid, 0..100, frame 'world')
    /pheromone/return   (nav_msgs/OccupancyGrid, 0..100, frame 'world')

Subscribes:
    /<robot>/pheromone_mode  (std_msgs/String: explore | return | both | none)
    /tf, /tf_static          (through tf2_ros.TransformListener)

Scientific constraints this node keeps:
    * Each robot's pose comes ONLY from the TF lookup
      ``world -> <robot>/base_link``. In trail_swarm this chain ends in
      Gazebo DiffDrive odometry, so drift shifts deposits. In
      slam_trail_swarm it goes through the robot's private SLAM map, so
      slam_toolbox corrects the drift. Ground truth and ``world -> target``
      are never used.
    * The grid takes in only estimated (x, y) positions and mode strings. No
      scan, obstacle or map data passes through it.
"""

from typing import Dict, Optional, Tuple

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from rclpy.time import Time

from nav_msgs.msg import MapMetaData, OccupancyGrid
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from pheromone_grid.grid_utils import (create_gaussian_kernel, decay_grid,
                                       float_grid_to_occupancy_data,
                                       grid_dimensions, stamp_grid,
                                       world_to_grid)


NODE_NAME = 'pheromone_grid_node'

VALID_MODES = ('explore', 'return', 'both', 'none')
DEFAULT_MODE = 'explore'

# A timer step longer than this (s) is treated as a clock jump (e.g. /clock
# starting up or the sim being paused), not as real elapsed time.
MAX_DT_SEC = 2.0

# How often (s) repeated warnings are allowed to print.
WARN_THROTTLE_SEC = 5.0


def apply_default_use_sim_time(node: Node, default: bool = True) -> None:
    """Make ``use_sim_time`` default to ``default`` unless it was given.

    rclpy declares ``use_sim_time`` itself, with a default of False. Passing
    a constructor override would beat YAML and command-line values, so
    instead this checks whether the user supplied the parameter (in a params
    file, with ``-p``, or from a launch file) and sets it only if they did
    not. Setting it through ``set_parameters`` makes rclpy's TimeSource
    switch the node clock to /clock as normal.
    """
    overrides = getattr(node, '_parameter_overrides', {})
    if 'use_sim_time' in overrides:
        return  # the user chose; respect it (true or false)
    node.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL,
                                   default)])


class PheromoneGridNode(Node):
    """Keeps, evaporates and publishes the explore and return layers."""

    def __init__(self) -> None:
        super().__init__(NODE_NAME)
        apply_default_use_sim_time(self, default=True)

        self._declare_and_load_parameters()

        # ---- Grid state (rows = +y, cols = +x; see grid_utils) -----------
        self.width_cells, self.height_cells = grid_dimensions(
            self.width_m, self.height_m, self.resolution)
        shape = (self.height_cells, self.width_cells)
        self.explore_grid = np.zeros(shape, dtype=np.float32)
        self.return_grid = np.zeros(shape, dtype=np.float32)

        self.explore_kernel = create_gaussian_kernel(
            self.explore_deposit_radius_m, self.resolution)
        self.return_kernel = create_gaussian_kernel(
            self.return_deposit_radius_m, self.resolution)

        # ---- Per-robot state -------------------------------------------
        # Mode defaults to 'explore', so slam_trail_swarm works without any
        # mode publisher.
        self.robot_modes: Dict[str, str] = {
            r: DEFAULT_MODE for r in self.robot_names}
        # Whether each robot was depositing on the last tick (None = not
        # checked yet). Used only to log changes once, not every tick.
        self.robot_active: Dict[str, Optional[bool]] = {
            r: None for r in self.robot_names}

        for robot in self.robot_names:
            self.create_subscription(
                String, f'/{robot}/pheromone_mode',
                lambda msg, r=robot: self._on_mode(r, msg),
                QoSProfile(depth=10,
                           reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.VOLATILE))

        # ---- TF (estimated poses only) -----------------------------------
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # ---- Publishers (latched so late RViz / Adam nodes get a grid) ---
        grid_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.explore_pub = self.create_publisher(
            OccupancyGrid, '/pheromone/explore', grid_qos)
        self.return_pub = self.create_publisher(
            OccupancyGrid, '/pheromone/return', grid_qos)

        # ---- Timer ------------------------------------------------------
        # With use_sim_time the timer runs on /clock, so it stays idle
        # until Gazebo starts publishing time.
        self.last_update_time: Optional[Time] = None
        self.timer = self.create_timer(1.0 / self.update_hz, self._on_timer)

        self.get_logger().info(
            f'Pheromone grid {self.width_cells}x{self.height_cells} @ '
            f'{self.resolution:.2f} m, origin ({self.origin_x:.2f}, '
            f'{self.origin_y:.2f}), robots={self.robot_names}, '
            f'update_hz={self.update_hz:.1f}, use_sim_time='
            f'{self.get_parameter("use_sim_time").value}')

    # ------------------------------------------------------------------
    # Parameters
    # ------------------------------------------------------------------

    def _declare_and_load_parameters(self) -> None:
        """Declare every parameter (defaults match pheromone_params.yaml)."""
        p = self.declare_parameter
        robot_names = p('robot_names',
                        ['robot_1', 'robot_2', 'robot_3']).value
        self.robot_names = [str(r).strip().strip('/') for r in robot_names
                            if str(r).strip().strip('/')]
        self.world_frame = p('world_frame', 'world').value
        self.base_frame_suffix = p('base_frame_suffix', 'base_link').value

        self.resolution = float(p('resolution', 0.20).value)
        self.width_m = float(p('width_m', 20.0).value)
        self.height_m = float(p('height_m', 20.0).value)
        self.origin_x = float(p('origin_x', -10.0).value)
        self.origin_y = float(p('origin_y', -10.0).value)

        self.explore_deposit_rate = float(p('explore_deposit_rate', 0.4).value)
        self.explore_deposit_radius_m = float(
            p('explore_deposit_radius_m', 0.25).value)
        self.explore_decay_rate = float(p('explore_decay_rate', 0.01).value)

        self.return_deposit_rate = float(p('return_deposit_rate', 0.6).value)
        self.return_deposit_radius_m = float(
            p('return_deposit_radius_m', 0.25).value)
        self.return_decay_rate = float(p('return_decay_rate', 0.005).value)

        self.max_value = float(p('max_value', 1.0).value)
        self.zero_threshold = float(p('zero_threshold', 0.001).value)
        self.update_hz = float(p('update_hz', 5.0).value)
        self.robot_timeout_sec = float(p('robot_timeout_sec', 2.0).value)

        # Fail fast on values that would break the maths.
        if self.resolution <= 0.0:
            raise ValueError('resolution must be > 0')
        if self.update_hz <= 0.0:
            raise ValueError('update_hz must be > 0')
        if self.max_value <= 0.0:
            raise ValueError('max_value must be > 0')
        if self.robot_timeout_sec <= 0.0:
            raise ValueError('robot_timeout_sec must be > 0')
        if not self.robot_names:
            self.get_logger().warn(
                'robot_names is empty: the grid will only evaporate.')

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------

    def _on_mode(self, robot: str, msg: String) -> None:
        """Store a robot's trail mode; ignore anything not in VALID_MODES."""
        mode = msg.data.strip().lower()
        if mode not in VALID_MODES:
            self.get_logger().warn(
                f'Ignoring invalid pheromone_mode "{msg.data}" from {robot} '
                f'(expected one of {VALID_MODES}).',
                throttle_duration_sec=WARN_THROTTLE_SEC)
            return
        if mode != self.robot_modes[robot]:
            self.get_logger().info(
                f'{robot} pheromone_mode: {self.robot_modes[robot]} -> {mode}')
        self.robot_modes[robot] = mode

    def _on_timer(self) -> None:
        """One step: evaporate, deposit, publish."""
        now = self.get_clock().now()

        dt = self._compute_dt(now)
        if dt is not None:
            # 1) Evaporate each layer at its own rate.
            decay_grid(self.explore_grid, self.explore_decay_rate, dt,
                       self.zero_threshold)
            decay_grid(self.return_grid, self.return_decay_rate, dt,
                       self.zero_threshold)

            # 2) Deposit for every robot with a fresh, in-bounds pose.
            for robot in self.robot_names:
                self._deposit_for_robot(robot, now, dt)

        # 3) Always publish so RViz / subscribers see the current grid.
        self._publish(now)

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    def _compute_dt(self, now: Time) -> Optional[float]:
        """Return elapsed seconds, or None if this tick should not update.

        The first tick, a backwards clock (sim restart), and jumps longer
        than MAX_DT_SEC (e.g. /clock starting) only reset the reference time.
        """
        last = self.last_update_time
        self.last_update_time = now
        if last is None:
            return None
        dt = (now - last).nanoseconds * 1e-9
        if dt <= 0.0:
            if dt < 0.0:
                self.get_logger().warn(
                    f'Clock went backwards by {-dt:.3f} s; skipping update.',
                    throttle_duration_sec=WARN_THROTTLE_SEC)
            return None
        if dt > MAX_DT_SEC:
            self.get_logger().warn(
                f'Clock jumped {dt:.2f} s (> {MAX_DT_SEC} s); skipping update.',
                throttle_duration_sec=WARN_THROTTLE_SEC)
            return None
        return dt

    def _lookup_pose(self, robot: str, now: Time
                     ) -> Tuple[Optional[Tuple[float, float]], str]:
        """Estimated (x, y) of ``robot`` in the world frame, via TF only.

        Returns ``((x, y), '')`` when fresh, or ``(None, reason)`` when the
        transform is missing, detached (e.g. slam_toolbox not started yet)
        or older than ``robot_timeout_sec``.
        """
        base_frame = f'{robot}/{self.base_frame_suffix}'
        try:
            # Time() = latest transform available in the buffer.
            tf = self.tf_buffer.lookup_transform(
                self.world_frame, base_frame, Time())
        except TransformException as exc:
            return None, (f'TF {self.world_frame} -> {base_frame} '
                          f'unavailable ({type(exc).__name__})')

        stamp = Time.from_msg(tf.header.stamp,
                              clock_type=now.clock_type)
        age = (now - stamp).nanoseconds * 1e-9
        if abs(age) > self.robot_timeout_sec:
            return None, f'TF for {robot} is stale (age {age:.2f} s)'

        t = tf.transform.translation
        return (float(t.x), float(t.y)), ''

    def _deposit_for_robot(self, robot: str, now: Time, dt: float) -> None:
        """Stamp the robot's current mode layer(s) at its estimated pose."""
        mode = self.robot_modes[robot]

        pose, reason = self._lookup_pose(robot, now)
        if pose is None:
            self._set_active(robot, False, reason)
            return

        cell = world_to_grid(pose[0], pose[1], self.origin_x, self.origin_y,
                             self.resolution, self.width_cells,
                             self.height_cells)
        if cell is None:
            # Odometry drift can push the estimate past the walls.
            self._set_active(
                robot, False,
                f'{robot} estimated pose ({pose[0]:.2f}, {pose[1]:.2f}) is '
                f'outside the grid')
            return

        self._set_active(robot, True, '')
        if mode == 'none':
            return
        row, col = cell
        if mode in ('explore', 'both'):
            stamp_grid(self.explore_grid, row, col, self.explore_kernel,
                       self.explore_deposit_rate * dt, self.max_value)
        if mode in ('return', 'both'):
            stamp_grid(self.return_grid, row, col, self.return_kernel,
                       self.return_deposit_rate * dt, self.max_value)

    def _set_active(self, robot: str, active: bool, reason: str) -> None:
        """Log the first state, then only when a robot starts or stops."""
        if active == self.robot_active[robot]:
            return
        self.robot_active[robot] = active
        if active:
            self.get_logger().info(f'{robot}: fresh pose, depositing.')
        else:
            self.get_logger().warn(f'{robot}: not depositing - {reason}.')

    def _make_info(self, now: Time) -> MapMetaData:
        """Grid metadata (shared by both layers)."""
        info = MapMetaData()
        info.map_load_time = now.to_msg()
        info.resolution = float(self.resolution)
        info.width = self.width_cells
        info.height = self.height_cells
        info.origin.position.x = self.origin_x
        info.origin.position.y = self.origin_y
        info.origin.position.z = 0.0
        info.origin.orientation.w = 1.0  # no rotation: rows +y, cols +x
        return info

    def _publish(self, now: Time) -> None:
        """Publish both layers as OccupancyGrid (0..100) in the world frame."""
        info = self._make_info(now)
        stamp = now.to_msg()
        for grid, pub in ((self.explore_grid, self.explore_pub),
                          (self.return_grid, self.return_pub)):
            msg = OccupancyGrid()
            msg.header.stamp = stamp
            msg.header.frame_id = self.world_frame
            msg.info = info
            msg.data = float_grid_to_occupancy_data(grid, self.max_value)
            pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = PheromoneGridNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()