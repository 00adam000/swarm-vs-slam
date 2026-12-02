"""Shared pheromone grid, as specified in the repo INTERFACE.md.

    robots -> /pheromone/deposit    swarm_interfaces/PheromoneDeposit
    grid   -> /pheromone/explored   nav_msgs/OccupancyGrid (0..100, transient local)
    grid   -> /pheromone/target     nav_msgs/OccupancyGrid (same format)

This is a drop-in replacement for ant_sandbox's pheromone_stub, with the
same topics, parameters and maths, so the ant controller sees identical
values:
    * a deposit adds ``amount`` to the cell containing (x, y)
      (deposit_radius_m > 0 spreads it over a small disc instead);
    * deposits whose frame is not ``grid_frame``, whose trail_type is
      unknown, or whose position is outside the grid are dropped with a
      warning (never clamped to the edge);
    * evaporation is a fraction lost per second: layer *= (1 - rate) ** dt;
    * a cell reads 100 when it holds ``saturation`` units.

Additions over the stub: separate evaporation rate per trail, input
validation (NaN, negative amounts), a guard against /clock jumps, and a
log line the first time each robot deposits.

The grid only ever receives what INTERFACE.md allows: a position (the
robot's OWN pose estimate), an amount, a robot id and a trail type. It never
sees scans, maps, ground truth or TF.
"""

import math
from typing import Dict, Optional, Set

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from rclpy.time import Time

from nav_msgs.msg import OccupancyGrid
from swarm_interfaces.msg import PheromoneDeposit

from pheromone_grid.grid_utils import (create_gaussian_kernel, decay_grid,
                                       deposit_at, evaporation_decay_constant,
                                       float_grid_to_occupancy_data,
                                       grid_dimensions)
from pheromone_grid.ros_utils import apply_default_use_sim_time

NODE_NAME = 'pheromone_grid_node'

# trail_type -> (name, output topic)
LAYERS = {
    PheromoneDeposit.EXPLORED: ('explored', '/pheromone/explored'),
    PheromoneDeposit.TARGET: ('target', '/pheromone/target'),
}

# A timer step longer than this (s) is treated as a clock jump (e.g. /clock
# starting), so it does not wipe out the grid in one go.
MAX_DT_SEC = 2.0
WARN_THROTTLE_SEC = 5.0


class PheromoneGridNode(Node):
    """Accumulates deposits, evaporates them and publishes both trails."""

    def __init__(self) -> None:
        super().__init__(NODE_NAME)
        apply_default_use_sim_time(self, default=True)
        self._load_parameters()

        self.width_cells, self.height_cells = grid_dimensions(
            self.width_m, self.height_m, self.resolution)
        shape = (self.height_cells, self.width_cells)
        # One float layer per trail type, in "units" (saturation = 100).
        self.layers: Dict[int, np.ndarray] = {
            t: np.zeros(shape, dtype=np.float64) for t in LAYERS}
        self.decay_k = {
            PheromoneDeposit.EXPLORED:
                evaporation_decay_constant(self.explored_evaporation),
            PheromoneDeposit.TARGET:
                evaporation_decay_constant(self.target_evaporation),
        }
        self.kernel = create_gaussian_kernel(self.deposit_radius,
                                             self.resolution)
        self.seen_robots: Set[str] = set()

        latched = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.grid_pubs = {
            t: self.create_publisher(OccupancyGrid, topic, latched)
            for t, (_, topic) in LAYERS.items()}
        # Up to 5 robots may deposit at once, hence the deeper queue.
        self.create_subscription(PheromoneDeposit, '/pheromone/deposit',
                                 self._on_deposit, 50)

        self.last_time: Optional[Time] = None
        self.create_timer(1.0 / self.publish_rate, self._on_timer)

        self.get_logger().info(
            f'Pheromone grid ready: {self.width_cells}x{self.height_cells} '
            f'cells of {self.resolution} m in "{self.grid_frame}", origin '
            f'({self.origin_x}, {self.origin_y}), evaporation explored='
            f'{self.explored_evaporation}/s target={self.target_evaporation}/s, '
            f'saturation={self.saturation}, {self.publish_rate} Hz, '
            f'use_sim_time={self.get_parameter("use_sim_time").value}')

    # ------------------------------------------------------------------
    # Parameters (names and defaults follow INTERFACE.md / pheromone_stub)
    # ------------------------------------------------------------------

    def _load_parameters(self) -> None:
        p = self.declare_parameter
        self.grid_frame = str(p('grid_frame', 'nest').value)
        self.resolution = float(p('resolution', 0.25).value)
        # Defaults match config/pheromone_params.yaml (maze + 1 m margin).
        self.width_m = float(p('width_m', 22.0).value)
        self.height_m = float(p('height_m', 22.0).value)
        self.origin_x = float(p('origin_x', -2.5).value)
        self.origin_y = float(p('origin_y', -2.8).value)
        self.explored_evaporation = float(
            p('explored_evaporation_rate', 0.0008).value)
        self.target_evaporation = float(
            p('target_evaporation_rate', 0.0008).value)
        self.saturation = float(p('saturation', 10.0).value)
        self.publish_rate = float(p('publish_rate', 2.0).value)
        self.deposit_radius = float(p('deposit_radius_m', 0.0).value)
        self.zero_threshold = float(p('zero_threshold', 0.001).value)

        if self.resolution <= 0.0:
            raise ValueError('resolution must be > 0')
        if self.publish_rate <= 0.0:
            raise ValueError('publish_rate must be > 0')
        if self.saturation <= 0.0:
            raise ValueError('saturation must be > 0')

    # ------------------------------------------------------------------
    # Deposits
    # ------------------------------------------------------------------

    def _on_deposit(self, msg: PheromoneDeposit) -> None:
        """Validate one deposit and add it to its trail layer."""
        if msg.header.frame_id != self.grid_frame:
            self.get_logger().warn(
                f'Ignoring deposit from {msg.robot_id!r} in frame '
                f'"{msg.header.frame_id}", expected "{self.grid_frame}"',
                throttle_duration_sec=WARN_THROTTLE_SEC)
            return
        layer = self.layers.get(msg.trail_type)
        if layer is None:
            self.get_logger().warn(
                f'Ignoring unknown trail_type {msg.trail_type} from '
                f'{msg.robot_id!r}', throttle_duration_sec=WARN_THROTTLE_SEC)
            return
        amount = float(msg.amount)
        if not (math.isfinite(msg.x) and math.isfinite(msg.y)
                and math.isfinite(amount)) or amount < 0.0:
            self.get_logger().warn(
                f'Ignoring invalid deposit from {msg.robot_id!r}: '
                f'x={msg.x}, y={msg.y}, amount={amount}',
                throttle_duration_sec=WARN_THROTTLE_SEC)
            return

        if not deposit_at(layer, msg.x, msg.y, amount, self.origin_x,
                          self.origin_y, self.resolution, self.kernel):
            # A drifting robot can believe it is outside the map: drop it.
            self.get_logger().warn(
                f'Deposit from {msg.robot_id!r} at ({msg.x:.2f}, {msg.y:.2f}) '
                f'is outside the grid', throttle_duration_sec=WARN_THROTTLE_SEC)
            return

        if msg.robot_id not in self.seen_robots:
            self.seen_robots.add(msg.robot_id)
            self.get_logger().info(
                f'First deposit from {msg.robot_id!r} '
                f'({LAYERS[msg.trail_type][0]} trail)')

    # ------------------------------------------------------------------
    # Evaporate + publish
    # ------------------------------------------------------------------

    def _on_timer(self) -> None:
        now = self.get_clock().now()
        dt = self._compute_dt(now)
        for trail_type, layer in self.layers.items():
            if dt is not None:
                decay_grid(layer, self.decay_k[trail_type], dt,
                           self.zero_threshold)
            self.grid_pubs[trail_type].publish(self._to_msg(layer, now))

    def _compute_dt(self, now: Time) -> Optional[float]:
        """Elapsed seconds, or None to skip evaporation this tick."""
        last, self.last_time = self.last_time, now
        if last is None:
            return None
        dt = (now - last).nanoseconds * 1e-9
        if dt <= 0.0:
            return None  # sim reset / clock went backwards
        if dt > MAX_DT_SEC:
            self.get_logger().warn(
                f'Clock jumped {dt:.2f} s; skipping evaporation this tick.',
                throttle_duration_sec=WARN_THROTTLE_SEC)
            return None
        return dt

    def _to_msg(self, layer: np.ndarray, now: Time) -> OccupancyGrid:
        """Layer (units) -> OccupancyGrid (0..100, 100 = saturation)."""
        msg = OccupancyGrid()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self.grid_frame
        msg.info.map_load_time = now.to_msg()
        msg.info.resolution = float(self.resolution)
        msg.info.width = self.width_cells
        msg.info.height = self.height_cells
        msg.info.origin.position.x = self.origin_x
        msg.info.origin.position.y = self.origin_y
        msg.info.origin.orientation.w = 1.0
        msg.data = float_grid_to_occupancy_data(layer, self.saturation)
        return msg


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