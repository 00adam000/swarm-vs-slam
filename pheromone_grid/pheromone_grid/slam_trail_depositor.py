"""Setup 4 (SLAM + trails): deposit explored scent from a robot's SLAM pose.

One instance per robot (parameter ``robot_name``). Following INTERFACE.md:

    "each robot deposits ... with its own SLAM pose, converted into nest
     using its known start pose (its SLAM map starts where the robot
     started)."

The pose comes from ONE TF lookup, ``nest -> <robot>/base_link``, which
chains:
    nest -> world -> <robot>/map      static, known start pose (swarm_sim)
    <robot>/map -> <robot>/odom       this robot's own SLAM correction
    <robot>/odom -> <robot>/base_link this robot's own odometry
No ground truth, no other robot's data, and no map ever leaves the robot:
only (x, y, amount, robot_id, trail_type) goes to /pheromone/deposit.

Deposits are skipped while the TF is missing (before slam_toolbox starts)
or stale, and while the robot is standing still, so idle robots do not
build up scent on the nest pad.
"""

import math
from typing import Optional, Tuple

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from swarm_interfaces.msg import PheromoneDeposit
from tf2_ros import Buffer, TransformException, TransformListener

from pheromone_grid.ros_utils import apply_default_use_sim_time

WARN_THROTTLE_SEC = 10.0


class SlamTrailDepositor(Node):
    """Publishes this robot's explored-trail deposits from its SLAM pose."""

    def __init__(self) -> None:
        super().__init__('slam_trail_depositor')
        apply_default_use_sim_time(self, default=True)

        p = self.declare_parameter
        self.robot = str(p('robot_name', 'robot_1').value).strip('/ ')
        self.grid_frame = str(p('grid_frame', 'nest').value)
        base_suffix = str(p('base_frame_suffix', 'base_link').value)
        self.trail_type = int(p('trail_type', PheromoneDeposit.EXPLORED).value)
        period = float(p('deposit_period_sec', 0.5).value)
        self.amount = float(p('deposit_amount', 0.5).value)
        self.min_move = float(p('min_move_m', 0.02).value)
        self.tf_timeout = float(p('tf_timeout_sec', 2.0).value)
        if not self.robot:
            raise ValueError('robot_name must be set (e.g. robot_1)')
        if period <= 0.0:
            raise ValueError('deposit_period_sec must be > 0')
        if self.trail_type not in (PheromoneDeposit.EXPLORED,
                                   PheromoneDeposit.TARGET):
            raise ValueError('trail_type must be 0 (EXPLORED) or 1 (TARGET)')

        self.base_frame = f'{self.robot}/{base_suffix}'
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(PheromoneDeposit,
                                         '/pheromone/deposit', 10)

        self.last_xy: Optional[Tuple[float, float]] = None
        self.active: Optional[bool] = None   # for state-change logging
        self.create_timer(period, self._on_timer)
        self.get_logger().info(
            f'[{self.robot}] depositing trail_type={self.trail_type} '
            f'{self.amount} every {period} s from TF {self.grid_frame} -> '
            f'{self.base_frame}')

    def _lookup(self, now: Time) -> Tuple[Optional[Tuple[float, float]], str]:
        """Own SLAM pose in the grid frame, or (None, reason)."""
        try:
            tf = self.tf_buffer.lookup_transform(
                self.grid_frame, self.base_frame, Time())
        except TransformException as exc:
            return None, (f'TF {self.grid_frame} -> {self.base_frame} '
                          f'unavailable ({type(exc).__name__})')
        stamp = Time.from_msg(tf.header.stamp, clock_type=now.clock_type)
        age = (now - stamp).nanoseconds * 1e-9
        if abs(age) > self.tf_timeout:
            return None, f'TF is stale (age {age:.2f} s)'
        t = tf.transform.translation
        return (float(t.x), float(t.y)), ''

    def _set_active(self, active: bool, reason: str = '') -> None:
        if active == self.active:
            return
        self.active = active
        if active:
            self.get_logger().info(f'[{self.robot}] pose available, depositing.')
        else:
            self.get_logger().warn(f'[{self.robot}] not depositing: {reason}.')

    def _on_timer(self) -> None:
        now = self.get_clock().now()
        pose, reason = self._lookup(now)
        if pose is None:
            self._set_active(False, reason)
            return
        self._set_active(True)

        x, y = pose
        if self.last_xy is not None and math.hypot(
                x - self.last_xy[0], y - self.last_xy[1]) < self.min_move:
            return  # standing still: no deposit
        self.last_xy = (x, y)

        msg = PheromoneDeposit()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self.grid_frame
        msg.robot_id = self.robot
        msg.trail_type = self.trail_type
        msg.x = x
        msg.y = y
        msg.amount = self.amount
        self.pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = SlamTrailDepositor()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
