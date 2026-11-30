"""Offline test publisher: fakes 3 robots' TF and trail modes (no Gazebo).

Publishes, at ``publish_rate_hz`` (10 Hz):
    /tf                    world -> robot_i/base_link  (i = 1, 2, 3)
    /robot_i/pheromone_mode  std_msgs/String (republished at 1 Hz)

Scenarios (all start on the real nest spawn poses, facing +x):
    robot_1  Cycles every 2 * robot_1_return_after_sec (20 s by default):
             drives out along y = -9.2 in "explore" mode for 10 s, then
             switches to "return" and drives back to the nest along a lane
             0.4 m lower (y = -9.6), so the two layers sit side by side in
             RViz. Tests the second trail layer and mode switching.
    robot_2  Ping-pongs along y = -8.7 between x = -8.5 and x = -2.5 in
             "explore" mode. The published pose has drift that grows with
             time (+y mostly), so every pass lands a little higher: you see
             a fan of parallel lines instead of one line. This mimics
             odometry drift, which the grid copies because it only sees TF.
    robot_3  Drives diagonally (+x, +y) in "explore" mode, then STOPS
             publishing TF after robot_3_fail_after_sec (12 s). The grid
             node should report it stale after robot_timeout_sec (2 s), and
             its trail should then only fade.

Uses the node clock for TF stamps, so run the grid node with the same
time source. This node defaults to use_sim_time:=false (the rclpy default);
run pheromone_grid_node with ``-p use_sim_time:=false`` too.

This node is a TEST tool only. It is never launched in real experiments.
"""

import math
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

NODE_NAME = 'dummy_swarm_pub'
WORLD_FRAME = 'world'

# Real nest spawn poses from swarm_sim (yaw = 0 for all).
NEST = {
    'robot_1': (-8.5, -9.2),
    'robot_2': (-8.5, -8.7),
    'robot_3': (-8.5, -8.2),
}

SPEED = 0.3                 # m/s, all robots
ROBOT_1_RETURN_LANE_Y = -9.6
ROBOT_2_FAR_X = -2.5        # ping-pong turning point
MODE_REPUBLISH_SEC = 1.0


def yaw_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    """(x, y, z, w) quaternion for a rotation of ``yaw`` about +z."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class DummySwarmPub(Node):
    """Publishes scripted robot poses (TF) and pheromone modes."""

    def __init__(self) -> None:
        super().__init__(NODE_NAME)

        rate = float(self.declare_parameter('publish_rate_hz', 10.0).value)
        self.return_after = float(
            self.declare_parameter('robot_1_return_after_sec', 10.0).value)
        self.fail_after = float(
            self.declare_parameter('robot_3_fail_after_sec', 12.0).value)
        self.drift_rate = float(
            self.declare_parameter('robot_2_drift_rate_m_s', 0.012).value)
        if rate <= 0.0 or self.return_after <= 0.0:
            raise ValueError('publish_rate_hz and robot_1_return_after_sec '
                             'must be > 0')

        self.tf_broadcaster = TransformBroadcaster(self)
        self.mode_pubs = {
            name: self.create_publisher(String, f'/{name}/pheromone_mode', 10)
            for name in NEST}
        self.current_modes = {name: '' for name in NEST}

        self.start_time: Optional[Time] = None
        self.last_mode_publish: Optional[Time] = None
        self.robot_3_failed = False

        self.timer = self.create_timer(1.0 / rate, self._on_timer)
        self.get_logger().info(
            f'Dummy swarm started: robot_1 returns after {self.return_after:.0f} s, '
            f'robot_3 fails after {self.fail_after:.0f} s, robot_2 drift '
            f'{self.drift_rate:.3f} m/s. use_sim_time='
            f'{self.get_parameter("use_sim_time").value}')

    # ------------------------------------------------------------------
    # Scripted motion (each returns x, y, yaw, mode)
    # ------------------------------------------------------------------

    def _robot_1(self, t: float) -> Tuple[float, float, float, str]:
        """Out along y=-9.2 (explore), back along y=-9.6 (return), repeat."""
        x0, y0 = NEST['robot_1']
        leg = self.return_after
        phase = t % (2.0 * leg)
        far_x = x0 + SPEED * leg
        if phase < leg:
            # Outbound. (At the start of each cycle the robot snaps 0.4 m
            # from the return lane back to the outbound lane; fine for a test.)
            return x0 + SPEED * phase, y0, 0.0, 'explore'
        # Return: straight line from (far_x, y0) to (x0, return lane).
        s = (phase - leg) / leg  # 0..1
        x = far_x + (x0 - far_x) * s
        y = y0 + (ROBOT_1_RETURN_LANE_Y - y0) * s
        yaw = math.atan2(ROBOT_1_RETURN_LANE_Y - y0, x0 - far_x)
        return x, y, yaw, 'return'

    def _robot_2(self, t: float) -> Tuple[float, float, float, str]:
        """Ping-pong in x with drift that grows over time."""
        x0, y0 = NEST['robot_2']
        span = ROBOT_2_FAR_X - x0
        leg_time = span / SPEED
        phase = t % (2.0 * leg_time)
        if phase < leg_time:
            true_x, yaw = x0 + SPEED * phase, 0.0
        else:
            true_x, yaw = ROBOT_2_FAR_X - SPEED * (phase - leg_time), math.pi
        # Drift the "odometry" estimate: mostly +y, a little +x, plus a slow
        # heading error. The grid node sees only this drifted pose.
        drift_x = 0.25 * self.drift_rate * t
        drift_y = self.drift_rate * t
        yaw += 0.002 * t
        return true_x + drift_x, y0 + drift_y, yaw, 'explore'

    def _robot_3(self, t: float) -> Tuple[float, float, float, str]:
        """Diagonal (+x, +y) at SPEED, in explore mode."""
        x0, y0 = NEST['robot_3']
        yaw = math.pi / 4.0
        d = SPEED * t
        return x0 + d * math.cos(yaw), y0 + d * math.sin(yaw), yaw, 'explore'

    # ------------------------------------------------------------------
    # Timer
    # ------------------------------------------------------------------

    def _on_timer(self) -> None:
        now = self.get_clock().now()
        if self.start_time is None:
            self.start_time = now
        t = (now - self.start_time).nanoseconds * 1e-9

        states = {
            'robot_1': self._robot_1(t),
            'robot_2': self._robot_2(t),
        }
        if t < self.fail_after:
            states['robot_3'] = self._robot_3(t)
        elif not self.robot_3_failed:
            self.robot_3_failed = True
            self.get_logger().warn(
                f'robot_3 FAILED at t={t:.1f} s: no more TF. Expect the grid '
                f'node to report it stale in ~2 s.')

        transforms = []
        stamp = now.to_msg()
        for name, (x, y, yaw, mode) in states.items():
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = WORLD_FRAME
            tf.child_frame_id = f'{name}/base_link'
            tf.transform.translation.x = x
            tf.transform.translation.y = y
            tf.transform.translation.z = 0.0
            qx, qy, qz, qw = yaw_to_quaternion(yaw)
            tf.transform.rotation.x = qx
            tf.transform.rotation.y = qy
            tf.transform.rotation.z = qz
            tf.transform.rotation.w = qw
            transforms.append(tf)
            self._update_mode(name, mode, t)
        self.tf_broadcaster.sendTransform(transforms)

        # Republish modes at 1 Hz so a grid node started later still gets
        # them (the mode topic is VOLATILE).
        if (self.last_mode_publish is None or
                (now - self.last_mode_publish).nanoseconds * 1e-9
                >= MODE_REPUBLISH_SEC):
            self.last_mode_publish = now
            for name in states:
                self.mode_pubs[name].publish(
                    String(data=self.current_modes[name]))

    def _update_mode(self, name: str, mode: str, t: float) -> None:
        """Publish immediately on a mode change and log it."""
        if mode == self.current_modes[name]:
            return
        self.current_modes[name] = mode
        self.mode_pubs[name].publish(String(data=mode))
        self.get_logger().info(f't={t:5.1f} s  {name} -> "{mode}"')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = DummySwarmPub()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()