"""Offline test publisher: scripted deposits for 3 fake robots (no Gazebo).

Publishes ``swarm_interfaces/PheromoneDeposit`` on /pheromone/deposit, in
the ``nest`` frame, exactly as real robots would (INTERFACE.md). It does
NOT publish TF, so it can never fight with the simulator's TF tree.

Positions are in ``nest`` coordinates. The fake robots start on swarm_sim's
real spawn poses (world (-8.5, -9.2), (-8.5, -8.7), (-8.5, -8.2) with the
nest centre at world (-8.5, -8.2)), so in nest they start at
(0, -1.0), (0, -0.5) and (0, 0).

Scenarios:
    robot_1  Every 2 * robot_1_return_after_sec (20 s): drives 3 m out
             along y = -1.0 laying the EXPLORED trail, then "finds the
             target" and returns along y = -1.4 laying the TARGET trail.
             Tests both layers.
    robot_2  Ping-pongs 6 m along y = -0.5 on the EXPLORED trail, with
             odometry drift that grows over time (mostly +y), so each pass
             lands a little higher: a fan of lines instead of one line.
    robot_3  Drives diagonally on the EXPLORED trail, then stops depositing
             after robot_3_fail_after_sec (12 s): its trail should fade.

Run it with the grid node on the same clock:
    ros2 run pheromone_grid pheromone_grid_node --ros-args -p use_sim_time:=false
    ros2 run pheromone_grid dummy_swarm_pub

TEST tool only: never launched in real experiments.
"""

import math
from typing import Optional, Tuple

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from swarm_interfaces.msg import PheromoneDeposit

NODE_NAME = 'dummy_swarm_pub'
GRID_FRAME = 'nest'

# Start positions in the nest frame (swarm_sim spawn poses - nest centre).
START = {
    'robot_1': (0.0, -1.0),
    'robot_2': (0.0, -0.5),
    'robot_3': (0.0, 0.0),
}
SPEED = 0.2                    # m/s, the agreed ant-controller speed
ROBOT_1_RETURN_LANE_Y = -1.4
ROBOT_2_SPAN = 6.0             # ping-pong length (m)

EXPLORED = PheromoneDeposit.EXPLORED
TARGET = PheromoneDeposit.TARGET


class DummySwarmPub(Node):
    """Publishes scripted deposits for robot_1..robot_3."""

    def __init__(self) -> None:
        super().__init__(NODE_NAME)
        p = self.declare_parameter
        rate = float(p('publish_rate_hz', 4.0).value)
        self.amount = float(p('deposit_amount', 1.0).value)
        self.return_after = float(p('robot_1_return_after_sec', 10.0).value)
        self.fail_after = float(p('robot_3_fail_after_sec', 12.0).value)
        self.drift_rate = float(p('robot_2_drift_rate_m_s', 0.008).value)
        if rate <= 0.0 or self.return_after <= 0.0:
            raise ValueError('publish_rate_hz and robot_1_return_after_sec '
                             'must be > 0')

        self.pub = self.create_publisher(PheromoneDeposit,
                                         '/pheromone/deposit', 50)
        self.start_time: Optional[Time] = None
        self.robot_1_trail: Optional[int] = None
        self.robot_3_failed = False
        self.create_timer(1.0 / rate, self._on_timer)
        self.get_logger().info(
            f'Dummy swarm: {self.amount} units per deposit at {rate} Hz in '
            f'"{GRID_FRAME}"; robot_1 switches to TARGET after '
            f'{self.return_after:.0f} s, robot_3 stops after '
            f'{self.fail_after:.0f} s. use_sim_time='
            f'{self.get_parameter("use_sim_time").value}')

    # ------------------------------------------------------------------
    # Scripted motion: each returns (x, y, trail_type) in the nest frame
    # ------------------------------------------------------------------

    def _robot_1(self, t: float) -> Tuple[float, float, int]:
        x0, y0 = START['robot_1']
        leg = self.return_after
        phase = t % (2.0 * leg)
        far_x = x0 + SPEED * leg
        if phase < leg:
            return x0 + SPEED * phase, y0, EXPLORED
        s = (phase - leg) / leg  # 0..1 along the way back
        return (far_x + (x0 - far_x) * s,
                y0 + (ROBOT_1_RETURN_LANE_Y - y0) * s, TARGET)

    def _robot_2(self, t: float) -> Tuple[float, float, int]:
        x0, y0 = START['robot_2']
        leg_time = ROBOT_2_SPAN / SPEED
        phase = t % (2.0 * leg_time)
        if phase < leg_time:
            true_x = x0 + SPEED * phase
        else:
            true_x = x0 + ROBOT_2_SPAN - SPEED * (phase - leg_time)
        # The robot's OWN estimate drifts; that is what it deposits with.
        return (true_x + 0.25 * self.drift_rate * t,
                y0 + self.drift_rate * t, EXPLORED)

    def _robot_3(self, t: float) -> Tuple[float, float, int]:
        x0, y0 = START['robot_3']
        d = SPEED * t
        return x0 + d / math.sqrt(2.0), y0 + d / math.sqrt(2.0), EXPLORED

    # ------------------------------------------------------------------

    def _on_timer(self) -> None:
        now = self.get_clock().now()
        if self.start_time is None:
            self.start_time = now
        t = (now - self.start_time).nanoseconds * 1e-9

        poses = {'robot_1': self._robot_1(t), 'robot_2': self._robot_2(t)}
        if t < self.fail_after:
            poses['robot_3'] = self._robot_3(t)
        elif not self.robot_3_failed:
            self.robot_3_failed = True
            self.get_logger().warn(
                f't={t:.1f} s: robot_3 FAILED, no more deposits. Its trail '
                f'should now only fade.')

        trail_1 = poses['robot_1'][2]
        if trail_1 != self.robot_1_trail:
            self.robot_1_trail = trail_1
            self.get_logger().info(
                f't={t:5.1f} s  robot_1 -> '
                f'{"TARGET" if trail_1 == TARGET else "EXPLORED"} trail')

        stamp = now.to_msg()
        for name, (x, y, trail) in poses.items():
            msg = PheromoneDeposit()
            msg.header.stamp = stamp
            msg.header.frame_id = GRID_FRAME
            msg.robot_id = name
            msg.trail_type = trail
            msg.x = x
            msg.y = y
            msg.amount = self.amount
            self.pub.publish(msg)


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
