"""odom_drift_tf - lets slam_toolbox and Nav2 use Adam's drifted odometry.

Adam's ant_sandbox/odom_drift node publishes the topic /robot_N/odom_drift: the robot's pose
from noisy wheel odometry (frame "nest"). slam_toolbox and Nav2 need odometry as a TF, not a
topic. Gazebo already publishes robot_N/odom -> robot_N/base_link, and a frame can have only
one parent, so this node publishes the frame ABOVE it:

    robot_N/map --(slam_toolbox)--> robot_N/odom_drift --(this node)--> robot_N/odom
                --(Gazebo)--> robot_N/base_link --> robot_N/lidar_link

The node chooses robot_N/odom_drift -> robot_N/odom so that the whole chain
robot_N/odom_drift -> robot_N/base_link equals the drifted pose. The drifted pose is
re-anchored once, at the first message, so that it starts where Gazebo's odometry starts
(the start pose itself is not an error). The node logs the odometry error every 10 s:
the distance and heading between the drifted pose and Gazebo's (true) odometry pose.

Every SLAM-side reader of the robot's pose (slam_toolbox, Nav2, hybrid_frontier_node,
slam_trail_depositor) then sees drifted odometry, corrected only by this robot's own SLAM.
Ground truth (/ground_truth/robot_N) is never read here.

Each /robot_N/odom_drift message carries the stamp of the /robot_N/odom message it was made
from, so the two are paired by stamp.
"""

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

KEEP = 200  # unmatched messages kept per topic (10 s at 20 Hz)


def _wrap(t):
    return math.atan2(math.sin(t), math.cos(t))


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _pose2d(msg):
    p = msg.pose.pose
    return (p.position.x, p.position.y, _yaw(p.orientation))


def compose(a, b):
    """Planar transform a then b (both (x, y, yaw))."""
    ax, ay, at = a
    bx, by, bt = b
    c, s = math.cos(at), math.sin(at)
    return (ax + c * bx - s * by, ay + s * bx + c * by, _wrap(at + bt))


def inverse(a):
    x, y, t = a
    c, s = math.cos(t), math.sin(t)
    return (-c * x - s * y, s * x - c * y, -t)


def _key(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class OdomDriftTf(Node):
    def __init__(self):
        super().__init__('odom_drift_tf')
        robot = self.declare_parameter('robot_name', '').value or self.get_namespace().strip('/')
        if not robot:
            raise RuntimeError('odom_drift_tf must run in a robot namespace (e.g. /robot_1) or get robot_name')
        self.robot = robot
        self.parent = f'{robot}/' + self.declare_parameter('drift_frame_suffix', 'odom_drift').value
        self.child = f'{robot}/' + self.declare_parameter('odom_frame_suffix', 'odom').value

        self.odom = {}    # stamp -> Gazebo odometry pose
        self.drift = {}   # stamp -> drifted pose
        self.anchor = None
        self.published = 0
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Odometry, 'odom', self._on_odom, 50)
        self.create_subscription(Odometry, 'odom_drift', self._on_drift, 50)
        self.create_timer(10.0, self._report)
        self.get_logger().info(f'[{robot}] publishing TF {self.parent} -> {self.child} '
                               f'from {self.get_namespace()}/odom_drift and {self.get_namespace()}/odom')

    def _on_odom(self, msg):
        self._store(self.odom, msg)

    def _on_drift(self, msg):
        self._store(self.drift, msg)

    def _store(self, table, msg):
        k = _key(msg.header.stamp)
        table[k] = (_pose2d(msg), msg.header.stamp)
        if k in self.odom and k in self.drift:
            (odom, stamp) = self.odom.pop(k)
            (drift, _) = self.drift.pop(k)
            self._publish(odom, drift, stamp)
            # anything older than a matched pair will never be matched
            for t in (self.odom, self.drift):
                for old in [s for s in t if s < k]:
                    del t[old]
        if len(table) > KEEP:
            for old in sorted(table)[:len(table) - KEEP]:
                del table[old]

    def _publish(self, odom, drift, stamp):
        if self.anchor is None:
            # re-anchor: from now on the drifted pose starts where Gazebo's odometry starts
            self.anchor = compose(odom, inverse(drift))
            self.get_logger().info(f'[{self.robot}] anchored drifted odometry to Gazebo odometry')
        x, y, t = compose(compose(self.anchor, drift), inverse(odom))
        tfm = TransformStamped()
        tfm.header.stamp = stamp
        tfm.header.frame_id = self.parent
        tfm.child_frame_id = self.child
        tfm.transform.translation.x = x
        tfm.transform.translation.y = y
        tfm.transform.rotation.z = math.sin(t / 2.0)
        tfm.transform.rotation.w = math.cos(t / 2.0)
        self.tf.sendTransform(tfm)
        self.published += 1
        dx, dy, dt = compose(self.anchor, drift)
        self.last_error = (math.hypot(dx - odom[0], dy - odom[1]), math.degrees(_wrap(dt - odom[2])))

    def _report(self):
        if self.published == 0:
            self.get_logger().warn(f'[{self.robot}] no matching odom / odom_drift pairs yet '
                                   f'(is ant_sandbox odom_drift running in {self.get_namespace()}?)')
            return
        d, a = self.last_error
        self.get_logger().info(f'[{self.robot}] {self.published} TFs sent; odometry error so far '
                               f'{d:.3f} m, {a:+.2f} deg')


def main(args=None):
    rclpy.init(args=args)
    node = OdomDriftTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
