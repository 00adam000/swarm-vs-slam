#math for distances and angles, Bool for the detected flag, PoseStamped for the simulators pose, LaserScan for the robots lidar
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool


#stand-in target sensor for one robot until the real one lands, it plays the part of the simulator so it may use the simulators pose, the robot only ever sees the true/false answer
class TargetStub(Node):
    def __init__(self):
        super().__init__('target_stub')
        #where the target stands in the world and how wide it is (radius in metres)
        self.declare_parameter('target_x', -3.5)
        self.declare_parameter('target_y', 3.5)
        self.declare_parameter('target_radius', 0.15)
        #the sensor only sees the target up to 1.5m away, measured to the targets surface
        self.declare_parameter('detect_range', 1.5)
        #the lidar sits 8cm in front of the robots centre
        self.declare_parameter('lidar_offset', 0.08)
        self.declare_parameter('publish_rate', 10.0)

        self.target_x = self.get_parameter('target_x').value
        self.target_y = self.get_parameter('target_y').value
        self.target_radius = self.get_parameter('target_radius').value
        self.detect_range = self.get_parameter('detect_range').value
        self.lidar_offset = self.get_parameter('lidar_offset').value

        self.pose = None
        self.scan = None
        robot_name = self.get_namespace().strip('/') or 'robot'
        #the simulators pose of this robot, kept under /ground_truth so it is never mixed up with the robots own topics
        self.create_subscription(PoseStamped, f'/ground_truth/{robot_name}', self.on_pose, 10)
        #the robots own lidar, used for the line of sight check
        self.create_subscription(LaserScan, 'scan', self.on_scan, 10)
        self.pub = self.create_publisher(Bool, 'target_detected', 10)
        self.create_timer(1.0 / self.get_parameter('publish_rate').value, self.tick)

    def on_pose(self, msg):
        self.pose = msg.pose

    def on_scan(self, msg):
        self.scan = msg

    #true when the target is within range and the lidar ray pointing at it is not stopped short by a wall
    def detected(self):
        q = self.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        lidar_x = self.pose.position.x + self.lidar_offset * math.cos(yaw)
        lidar_y = self.pose.position.y + self.lidar_offset * math.sin(yaw)
        dx = self.target_x - lidar_x
        dy = self.target_y - lidar_y
        surface_dist = math.hypot(dx, dy) - self.target_radius
        if surface_dist > self.detect_range:
            return False
        #direction of the target as seen from the robot, then the lidar ray that points that way
        bearing = math.atan2(dy, dx) - yaw
        scan = self.scan
        n = len(scan.ranges)
        centre = int(round((math.atan2(math.sin(bearing), math.cos(bearing)) - scan.angle_min) / scan.angle_increment))
        #line of sight: if any of the three rays around that direction reaches the target (10cm slack for noise), nothing is in the way
        for i in (centre - 1, centre, centre + 1):
            r = scan.ranges[i % n]
            if not math.isfinite(r) or r >= surface_dist - 0.1:
                return True
        return False

    def tick(self):
        if self.pose is None or self.scan is None:
            return
        self.pub.publish(Bool(data=self.detected()))


def main():
    rclpy.init()
    node = TargetStub()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
