#signal lets us catch Cntrl C requests ourself
import signal
#time allows for a short pause between final stop messages
import time

#ROS for python, plus three imported msg types: Twist (speed command out), Odometry (drifted pose in), LaserScan (lidar in)
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan

#node class describing all of the robots behaviour
class AntNode(Node):
    def __init__(self):
        #the node (ant_controller) is started in namespace "robot_1"
        super().__init__('ant_controller')
        # how many times per second the robot makes a decision on what to do
        self.declare_parameter('control_rate', 10.0)    
        #max time after most recent lidar scan until robot stops, so after 0.5s the robot stops because it is blind.
        self.declare_parameter('scan_timeout', 0.5)

        #both settings are configured from a launch file without touching the code
        self.scan_timeout = self.get_parameter('scan_timeout').value
        rate = self.get_parameter('control_rate').value

        #starting state
        self.scan = None
        self.scan_time = None
        self.pose = None
        self.ready = False
        self.shutting_down = False

        #no leading "/" on the topic names making them relative to the namespace (robot_1, robot_2, etc.)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        #listen to lidar
        self.create_subscription(LaserScan, 'scan', self.on_scan, 10)
        #listens to odom_drift which is the drifted pose in the nest frame, we dont consider the bare 'odom' as this would ignore drift.
        self.create_subscription(Odometry, 'odom_drift', self.on_odom, 10)
        #a timer which calls 'on_timer' 10 times per second
        self.create_timer(1.0 / rate, self.on_timer)

    #save each new scan and the time it arrived
    def on_scan(self, msg):
        self.scan = msg
        self.scan_time = self.get_clock().now()

    #saves the latest drifted pose (position and heading angle)
    def on_odom(self, msg):
        self.pose = msg.pose.pose

    #calculates time since last scan and decides whether its still fresh
    def scan_is_fresh(self):
        age = (self.get_clock().now() - self.scan_time).nanoseconds * 1e-9
        return age <= self.scan_timeout

    #0 case
    def on_timer(self):
        if self.scan is None or self.pose is None:
            self.cmd_pub.publish(Twist())
            return
        #first log case (when first pair of inputs are received)
        if not self.ready:
            self.ready = True
            self.get_logger().info('scan and odom_drift received')

        #warning when no lidar scan is received, set to 2s cooldown so log doesnt get flooded
        if not self.scan_is_fresh():
            self.get_logger().warn('scan is stale, stopping', throttle_duration_sec=2.0)
            self.cmd_pub.publish(Twist())
            return
        #everythings fine
        self.cmd_pub.publish(self.compute_cmd())

    #for now returns an empty list (standing still) To be replaced with wandering and wall avoidance
    def compute_cmd(self):
        return Twist()

    #raises a flag when Cntrl C (kill request) arrives, flag is read by main loop which then shuts down function
    def request_shutdown(self, signum, frame):
        self.shutting_down = True

    #the final stop when robot(s) have achieved/failed the task. Three twist commands in case one gets lost
    def send_stop(self):
        for _ in range(3):
            self.cmd_pub.publish(Twist())
            time.sleep(0.05)


def main():
    #Normally Cntrl C shuts ROS down instantly, however we want the robot to come to a halt first 'SignalHandlerOptions.NO' switches off ROS native Cntrl C handling.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = AntNode()
    #point Ctrl C requests and kill requests to the custom 'request_shutdown' function.
    signal.signal(signal.SIGINT, node.request_shutdown)
    signal.signal(signal.SIGTERM, node.request_shutdown)
    #the main loop
    while rclpy.ok() and not node.shutting_down:
        #handles whatever has arrived with a wait time of 0.1s, short wait time avoids blocks
        rclpy.spin_once(node, timeout_sec=0.1)
    #loop finished, send stop, log it and clea up the node and ROS
    node.send_stop()
    node.get_logger().info('stop sent')
    node.destroy_node()
    rclpy.try_shutdown()
