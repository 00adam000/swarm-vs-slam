#import math for sin/cos, random for noise, rclpy for ROS, Odometry for message type
import math
import random

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node

#node class
class OdomDrift(Node):
     #this settings are configurable from launch file  
    def __init__(self):
        super().__init__('odom_drift')
        #start pose on the nest (spawn point)
        self.declare_parameter('start_x', 0.0)
        self.declare_parameter('start_y', 0.0)
        self.declare_parameter('start_yaw', 0.0)
        #speed and turning noise
        self.declare_parameter('noise_v', 0.05)
        self.declare_parameter('noise_w', 0.05)
        #constant speed scale error noise
        self.declare_parameter('scale_v', 1.0)
        #heading drift per meter
        self.declare_parameter('heading_drift_per_m', 0.0)
        #random seed
        self.declare_parameter('seed', 0)

        #robots start at a nest with known positions
        self.x = self.get_parameter('start_x').value
        self.y = self.get_parameter('start_y').value
        self.theta = self.get_parameter('start_yaw').value
        #copy the noise settings into variables for easy later use
        self.noise_v = self.get_parameter('noise_v').value
        self.noise_w = self.get_parameter('noise_w').value
        self.scale_v = self.get_parameter('scale_v').value
        #random num generator wtih a fixed seed so that the same seed gives the exact same drift (to make runs repeatable 
        self.heading_drift_per_m = self.get_parameter('heading_drift_per_m').value
        self.rng = random.Random(self.get_parameter('seed').value)

        #build frame name from robots namespace
        robot_name = self.get_namespace().strip('/') or 'robot'
        self.child_frame = f'{robot_name}/base_link'
        #no msg received yet
        self.last_time = None

        #publishes on 'odom_drift' and listens to 'odom'
        self.pub = self.create_publisher(Odometry, 'odom_drift', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)

        #runs when a clean odometry msg is received (20 times a sec)
    def on_odom(self, msg):
        #turn message timestamp into seconds
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        #for first message 
        if self.last_time is None:
            self.last_time = t
            return
        #works out time since the last message
        dt = t - self.last_time
        self.last_time = t
        if dt <= 0.0:
            return

        #forward and turning speeds multiplied by (1 +  random error)
        v = msg.twist.twist.linear.x * self.scale_v * (1.0 + self.rng.gauss(0.0, self.noise_v))
        w = msg.twist.twist.angular.z * (1.0 + self.rng.gauss(0.0, self.noise_w))
        #to simulate wheel slip behaviour an additional small error is added to the turning speed which growths with how fast the robot is driving
        w += self.heading_drift_per_m * abs(v)
        
        #when the robot is turning, the average direction during the step is more accurate than the starting direction so we use the heading halfway through the time step
        mid_theta = self.theta + 0.5 * w * dt
        #moves the estimate forward through the heading
        self.x += v * math.cos(mid_theta) * dt
        self.y += v * math.sin(mid_theta) * dt
        #updates and wraps the heading 
        self.theta = math.atan2(math.sin(self.theta + w * dt), math.cos(self.theta + w * dt))

        #fills in the outgoing odometry message: same timestamp, frame 'nest', the robots body frame, position, heading and speeds
        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'nest'
        out.child_frame_id = self.child_frame
        out.pose.pose.position.x = self.x
        out.pose.pose.position.y = self.y
        #ROS stores heading as "quanternion" (4 nums) not as an angle, since the robot only turns flat on the floor x, and y are left at 0 and the forumalle collapses to z = sin(θ/2) and w = cos(θ/2)
        out.pose.pose.orientation.z = math.sin(self.theta / 2.0)
        out.pose.pose.orientation.w = math.cos(self.theta / 2.0)
        out.twist.twist.linear.x = v
        out.twist.twist.angular.z = w
        #sends the mesage
        self.pub.publish(out)

#main starts ROS, creates the node, keeps it running until Ctrl C and then cleans up
def main():
    rclpy.init()
    node = OdomDrift()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
