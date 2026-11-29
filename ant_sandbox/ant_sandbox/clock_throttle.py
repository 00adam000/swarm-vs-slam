#ROS for python and the Clock message
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock


#Gazebo sends the clock once per 1ms physics step, every node on sim time then handles 1000 messages a second, which on its own can fill two CPUs with 3 to 5 robots. This node takes the raw clock and passes on one message every 10ms of sim time, so every other node only handles 100 a second
class ClockThrottle(Node):
    def __init__(self):
        super().__init__('clock_throttle')
        #minimum sim time in seconds between two clock messages that are passed on
        self.declare_parameter('period', 0.01)
        self.period = self.get_parameter('period').value
        self.last_sent = None
        self.pub = self.create_publisher(Clock, '/clock', 10)
        self.create_subscription(Clock, '/clock_raw', self.on_clock, qos_profile_sensor_data)

    #pass the message on only if at least one period of sim time has gone by, or if the clock jumped backwards after a reset
    def on_clock(self, msg):
        t = msg.clock.sec + msg.clock.nanosec * 1e-9
        if self.last_sent is not None and 0.0 <= t - self.last_sent < self.period:
            return
        self.last_sent = t
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ClockThrottle()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
