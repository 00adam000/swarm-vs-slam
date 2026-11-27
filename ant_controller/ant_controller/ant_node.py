#math for angles, random for the wandering turns
import math
import random
#signal lets us catch Cntrl C requests ourself
import signal
#time allows for a short pause between final stop messages
import time

#ROS for python, plus three imported msg types: Twist (speed command out), Odometry (drifted pose in), LaserScan (lidar in)
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
#the grid publishes with transient-local so a robot that starts late still gets the latest grid straight away
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
#shared message for laying scent on the pheromone grid
from swarm_interfaces.msg import PheromoneDeposit

#node class describing all of the robots behaviour
class AntNode(Node):
    def __init__(self):
        #the node (ant_controller) is started in namespace "robot_1"
        super().__init__('ant_controller')
        # how many times per second the robot makes a decision on what to do
        self.declare_parameter('control_rate', 10.0)    
        #max time after most recent lidar scan until robot stops, so after 0.5s the robot stops because it is blind.
        self.declare_parameter('scan_timeout', 0.5)
        #team speed limits: 0.2 m/s forward and 1.0 rad/s turning
        self.declare_parameter('max_linear', 0.2)
        self.declare_parameter('max_angular', 1.0)
        #lidar slices in radians: front is +-0.52 (30 degrees), the sides reach out to +-1.57 (90 degrees)
        self.declare_parameter('front_angle', 0.52)
        self.declare_parameter('side_angle', 1.57)
        #distances in metres: stop and turn when a wall ahead is closer than turn_dist, keep turning until it is further than clear_dist, drive slower inside slow_dist
        self.declare_parameter('turn_dist', 0.5)
        self.declare_parameter('clear_dist', 0.65)
        self.declare_parameter('slow_dist', 1.0)
        #start steering away from a side wall closer than side_dist, side_gain sets how hard
        self.declare_parameter('side_dist', 0.45)
        self.declare_parameter('side_gain', 3.0)
        #safety distance around the body, the wheel edge is 0.18m from the lidar so anything closer than 0.25m is nearly touching
        self.declare_parameter('min_clearance', 0.25)
        #wandering: a random turn of up to 0.4 rad/s that is kept for 2 to 5 seconds
        self.declare_parameter('wander_turn', 0.4)
        self.declare_parameter('wander_min_time', 2.0)
        self.declare_parameter('wander_max_time', 5.0)
        #random seed so a run can be repeated, each robot gets its own
        self.declare_parameter('seed', 0)
        #explored scent: drop one deposit every 0.25m travelled (one grid cell), 1.0 units each
        self.declare_parameter('deposit_spacing', 0.25)
        self.declare_parameter('deposit_amount', 1.0)
        #smell the grid at two points 0.75m away, 45 degrees (0.79 rad) to the left and right, and turn away from the stronger side
        self.declare_parameter('scent_probe_dist', 0.75)
        self.declare_parameter('scent_probe_angle', 0.79)
        #how hard to turn in rad/s for a full (100) scent difference between left and right
        self.declare_parameter('scent_gain', 4.0)

        #both settings are configured from a launch file without touching the code
        self.scan_timeout = self.get_parameter('scan_timeout').value
        rate = self.get_parameter('control_rate').value
        #min() caps the speeds at the team limits even if a launch file asks for more
        self.max_linear = min(self.get_parameter('max_linear').value, 0.2)
        self.max_angular = min(self.get_parameter('max_angular').value, 1.0)
        self.front_angle = self.get_parameter('front_angle').value
        self.side_angle = self.get_parameter('side_angle').value
        self.turn_dist = self.get_parameter('turn_dist').value
        self.clear_dist = self.get_parameter('clear_dist').value
        self.slow_dist = self.get_parameter('slow_dist').value
        self.side_dist = self.get_parameter('side_dist').value
        self.min_clearance = self.get_parameter('min_clearance').value
        self.side_gain = self.get_parameter('side_gain').value
        self.wander_turn = self.get_parameter('wander_turn').value
        self.wander_min_time = self.get_parameter('wander_min_time').value
        self.wander_max_time = self.get_parameter('wander_max_time').value
        self.rng = random.Random(self.get_parameter('seed').value)
        self.deposit_spacing = self.get_parameter('deposit_spacing').value
        self.deposit_amount = self.get_parameter('deposit_amount').value
        self.scent_probe_dist = self.get_parameter('scent_probe_dist').value
        self.scent_probe_angle = self.get_parameter('scent_probe_angle').value
        self.scent_gain = self.get_parameter('scent_gain').value
        #robot id for deposits comes from the namespace, so robot_3 signs its deposits as robot_3
        self.robot_id = self.get_namespace().strip('/') or 'robot'

        #starting state
        self.scan = None
        self.scan_time = None
        self.pose = None
        self.ready = False
        self.shutting_down = False
        #turn_dir is +1 (left) or -1 (right) while turning on the spot and 0 when driving, wander_w is the current random turn and wander_until is when to pick a new one
        self.turn_dir = 0.0
        self.wander_w = 0.0
        self.wander_until = None
        #no grid received yet, and where the last deposit was dropped
        self.explored = None
        self.last_deposit = None

        #no leading "/" on the topic names making them relative to the namespace (robot_1, robot_2, etc.)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        #listen to lidar
        self.create_subscription(LaserScan, 'scan', self.on_scan, 10)
        #listens to odom_drift which is the drifted pose in the nest frame, we dont consider the bare 'odom' as this would ignore drift.
        self.create_subscription(Odometry, 'odom_drift', self.on_odom, 10)
        #one shared grid for every robot so these topics have a leading "/" and are not inside the namespace
        self.deposit_pub = self.create_publisher(PheromoneDeposit, '/pheromone/deposit', 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/pheromone/explored', self.on_explored, latched)
        #a timer which calls 'on_timer' 10 times per second
        self.create_timer(1.0 / rate, self.on_timer)

    #save each new scan and the time it arrived
    def on_scan(self, msg):
        self.scan = msg
        self.scan_time = self.get_clock().now()

    #saves the latest drifted pose (position and heading angle)
    def on_odom(self, msg):
        self.pose = msg.pose.pose
        self.maybe_deposit()

    #saves the latest explored scent grid
    def on_explored(self, msg):
        self.explored = msg

    #heading angle from the quaternion, the robot only turns flat on the floor so this is the yaw
    def pose_yaw(self):
        q = self.pose.orientation
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    #drops explored scent each time the robot has moved deposit_spacing since the last drop
    def maybe_deposit(self):
        x = self.pose.position.x
        y = self.pose.position.y
        if self.last_deposit is not None:
            if math.hypot(x - self.last_deposit[0], y - self.last_deposit[1]) < self.deposit_spacing:
                return
        self.last_deposit = (x, y)
        msg = PheromoneDeposit()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'nest'
        msg.robot_id = self.robot_id
        msg.trail_type = PheromoneDeposit.EXPLORED
        #the drifted pose, never ground truth, so drift moves where the scent is laid
        msg.x = x
        msg.y = y
        msg.amount = float(self.deposit_amount)
        self.deposit_pub.publish(msg)

    #reads the explored scent (0 to 100) at a point in the nest frame, averaged over the 3x3 cells around it
    def scent_at(self, x, y):
        grid = self.explored
        res = grid.info.resolution
        width = grid.info.width
        height = grid.info.height
        #metres to cell number, the same sum the grid uses when it stores a deposit
        col = int(math.floor((x - grid.info.origin.position.x) / res))
        row = int(math.floor((y - grid.info.origin.position.y) / res))
        total = 0.0
        count = 0
        for r in range(row - 1, row + 2):
            for c in range(col - 1, col + 2):
                #cells outside the grid count as unexplored
                if 0 <= r < height and 0 <= c < width:
                    total += max(grid.data[r * width + c], 0)
                count += 1
        return total / count

    #returns a turn rate that steers towards less explored scent, 0 until the first grid arrives
    def scent_turn_rate(self):
        if self.explored is None:
            return 0.0
        #probe points are placed from the drifted pose, so drift also moves where the scent is read
        x = self.pose.position.x
        y = self.pose.position.y
        yaw = self.pose_yaw()
        left = self.scent_at(x + self.scent_probe_dist * math.cos(yaw + self.scent_probe_angle),
                             y + self.scent_probe_dist * math.sin(yaw + self.scent_probe_angle))
        right = self.scent_at(x + self.scent_probe_dist * math.cos(yaw - self.scent_probe_angle),
                              y + self.scent_probe_dist * math.sin(yaw - self.scent_probe_angle))
        #more scent on the left gives a right (negative) turn, divided by 100 so a full difference turns at scent_gain
        return -self.scent_gain * (left - right) / 100.0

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

    #finds the closest lidar reading in the front slice, the left slice and the right slice, plus the closest of all three
    def sector_mins(self):
        scan = self.scan
        front = left = right = scan.range_max
        for i, r in enumerate(scan.ranges):
            #skip readings that are inf (nothing in range) or closer than the lidar can measure
            if not math.isfinite(r) or r < scan.range_min:
                continue
            angle = scan.angle_min + i * scan.angle_increment
            #wraps the angle into -pi..pi so positive is always left and negative is always right
            angle = math.atan2(math.sin(angle), math.cos(angle))
            if abs(angle) <= self.front_angle:
                front = min(front, r)
            elif abs(angle) <= self.side_angle:
                if angle > 0.0:
                    left = min(left, r)
                else:
                    right = min(right, r)
        return front, left, right, min(front, left, right)

    #picks a small random turn and keeps it for a few seconds so the robot wanders in smooth curves and doesnt twitch
    def wander_turn_rate(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        #pick a new turn when the old one has run out, the last check also re-picks if the simulation clock jumps backwards
        if self.wander_until is None or now >= self.wander_until or now < self.wander_until - self.wander_max_time:
            self.wander_w = self.rng.uniform(-self.wander_turn, self.wander_turn)
            self.wander_until = now + self.rng.uniform(self.wander_min_time, self.wander_max_time)
        return self.wander_w

    #turns the three lidar distances into one speed command, it only uses the robots own lidar and never ground truth
    def compute_cmd(self):
        front, left, right, nearest = self.sector_mins()
        cmd = Twist()

        #blocked means a wall ahead is closer than turn_dist, or anything in the front half of the robot is closer than min_clearance
        blocked = front < self.turn_dist or nearest < self.min_clearance
        #once turning, keep turning until the front is clear by the larger clear_dist, this stops the robot flipping between turn and drive at the edge
        if self.turn_dir != 0.0 and front < self.clear_dist:
            blocked = True
        if blocked:
            #choose the direction once (towards the side with more room) and keep it, then turn on the spot with no forward speed
            if self.turn_dir == 0.0:
                self.turn_dir = 1.0 if left >= right else -1.0
            cmd.angular.z = self.turn_dir * self.max_angular
            return cmd
        self.turn_dir = 0.0

        #forward speed shrinks as the wall ahead gets closer: full speed beyond slow_dist, never below 30% of the max
        speed_scale = (front - self.turn_dist) / (self.slow_dist - self.turn_dist)
        cmd.linear.x = self.max_linear * max(0.3, min(1.0, speed_scale))

        turn = self.wander_turn_rate()
        #add the pull away from explored floor, the side push and the clamp below still keep the robot off walls
        turn += self.scent_turn_rate()
        #side push: the further a wall is inside side_dist the harder the robot steers away, a left wall gives a right (negative) turn and a right wall a left (positive) turn
        if left < self.side_dist:
            turn -= self.side_gain * (self.side_dist - left)
        if right < self.side_dist:
            turn += self.side_gain * (self.side_dist - right)
        #clamp so the turn rate never goes over the limit
        cmd.angular.z = max(-self.max_angular, min(self.max_angular, turn))
        return cmd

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
