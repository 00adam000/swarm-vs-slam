#numpy for grid numbers, OccupancyGrid (ROS map message), QoS settings, and custom 'PheromoneDeposit' message
import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from swarm_interfaces.msg import PheromoneDeposit

#node class
class PheromoneStub(Node):
    #settings
    def __init__(self):
        super().__init__('pheromone_stub')
        #cell size
        self.declare_parameter('resolution', 0.25)
        #grid size
        self.declare_parameter('width_m', 20.0)
        self.declare_parameter('height_m', 20.0)
        #where the grids bottom left corner is on the nest frame
        self.declare_parameter('origin_x', -10.0)
        self.declare_parameter('origin_y', -10.0)
        #with these defaults the grid covers the whole 20 x 20 m map (x and y from -10 to 10 m) as 80 x 80 cells of 0.25 m
        #fraction lost per second )evaporation)
        self.declare_parameter('evaporation_rate', 0.005)
        #max for sent scale
        self.declare_parameter('saturation', 10.0)
        #how often to publish
        self.declare_parameter('publish_rate', 2.0)

        #reads the settings
        self.resolution = self.get_parameter('resolution').value
        self.origin_x = self.get_parameter('origin_x').value
        self.origin_y = self.get_parameter('origin_y').value
        self.evaporation_rate = self.get_parameter('evaporation_rate').value
        self.saturation = self.get_parameter('saturation').value
        #grid size in cells 48 columns and 48 rows
        self.cols = int(round(self.get_parameter('width_m').value / self.resolution))
        self.rows = int(round(self.get_parameter('height_m').value / self.resolution))

        #table of numbers starting at 0 for every trail type (explored, target)
        self.layers = {
            PheromoneDeposit.EXPLORED: np.zeros((self.rows, self.cols)),
            PheromoneDeposit.TARGET: np.zeros((self.rows, self.cols)),
        }

        #allows for a robot that restarts or joins after start to get current map immediately stored in TRANSIENT_LOCAL
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        #one publisher per map explored and target
        self.grid_pubs = {
            PheromoneDeposit.EXPLORED: self.create_publisher(
                OccupancyGrid, '/pheromone/explored', latched),
            PheromoneDeposit.TARGET: self.create_publisher(
                OccupancyGrid, '/pheromone/target', latched),
        }
        #listens for deposits, with 5 robots potentially depositing at once the queue is set to 50
        self.create_subscription(
            PheromoneDeposit, '/pheromone/deposit', self.on_deposit, 50)
        #no tick yet
        self.last_time = None
        #runs tick on a timer (with a publish rate of 2 this means every 0.5s
        self.create_timer(1.0 / self.get_parameter('publish_rate').value, self.tick)
        #startup message with grid size
        self.get_logger().info(
            f'Pheromone stub ready: {self.cols}x{self.rows} cells of {self.resolution} m')

    #handle deposit msg
    def on_deposit(self, msg):
        #enforces one shared frame by refecting deposits thst arent in the `nest` frame
        if msg.header.frame_id != 'nest':
            self.get_logger().warn(
                f'Ignoring deposit in frame "{msg.header.frame_id}", expected "nest"',
                throttle_duration_sec=5.0)
            return
        #picks corresponding table for trail type and rejects unknown types
        layer = self.layers.get(msg.trail_type)
        if layer is None:
            self.get_logger().warn(
                f'Ignoring unknown trail_type {msg.trail_type}', throttle_duration_sec=5.0)
            return
        #converts metres into a cell number
        col = int(np.floor((msg.x - self.origin_x) / self.resolution))
        row = int(np.floor((msg.y - self.origin_y) / self.resolution))
        #ignores deposits outside the grid
        if not (0 <= row < self.rows and 0 <= col < self.cols):
            self.get_logger().warn(
                f'Deposit at ({msg.x:.2f}, {msg.y:.2f}) is outside the grid',
                throttle_duration_sec=5.0)
            return
        #adds the scent to thatc ell
        layer[row, col] += msg.amount

    #runs on the timer
    def tick(self):
        #remembers how much time passed since last ticks
        now = self.get_clock().now()
        if self.last_time is None:
            self.last_time = now
        #stops clock from jumping backwards when simulation resets
        dt = max((now - self.last_time).nanoseconds * 1e-9, 0.0)
        self.last_time = now
        #evaporation factor with rate 0.02 scent keeps 98% every second
        decay = (1.0 - self.evaporation_rate) ** dt
        #shrinks every cell in both tables then publishes them
        for trail_type, layer in self.layers.items():
            layer *= decay
            self.grid_pubs[trail_type].publish(self.to_grid(layer, now))
    
    #packs a table into an OccupancyGrid message by mapping above metadata
    def to_grid(self, layer, now):
        msg = OccupancyGrid()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = 'nest'
        msg.info.resolution = float(self.resolution)
        msg.info.width = self.cols
        msg.info.height = self.rows
        msg.info.origin.position.x = float(self.origin_x)
        msg.info.origin.position.y = float(self.origin_y)
        msg.info.origin.orientation.w = 1.0
        #convert scent into 0-100 scale for maps use
        scaled = np.clip(layer / self.saturation * 100.0, 0.0, 100.0).astype(np.int8)
        msg.data = scaled.flatten().tolist()
        return msg

#starts node and runs it until Cnrtl C
def main():
    rclpy.init()
    node = PheromoneStub()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
