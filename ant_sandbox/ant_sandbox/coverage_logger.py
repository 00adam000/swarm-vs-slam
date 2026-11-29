#coverage over time for tuning the swarm, metrics only: it reads the simulators true poses and publishes nothing, so no robot can ever use it
#
#definitions (for tuning only, Mingyuan's real logger can match or replace them):
#  covered cell: a 0.25 m floor cell inside the bounds whose centre some robots true centre has come within cover_radius (0.5 m) of
#  coverage: covered cells / all cells inside the bounds, walls and obstacles included, so 100% can never be reached
#  searched twice: a covered cell that is entered again (by the same robot or another one) after nobody was on it for revisit_gap (30 s)
#  searched twice %: searched twice cells / covered cells
import csv
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node


class CoverageLogger(Node):
    def __init__(self):
        super().__init__('coverage_logger')
        #how many robots to listen to (robot_1 to robot_N)
        self.declare_parameter('num_robots', 3)
        #the area measured, in the world frame, defaults are the full 20 x 20 m map
        self.declare_parameter('x_min', -10.0)
        self.declare_parameter('x_max', 10.0)
        self.declare_parameter('y_min', -10.0)
        self.declare_parameter('y_max', 10.0)
        self.declare_parameter('cell_size', 0.25)
        self.declare_parameter('cover_radius', 0.5)
        self.declare_parameter('revisit_gap', 30.0)
        #stop after this many simulated seconds, and where to write one row per second
        self.declare_parameter('duration', 600.0)
        self.declare_parameter('output', 'coverage.csv')

        self.x_min = self.get_parameter('x_min').value
        self.y_min = self.get_parameter('y_min').value
        self.cell = self.get_parameter('cell_size').value
        self.radius = self.get_parameter('cover_radius').value
        self.revisit_gap = self.get_parameter('revisit_gap').value
        self.duration = self.get_parameter('duration').value
        self.cols = int(round((self.get_parameter('x_max').value - self.x_min) / self.cell))
        self.rows = int(round((self.get_parameter('y_max').value - self.y_min) / self.cell))

        #per cell: the last time any robot was on it (nan = never), and whether it has been searched twice
        self.last_seen = np.full((self.rows, self.cols), np.nan)
        self.twice = np.zeros((self.rows, self.cols), dtype=bool)
        #cell offsets inside cover_radius, worked out once so each pose only touches the cells near the robot
        reach = int(math.ceil(self.radius / self.cell))
        self.offsets = [(dr, dc) for dr in range(-reach, reach + 1) for dc in range(-reach, reach + 1)
                        if math.hypot(dr * self.cell, dc * self.cell) <= self.radius]

        self.start = None
        self.next_row = 0
        self.history = []
        self.file = open(self.get_parameter('output').value, 'w', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(['t', 'coverage_pct', 'twice_pct'])
        self.done = False

        #ground truth topics only, these never go back to a robot
        for k in range(1, self.get_parameter('num_robots').value + 1):
            self.create_subscription(PoseStamped, f'/ground_truth/robot_{k}', self.on_pose, 10)
        self.create_timer(0.1, self.tick)

    #marks the cells around one robots true position, checking the revisit gap before updating last_seen
    def on_pose(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.start is None:
            self.start = now
        col = int(math.floor((msg.pose.position.x - self.x_min) / self.cell))
        row = int(math.floor((msg.pose.position.y - self.y_min) / self.cell))
        for dr, dc in self.offsets:
            r, c = row + dr, col + dc
            if 0 <= r < self.rows and 0 <= c < self.cols:
                last = self.last_seen[r, c]
                #nobody was on this cell for revisit_gap seconds, so coming back counts as a second search
                if not math.isnan(last) and now - last >= self.revisit_gap:
                    self.twice[r, c] = True
                self.last_seen[r, c] = now

    #writes one row per simulated second, and stops once duration has passed
    def tick(self):
        if self.start is None or self.done:
            return
        t = self.get_clock().now().nanoseconds * 1e-9 - self.start
        while self.next_row <= min(t, self.duration):
            covered = np.count_nonzero(~np.isnan(self.last_seen))
            coverage = 100.0 * covered / self.last_seen.size
            twice = 100.0 * np.count_nonzero(self.twice) / covered if covered else 0.0
            self.writer.writerow([self.next_row, f'{coverage:.2f}', f'{twice:.2f}'])
            self.history.append((self.next_row, coverage, twice))
            self.next_row += 1
        if t >= self.duration:
            self.file.close()
            self.done = True
            self.summary()

    #one line for the log: coverage at a few times, time to reach 25% and 50%, and searched twice at the end
    def summary(self):
        def at(sec):
            return next((c for t, c, _ in self.history if t >= sec), self.history[-1][1])

        def reach(pct):
            return next((f'{t}s' for t, c, _ in self.history if c >= pct), 'never')

        self.get_logger().info(
            f'coverage 120s {at(120):.1f}% 300s {at(300):.1f}% end {self.history[-1][1]:.1f}%, '
            f'25% at {reach(25)}, 50% at {reach(50)}, searched twice {self.history[-1][2]:.1f}%')


def main():
    rclpy.init()
    node = CoverageLogger()
    #runs until duration has passed, then exits so a tuning run knows the trial is over
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.try_shutdown()
