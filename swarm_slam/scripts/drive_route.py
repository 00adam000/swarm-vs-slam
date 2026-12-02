#!/usr/bin/env python3
"""drive_route.py - drive one robot round a maze with Nav2 goals, in hops inside its own map.

Why hops (checked in the Nav2 Jazzy source):
  - The global costmap's StaticLayer resizes the costmap to the current SLAM map every time
    the map changes; no parameter stops this (only a rolling window would).
  - NavFn throws "Goal Coordinates of(...) was outside bounds" for any goal outside the
    costmap, before its `tolerance` is used.
So a waypoint the robot has not mapped yet cannot be a Nav2 goal. For each waypoint this
script sends the waypoint itself once it lies inside the map. Until then it sends a "hop":
the cell inside the map (at least EDGE_CLEARANCE from its edge) nearest to the waypoint
that is not a wall and is at least CLEARANCE from every wall. Driving there lets the lidar
see further, the map grows, and the next hop gets closer.

Why hops may be UNKNOWN cells, not only free ones (Task 2, Run 0): slam_toolbox (Karto)
ignores lidar beams that hit nothing within range, so with a 3.5 m lidar in a 4 m corridor
the strip straight ahead stays unknown until the robot drives into it. NavFn plans through
unknown space (allow_unknown: true), so a hop there is fine. Nav2 itself is not changed,
so the real explorer (frontier goals, always inside the map) works exactly as before.

With --save BASE it also writes the map (BASE.pgm + BASE.yaml, the same trinary format as
map_saver_cli) after every waypoint, so a VM freeze later cannot lose it (Task 2, Run 1).

Usage (Ubuntu; sim and slam_bringup running; workspace sourced):
    drive_route.py maze_1 [--robot robot_1] [--odom odom] [--timeout 600] [--save ~/slam_runs/NAME]
Prints, per waypoint: result, Nav2 goals used, sim time, map size and SLAM's map->odom
correction (with clean odometry it should stay at a few cm and under 2 degrees).
At the end: waypoints reached, total sim time and slam_toolbox's average CPU.
"""

import argparse
import math
import os
import subprocess
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

# Waypoints in the Gazebo world frame, picked from the wall boxes in swarm_sim/worlds/*.sdf:
# each is at least 1.5 m from any wall and reachable from the nest.
ROUTES = {
    # serpentine: far end of each 4 m corridor, then up through the gap to the next one
    'maze_1': [(8, -8), (8, -4), (-8, -4), (-8, 0), (8, 0), (8, 4), (-8, 4), (-8, 8), (8, 8)],
    # 3 x 3 rooms: left-bottom, left-middle, left-top, back, centre, centre-bottom,
    # right-bottom, back, right-middle, right-top (target corner). Centre-top room is sealed.
    # Task 3 tuned1: through the door centres (swarm_sim make_mazes.py: doors are 1.5 m gaps)
    'maze_2': [(-7, -6.5), (-6.25, -3), (-7, 0.5), (-5.25, 4), (-7, 7), (-5.25, 4),
               (-4, 0.75), (-0.5, 0.5), (1.75, -3), (-0.5, -6.5), (3, -7.25), (6.5, -6.5),
               (3, -7.25), (1.75, -3), (3, 2.75), (6.5, 0.5), (5.75, 4), (8, 8)],
    # pillars: lanes between the pillar rows, the two walled-off corners, then the top
    'maze_3': [(-8, -4), (0, -8), (0, 0), (8, -8), (8, 3), (-8, 4), (-8, 8), (8, 8)],
}

OCCUPIED_MIN = 65      # OccupancyGrid value >= this = wall (slam_toolbox publishes 0 / 100 / -1)
FREE_SAVE_MAX = 25     # value <= this is saved as free (map_saver_cli's default free threshold 0.25)
CLEARANCE = 0.35       # m from any wall cell (= the costmaps' inflation radius)
EDGE_CLEARANCE = 0.55  # m from the map edge: more than NavFn's 0.5 m goal tolerance, so its
                       # search around a hop never leaves the map ("worldToMap failed" errors)
EDGE_MARGIN = 0.3      # m: a waypoint this far inside the map bounds is sent directly
MIN_PROGRESS = 0.5     # m: a hop closer than this to the robot means there is no way forward
MAX_TRIES = 25         # Nav2 goals per waypoint (hops + final) before giving up
DIRECT = True          # Task 3 tuned1: send waypoints straight to Nav2 (--hops: old behaviour)
STATUS = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
          GoalStatus.STATUS_CANCELED: 'CANCELED'}


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def pick_target(info, data, gx, gy, force_hop=False):
    """Where to send the robot next for goal (gx, gy) in the map frame.

    Returns (x, y, is_hop): (gx, gy) itself if it is inside the map bounds (and force_hop is
    False); otherwise the free or unknown cell nearest to it that is CLEARANCE away from every
    wall cell and EDGE_CLEARANCE from the map edge; (None, None, True) if there is no such cell.
    """
    res, w, h = info.resolution, info.width, info.height
    ox, oy = info.origin.position.x, info.origin.position.y   # slam_toolbox maps are not rotated
    inside = (ox + EDGE_MARGIN <= gx <= ox + w * res - EDGE_MARGIN
              and oy + EDGE_MARGIN <= gy <= oy + h * res - EDGE_MARGIN)
    if (inside or DIRECT) and not force_hop:
        return gx, gy, False
    occupied = {i for i, v in enumerate(data) if v >= OCCUPIED_MIN}
    reach = int(math.ceil(CLEARANCE / res))
    edge = int(math.ceil(EDGE_CLEARANCE / res))
    disk = [(dc, dr) for dc in range(-reach, reach + 1) for dr in range(-reach, reach + 1)
            if dc * dc + dr * dr <= reach * reach]
    candidates = []
    for i, v in enumerate(data):
        col, row = i % w, i // w
        if v < OCCUPIED_MIN and edge <= col < w - edge and edge <= row < h - edge:
            cx, cy = ox + (col + 0.5) * res, oy + (row + 0.5) * res
            candidates.append(((cx - gx) ** 2 + (cy - gy) ** 2, i))
    candidates.sort()
    for _, i in candidates:
        col, row = i % w, i // w
        if all((row + dr) * w + col + dc not in occupied for dc, dr in disk):
            return ox + (col + 0.5) * res, oy + (row + 0.5) * res, True
    return None, None, True


def map_to_pgm(info, data):
    """OccupancyGrid -> binary PGM bytes, trinary like map_saver_cli: free 254, wall 0, unknown 205.
    PGM row 0 is the TOP of the map, OccupancyGrid row 0 is the BOTTOM, so rows are reversed."""
    w, h = info.width, info.height
    out = bytearray(w * h)
    k = 0
    for row in range(h - 1, -1, -1):
        start = row * w
        for v in data[start:start + w]:
            out[k] = 0 if v >= OCCUPIED_MIN else (254 if 0 <= v <= FREE_SAVE_MAX else 205)
            k += 1
    return f'P5\n{w} {h}\n255\n'.encode() + bytes(out)


def save_map(msg, base):
    """Write BASE.pgm and BASE.yaml (map_report.py reads them). Each file is written to a
    temporary name first and then renamed, so a freeze never leaves a half-written map."""
    base = os.path.expanduser(base)
    os.makedirs(os.path.dirname(base) or '.', exist_ok=True)
    info = msg.info
    with open(base + '.pgm.tmp', 'wb') as f:
        f.write(map_to_pgm(info, msg.data))
    os.replace(base + '.pgm.tmp', base + '.pgm')
    with open(base + '.yaml.tmp', 'w') as f:
        f.write(f'image: {os.path.basename(base)}.pgm\nmode: trinary\n'
                f'resolution: {info.resolution}\n'
                f'origin: [{info.origin.position.x}, {info.origin.position.y}, 0.0]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    os.replace(base + '.yaml.tmp', base + '.yaml')


class RouteDriver(Node):
    def __init__(self, robot, odom):
        super().__init__('route_driver', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.map_frame = f'{robot}/map'
        self.odom_frame = f'{robot}/{odom}'
        self.base_frame = f'{robot}/base_link'
        self.map = None
        self.map_count = 0
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, f'/{robot}/map', self.on_map, latched)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav = ActionClient(self, NavigateToPose, f'/{robot}/navigate_to_pose')

    def on_map(self, msg):
        self.map = msg
        self.map_count += 1

    def sim_now(self):
        """Simulation time in seconds (this node uses /clock)."""
        return self.get_clock().now().nanoseconds * 1e-9

    def lookup(self, target, source):
        """(x, y, yaw) of frame `source` expressed in frame `target`, or None if not available."""
        try:
            t = self.tf_buffer.lookup_transform(target, source, Time())
        except TransformException:
            return None
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    def wait_ready(self, timeout=120.0):
        """Wait for the first map, the TF chain world -> map -> base_link and the Nav2 action."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.2)
            if (self.map is not None and self.lookup(self.map_frame, 'world')
                    and self.lookup(self.map_frame, self.base_frame)):
                return self.nav.wait_for_server(timeout_sec=max(1.0, end - time.monotonic()))
        return False

    def wait_new_map(self, timeout=20.0):
        """After a hop, wait for slam_toolbox's next map (it is published every few seconds)."""
        n = self.map_count
        end = time.monotonic() + timeout
        while self.map_count == n and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.2)

    def go(self, x, y, timeout):
        """Send one NavigateToPose goal in the map frame and wait for its result."""
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.w = 1.0
        sent = self.nav.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, sent, timeout_sec=30.0)
        handle = sent.result()
        if handle is None or not handle.accepted:
            return 'REJECTED'
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result, timeout_sec=timeout)
        if not result.done():
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, cancel, timeout_sec=10.0)
            return f'TIMEOUT ({timeout:.0f} s)'
        status = result.result().status
        return STATUS.get(status, f'status {status}')

    def drive_to(self, wx, wy, timeout):
        """Reach the world-frame waypoint (wx, wy). Returns (result text, Nav2 goals sent)."""
        wm = self.lookup(self.map_frame, 'world')
        c, s = math.cos(wm[2]), math.sin(wm[2])
        gx, gy = wm[0] + c * wx - s * wy, wm[1] + s * wx + c * wy     # waypoint in the map frame
        force_hop = False
        final_fails = hop_fails = 0
        for tries in range(1, MAX_TRIES + 1):
            x, y, is_hop = pick_target(self.map.info, self.map.data, gx, gy, force_hop)
            if x is None:
                return 'GAVE UP (no cell with clearance from the walls)', tries - 1
            robot = self.lookup(self.map_frame, self.base_frame)
            if is_hop and robot and math.hypot(x - robot[0], y - robot[1]) < MIN_PROGRESS:
                return 'GAVE UP (the map does not grow towards it)', tries - 1
            status = self.go(x, y, timeout)
            if not is_hop:
                if status == 'SUCCEEDED':
                    return status, tries
                final_fails += 1
                if final_fails >= 2:
                    return f'FAILED ({status})', tries
                force_hop = True                     # get closer first, then try again
            else:
                force_hop = False
                hop_fails = 0 if status == 'SUCCEEDED' else hop_fails + 1
                if hop_fails >= 3:
                    return f'GAVE UP (3 hops in a row: {status})', tries
                self.wait_new_map()
        return 'GAVE UP (too many hops)', MAX_TRIES


def print_slam_cpu():
    """Average CPU of the (first) slam_toolbox process since it started, from ps."""
    try:
        pid = subprocess.run(['pgrep', '-f', 'async_slam_toolbox_node'],
                             capture_output=True, text=True).stdout.split()[0]
        cpu, etime = subprocess.run(['ps', '-o', '%cpu=,etime=', '-p', pid],
                                    capture_output=True, text=True).stdout.split()
        print(f'[drive_route] slam_toolbox average CPU since it started: {cpu} % (running for {etime})')
    except (IndexError, ValueError, OSError):
        print('[drive_route] slam_toolbox process not found')


def main():
    ap = argparse.ArgumentParser(description='Drive a robot round a maze with Nav2 goals, '
                                             'in hops inside its own SLAM map.')
    ap.add_argument('maze', choices=sorted(ROUTES))
    ap.add_argument('--robot', default='robot_1')
    ap.add_argument('--odom', default='odom', help='odometry frame inside the robot: odom or odom_drift')
    ap.add_argument('--timeout', type=float, default=600.0, help='wall-clock seconds per Nav2 goal')
    ap.add_argument('--save', default=None,
                    help='save the map as SAVE.pgm + SAVE.yaml after every waypoint')
    ap.add_argument('--hops', action='store_true',
                    help='old behaviour: hop inside the SLAM map when a waypoint is outside it')
    args = ap.parse_args()
    global DIRECT
    DIRECT = not args.hops

    rclpy.init()
    node = RouteDriver(args.robot, args.odom)
    try:
        print(f'[drive_route] waiting for /{args.robot}/map, TF and Nav2 ...', flush=True)
        if not node.wait_ready():
            print('[drive_route] not ready after 120 s: is slam_bringup running '
                  '("Managed nodes are active")?')
            return 1
        route = ROUTES[args.maze]
        t_start = node.sim_now()
        reached = 0
        print(f'[drive_route] {args.maze} with {args.robot}: {len(route)} waypoints, '
              f'start {time.strftime("%H:%M:%S")}, sim time {t_start:.1f} s', flush=True)
        for k, (wx, wy) in enumerate(route, 1):
            t0 = node.sim_now()
            status, goals = node.drive_to(wx, wy, args.timeout)
            reached += status == 'SUCCEEDED'
            corr = node.lookup(node.map_frame, node.odom_frame)
            corr_txt = (f'{corr[0]:+.3f} m, {corr[1]:+.3f} m, {math.degrees(corr[2]):+.2f} deg'
                        if corr else 'n/a')
            info = node.map.info
            print(f'=== waypoint {k}/{len(route)} world ({wx}, {wy}): {status} after {goals} '
                  f'Nav2 goal(s), {node.sim_now() - t0:.0f} s sim', flush=True)
            print(f'    map {info.width} x {info.height} cells | map->odom correction {corr_txt}',
                  flush=True)
            if args.save:
                save_map(node.map, args.save)
                print(f'    map saved to {args.save}.pgm / .yaml', flush=True)
        print(f'[drive_route] done {time.strftime("%H:%M:%S")}: {reached}/{len(route)} waypoints '
              f'reached, {node.sim_now() - t_start:.0f} s sim time', flush=True)
        print_slam_cpu()
    except KeyboardInterrupt:
        print('[drive_route] stopped by Ctrl+C (Nav2 may still be driving to the last goal)')
        if args.save and node.map is not None:
            save_map(node.map, args.save)
            print(f'[drive_route] map saved to {args.save}.pgm / .yaml')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
