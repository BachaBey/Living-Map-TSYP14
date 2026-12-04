"""Writer exploration by frontiers (report section 7.1).

Repeatedly picks the nearest *reachable* frontier (a free map cell next to unknown space),
sends it to Nav2 as a NavigateToPose goal, and abandons goals that fail or take too long.
"Nearest" is measured along free space from the robot (breadth-first search), not in a straight
line, so a frontier behind a wall is not chosen first. When no frontier is left the exploration is
complete and the Writer drives back to the start (the PEB at the origin).
"""

import math
from collections import deque

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

FREE_MAX = 25        # occupancy values below this are free space
OCCUPIED_MIN = 65    # values from this up are obstacles


class FrontierExplorer(Node):

    def __init__(self):
        super().__init__('frontier_explorer')
        # Rough reachability only (about half the robot width); Nav2 inflation keeps the real margin
        self.clearance = self.declare_parameter('clearance', 0.15).value
        self.min_frontier_size = self.declare_parameter('min_frontier_size', 6).value  # cells
        # Closer frontiers are in the LiDAR's blind zone: driving there would reveal nothing new
        self.min_goal_distance = self.declare_parameter('min_goal_distance', 0.5).value  # m
        self.goal_timeout = self.declare_parameter('goal_timeout', 60.0).value  # s
        self.blacklist_radius = self.declare_parameter('blacklist_radius', 0.4).value  # m
        self.empty_rounds_to_finish = self.declare_parameter('empty_rounds_to_finish', 3).value
        self.return_home = self.declare_parameter('return_home', True).value
        self.reached_tolerance = self.declare_parameter('reached_tolerance', 0.6).value  # m

        self.map = None
        self.blacklist = []       # (x, y) goals already reached or that failed
        self.goal_handle = None
        self.goal_xy = None
        self.goal_start = None
        self.empty_rounds = 0
        self.finished = False

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, qos)
        self.status_pub = self.create_publisher(String, 'exploration_status', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.create_timer(2.0, self.tick)
        self.get_logger().info('Frontier explorer started, waiting for the map and Nav2')

    def on_map(self, msg):
        self.map = msg

    def say(self, text):
        self.get_logger().info(text)
        self.status_pub.publish(String(data=text))

    def robot_xy(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        except TransformException:
            return None
        return tf.transform.translation.x, tf.transform.translation.y

    def tick(self):
        if self.finished or self.map is None or not self.nav.server_is_ready():
            return
        if self.goal_handle is not None:
            elapsed = (self.get_clock().now() - self.goal_start).nanoseconds / 1e9
            if elapsed > self.goal_timeout:
                self.say(f'Goal {self.goal_xy[0]:.2f}, {self.goal_xy[1]:.2f} took too long, abandoning it')
                self.blacklist.append(self.goal_xy)
                if not isinstance(self.goal_handle, str):  # a real handle ('pending' = not answered yet)
                    self.goal_handle.cancel_goal_async()
                self.goal_handle = None
            return

        robot = self.robot_xy()
        if robot is None:
            return
        goal = self.find_frontier(robot)
        if goal is None:
            self.empty_rounds += 1
            if self.empty_rounds >= self.empty_rounds_to_finish:
                self.finish()
            return
        self.empty_rounds = 0
        self.send_goal(goal, robot)

    def find_frontier(self, robot):
        m = self.map
        w, h, res = m.info.width, m.info.height, m.info.resolution
        ox, oy = m.info.origin.position.x, m.info.origin.position.y
        data = m.data

        # Cells too close to an obstacle are not usable: grow obstacles by the clearance
        reach = max(1, math.ceil(self.clearance / res))
        blocked = bytearray(w * h)
        dist = [-1] * (w * h)
        queue = deque()
        for i, v in enumerate(data):
            if v >= OCCUPIED_MIN:
                blocked[i] = 1
                dist[i] = 0
                queue.append(i)
        while queue:
            i = queue.popleft()
            if dist[i] >= reach:
                continue
            x, y = i % w, i // w
            for nx, ny in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
                if 0 <= nx < w and 0 <= ny < h:
                    j = ny * w + nx
                    if dist[j] < 0:
                        dist[j] = dist[i] + 1
                        blocked[j] = 1
                        queue.append(j)

        rx, ry = int((robot[0] - ox) / res), int((robot[1] - oy) / res)
        if not (0 <= rx < w and 0 <= ry < h):
            return None

        # Breadth-first search over free, unblocked space from the robot: distance along the floor
        start = ry * w + rx
        steps = {start: 0}
        queue = deque([start])
        frontier = {}
        while queue:
            i = queue.popleft()
            x, y = i % w, i // w
            for nx, ny in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
                if not (0 <= nx < w and 0 <= ny < h):
                    continue
                j = ny * w + nx
                if data[j] < 0 and i != start:
                    frontier[i] = steps[i]           # free cell touching unknown space
                elif 0 <= data[j] < FREE_MAX and not blocked[j] and j not in steps:
                    steps[j] = steps[i] + 1
                    queue.append(j)

        # Group touching frontier cells; each group is reached through its nearest cell
        best = None
        seen = set()
        for cell in frontier:
            if cell in seen:
                continue
            group, stack = [], [cell]
            seen.add(cell)
            while stack:
                c = stack.pop()
                group.append(c)
                cx, cy = c % w, c // w
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        n = (cy + dy) * w + (cx + dx)
                        if n in frontier and n not in seen:
                            seen.add(n)
                            stack.append(n)
            if len(group) < self.min_frontier_size:
                continue
            nearest = min(group, key=frontier.get)
            if frontier[nearest] * res < self.min_goal_distance:
                continue
            gx = ox + (nearest % w + 0.5) * res
            gy = oy + (nearest // w + 0.5) * res
            if any(math.hypot(gx - bx, gy - by) < self.blacklist_radius for bx, by in self.blacklist):
                continue
            if best is None or frontier[nearest] < best[0]:
                best = (frontier[nearest], gx, gy, len(group))

        if best is None:
            return None
        self.say(f'Frontier of {best[3]} cells at {best[1]:.2f}, {best[2]:.2f}, '
                 f'{best[0] * res:.1f} m away along the floor')
        return best[1], best[2]

    def send_goal(self, goal, robot):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = goal
        yaw = math.atan2(goal[1] - robot[1], goal[0] - robot[0])
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.goal_xy = goal
        self.goal_start = self.get_clock().now()
        self.goal_handle = 'pending'  # blocks new goals until Nav2 answers
        future = self.nav.send_goal_async(NavigateToPose.Goal(pose=pose))
        future.add_done_callback(self.on_goal_accepted)

    def on_goal_accepted(self, future):
        handle = future.result()
        if not handle.accepted:
            self.say('Nav2 rejected the goal')
            self.blacklist.append(self.goal_xy)
            self.goal_handle = None
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self.on_goal_done)

    def on_goal_done(self, future):
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            # In a dry run Nav2 reported success while the robot had not moved: check the distance
            robot = self.robot_xy()
            dist = math.hypot(robot[0] - self.goal_xy[0], robot[1] - self.goal_xy[1]) if robot else None
            if dist is not None and dist > self.reached_tolerance:
                self.say(f'Nav2 says reached but the robot is {dist:.2f} m from the goal: abandoning it')
            else:
                self.say('Frontier reached')
            self.blacklist.append(self.goal_xy)  # if it is still a frontier, the LiDAR cannot see it
        elif status != GoalStatus.STATUS_CANCELED:
            self.say(f'Could not reach the frontier (status {status}), abandoning it')
            self.blacklist.append(self.goal_xy)
        self.goal_handle = None

    def finish(self):
        self.finished = True
        if not self.return_home:
            self.say('Exploration complete')
            return
        self.say('Exploration complete, returning to the start (PEB)')
        robot = self.robot_xy() or (0.0, 0.0)
        self.send_goal((0.0, 0.0), robot)


def main():
    rclpy.init()
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
