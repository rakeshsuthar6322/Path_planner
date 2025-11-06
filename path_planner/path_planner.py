import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path, OccupancyGrid, Odometry
import numpy as np
import heapq
import math
import scipy.ndimage
import time

def interpolate_path_points(points, interp_dist=0.03):
    if len(points) < 2:
        return points
    interp_points = []
    for i in range(len(points) - 1):
        p0 = points[i]
        p1 = points[i+1]
        dx = p1[0] - p0[0]
        dy = p1[1] - p0[1]
        dist = math.hypot(dx, dy)
        n_steps = max(1, int(dist / interp_dist))
        for j in range(n_steps):
            ratio = j / n_steps
            x = p0[0] + dx * ratio
            y = p0[1] + dy * ratio
            interp_points.append((x, y))
    interp_points.append(points[-1])
    return interp_points

def normalize_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle

def smooth_path(path, weight_data=0.1, weight_smooth=0.9, tolerance=0.0000005):
    # More aggressive smoothing: lower data, higher smooth
    if len(path) < 3:
        return path
    smoothed = [list(p) for p in path]
    change = tolerance
    while change >= tolerance:
        change = 0.0
        for i in range(1, len(path) - 1):
            for dim in range(2):  # x, y only
                aux = smoothed[i][dim]
                smoothed[i][dim] += weight_data * (path[i][dim] - smoothed[i][dim]) + \
                    weight_smooth * (smoothed[i-1][dim] + smoothed[i+1][dim] - 2.0 * smoothed[i][dim])
                change += abs(aux - smoothed[i][dim])
    # Preserve yaw: recalculate using neighboring points
    result = []
    for i in range(len(smoothed)):
        x, y = smoothed[i][0], smoothed[i][1]
        if i < len(smoothed) - 1:
            dx = smoothed[i+1][0] - x
            dy = smoothed[i+1][1] - y
            yaw = math.atan2(dy, dx)
        else:
            dx = x - smoothed[i-1][0]
            dy = y - smoothed[i-1][1]
            yaw = math.atan2(dy, dx)
        result.append((x, y, yaw))
    return result

class HybridAStarNode:
    def __init__(self, grid, costmap, start, goal, start_yaw, goal_yaw, wheelbase, max_steer_deg, map_resolution, map_origin):
        self.grid = grid
        self.costmap = costmap
        self.h, self.w = grid.shape
        self.start = start
        self.goal = goal
        self.start_yaw = start_yaw
        self.goal_yaw = goal_yaw
        self.wheelbase = wheelbase
        self.max_steer_rad = math.radians(max_steer_deg)
        self.step_size = 0.1  # meters per step
        self.angle_resolution = math.radians(5)  # discretize heading
        self.xy_resolution = 0.1  # meters for grid discretization
        self.map_resolution = map_resolution
        self.map_origin = map_origin

        # Stronger penalties for center following and smoothness
        self.turning_penalty_weight = 1.5
        self.costmap_weight = 15.0  # << Increased from 5.0 to 15.0

    def plan(self):
        Node = tuple  # (cost, x, y, yaw, parent_x, parent_y, parent_yaw)
        open_set = []
        closed = dict()
        sx = self.map_origin[0] + self.start[0] * self.map_resolution
        sy = self.map_origin[1] + self.start[1] * self.map_resolution
        gx = self.map_origin[0] + self.goal[0] * self.map_resolution
        gy = self.map_origin[1] + self.goal[1] * self.map_resolution
        start_node = (0.0, sx, sy, self.start_yaw, None, None, None)
        heapq.heappush(open_set, start_node)
        closed_key = self._node_key(sx, sy, self.start_yaw)
        closed[closed_key] = start_node

        steer_set = np.linspace(-self.max_steer_rad, self.max_steer_rad, 9)

        max_iter = 50000
        for i in range(max_iter):
            if not open_set:
                break
            cost, x, y, yaw, px, py, pyaw = heapq.heappop(open_set)
            if np.hypot(x - gx, y - gy) < self.step_size:
                node = (cost, x, y, yaw, px, py, pyaw)
                return self._reconstruct_path(closed, node)
            for steer in steer_set:
                x_new, y_new, yaw_new = self._simulate_motion(x, y, yaw, steer, self.step_size)
                xg = int(round((x_new - self.map_origin[0]) / self.map_resolution))
                yg = int(round((y_new - self.map_origin[1]) / self.map_resolution))
                if not (0 <= xg < self.w and 0 <= yg < self.h):
                    continue
                if self.grid[yg, xg] != 0:
                    continue
                if not self._is_motion_valid(x, y, x_new, y_new):
                    continue
                node_key = self._node_key(x_new, y_new, yaw_new)
                if node_key in closed:
                    continue

                # Penalties for turning and side deviation (centerline)
                turning_penalty = self.turning_penalty_weight * abs(steer)
                costmap_penalty = self.costmap_weight * self.costmap[yg, xg]
                g_cost = cost + self.step_size + turning_penalty + costmap_penalty

                h_cost = self._heuristic(x_new, y_new, gx, gy)
                total_cost = g_cost + h_cost
                heapq.heappush(open_set, (total_cost, x_new, y_new, yaw_new, x, y, yaw))
                closed[node_key] = (total_cost, x_new, y_new, yaw_new, x, y, yaw)
        return None

    def _node_key(self, x, y, yaw):
        xi = int(round((x - self.map_origin[0]) / self.xy_resolution))
        yi = int(round((y - self.map_origin[1]) / self.xy_resolution))
        ya = int(round(normalize_angle(yaw) / self.angle_resolution))
        return (xi, yi, ya)

    def _simulate_motion(self, x, y, yaw, steer, distance):
        if abs(steer) < 1e-4:
            x_new = x + distance * math.cos(yaw)
            y_new = y + distance * math.sin(yaw)
            yaw_new = yaw
        else:
            turning_radius = self.wheelbase / math.tan(steer)
            delta_yaw = distance / turning_radius
            x_new = x + turning_radius * (math.sin(yaw + delta_yaw) - math.sin(yaw))
            y_new = y - turning_radius * (math.cos(yaw + delta_yaw) - math.cos(yaw))
            yaw_new = normalize_angle(yaw + delta_yaw)
        return x_new, y_new, yaw_new

    def _is_motion_valid(self, x0, y0, x1, y1):
        steps = int(max(abs(x1 - x0), abs(y1 - y0)) / self.xy_resolution)
        if steps < 2:
            return True
        for i in range(1, steps + 1):
            xi = int(round((x0 + (x1 - x0) * i / steps - self.map_origin[0]) / self.map_resolution))
            yi = int(round((y0 + (y1 - y0) * i / steps - self.map_origin[1]) / self.map_resolution))
            if not (0 <= xi < self.w and 0 <= yi < self.h):
                return False
            if self.grid[yi, xi] != 0:
                return False
        return True

    def _heuristic(self, x, y, gx, gy):
        return np.hypot(x - gx, y - gy)

    def _reconstruct_path(self, closed, node):
        path = []
        while node is not None:
            _, x, y, yaw, px, py, pyaw = node
            path.append((x, y, yaw))
            if px is None:
                break
            node_key = self._node_key(px, py, pyaw)
            node = closed.get(node_key, None)
        path.reverse()
        return path

class AStarPlanner(Node):
    def __init__(self):
        super().__init__('Hybrid_Astar_Path_planner')
        self.map_data = None
        self.map_resolution = None
        self.map_origin = None
        self.start_pose = None
        self.goals_raw = []
        self.completed_goals = set()
        self.current_plan = []
        self.active_path = None
        self.costmap = None
        self.odom_offset_x = 0.25
        self.max_steering_angle_deg = 30.0
        self.wheelbase = 0.50
        self.path_planned = False
        self.last_plan_time = 0.0
        self.plan_interval = 2.0
        self.min_replan_dist = 0.5
        self.last_start_pose = None

        self.create_subscription(OccupancyGrid, '/map', self.map_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(PoseStamped, '/student_destination_enu', self.goal_callback, 10)
        self.create_subscription(PoseStamped, '/student_reached', self.student_reached_callback, 10)
        self.path_pub = self.create_publisher(Path, '/path_data', 10)
        self.create_timer(0.1, self._continuous_path_publish_cb)

    def map_callback(self, msg):
        self.get_logger().info(f"Received map message: {msg.info.width}x{msg.info.height}")
        self.map_resolution = msg.info.resolution
        self.map_origin = (msg.info.origin.position.x, msg.info.origin.position.y)
        w, h = msg.info.width, msg.info.height
        raw_map = np.array(msg.data, dtype=np.int16).reshape((h, w))
        inflation_radius = 14  # << Doubled from 7 to 14 for stronger inflation
        obstacle_mask = (raw_map >= 50) | (raw_map == -1)
        inflated_map = raw_map.copy()
        for dx in range(-inflation_radius, inflation_radius + 1):
            for dy in range(-inflation_radius, inflation_radius + 1):
                shifted = np.roll(np.roll(obstacle_mask, dx, axis=1), dy, axis=0)
                inflated_map[shifted] = 100
        edge_buffer = 14  # << Increased edge buffer
        # Strictly block map edges so the path stays centered
        inflated_map[:edge_buffer, :] = 100
        inflated_map[-edge_buffer:, :] = 100
        inflated_map[:, :edge_buffer] = 100
        inflated_map[:, -edge_buffer:] = 100

        self.map_data = inflated_map
        free_mask = (inflated_map == 0)
        dist_map = scipy.ndimage.distance_transform_edt(free_mask)
        max_dist = dist_map[free_mask].max() if np.any(free_mask) else 1.0
        costmap = np.ones_like(dist_map, dtype=float)
        costmap[free_mask] = (1.0 - (dist_map[free_mask] / (max_dist + 1e-6))) ** 2
        costmap[:edge_buffer, :] = 10.0
        costmap[-edge_buffer:, :] = 10.0
        costmap[:, :edge_buffer] = 10.0
        costmap[:, -edge_buffer:] = 10.0
        self.costmap = costmap
        self.active_path = None
        self.path_planned = False
        self._update_plan()
        self.try_plan(force=True)

    def odom_callback(self, msg):
        pose_stamped = PoseStamped()
        pose_stamped.header = msg.header
        pose_stamped.pose = msg.pose.pose
        yaw = self.get_yaw_from_quaternion(pose_stamped.pose.orientation)
        pose_stamped.pose.position.x += self.odom_offset_x * math.cos(yaw)
        pose_stamped.pose.position.y += self.odom_offset_x * math.sin(yaw)
        self.get_logger().info(f"Received center-corrected start pose from odom: {pose_stamped.pose.position.x}, {pose_stamped.pose.position.y}")
        self.start_pose = pose_stamped
        self.replan_if_needed()

    def goal_callback(self, msg):
        self.get_logger().info(f"Received student destination: {msg.pose.position.x}, {msg.pose.position.y}")
        frame_id = msg.header.frame_id
        x, y = msg.pose.position.x, msg.pose.position.y
        yaw = self.get_yaw_from_quaternion(msg.pose.orientation)
        for fid, (gx, gy, _) in self.goals_raw:
            if fid == frame_id and np.isclose(gx, x, atol=0.01) and np.isclose(gy, y, atol=0.01):
                self.get_logger().info(f"Duplicate goal '{frame_id}' ignored.")
                return
        if "School Destination" in frame_id:
            self.goals_raw = [g for g in self.goals_raw if "School Destination" not in g[0]]
            self.get_logger().info("Previous 'School Destination' removed.")
        self.goals_raw.append((frame_id, (x, y, yaw)))
        self._update_plan()
        self.try_plan(force=True)

    def student_reached_callback(self, msg):
        self.get_logger().info(f"[DEBUG] /student_reached received.")
        if self.current_plan:
            frame_id, pose = self.current_plan[0]
            self.completed_goals.add((frame_id, pose[0], pose[1]))
            self.get_logger().info(f"Student reached! Marking goal '{frame_id}' at ({pose[0]}, {pose[1]}) as completed and will not revisit.")
        self.active_path = None
        self.path_planned = False
        self._update_plan()
        self.try_plan(force=True)

    def _update_plan(self):
        pickups = []
        school = None
        for frame_id, pose_tuple in self.goals_raw:
            if (frame_id, pose_tuple[0], pose_tuple[1]) in self.completed_goals:
                continue
            if "School Destination" in frame_id:
                school = (frame_id, pose_tuple)
            elif "Pickup" in frame_id:
                pickups.append((frame_id, pose_tuple))
        pickup_order = ["pickup_1", "pickup_2", "pickup_3"]
        ordered_pickups = []
        for pid in pickup_order:
            for goal in pickups:
                norm_fid = goal[0].lower().replace(" ", "_")
                if pid == norm_fid:
                    ordered_pickups.append(goal)
        if school:
            ordered_pickups.append(school)
        self.current_plan = ordered_pickups
        self.get_logger().info("Goals sorted and sequence established (uncompleted only):")
        for i, goal in enumerate(self.current_plan):
            status = "<-- Current Target" if i == 0 else ""
            self.get_logger().info(f"  {i+1}: '{goal[0]}' at ({goal[1][0]:.2f}, {goal[1][1]:.2f}) {status}")

    def pose_to_grid(self, pose):
        x = int(round((pose.position.x - self.map_origin[0]) / self.map_resolution))
        y = int(round((pose.position.y - self.map_origin[1]) / self.map_resolution))
        return x, y

    def replan_if_needed(self):
        if self.start_pose is None or self.active_path is None or self.last_start_pose is None:
            self.try_plan(force=True)
            self.last_start_pose = self.start_pose
            return
        now = time.time()
        last_x = self.last_start_pose.pose.position.x
        last_y = self.last_start_pose.pose.position.y
        cur_x = self.start_pose.pose.position.x
        cur_y = self.start_pose.pose.position.y
        dist = math.hypot(cur_x - last_x, cur_y - last_y)
        if (now - self.last_plan_time > self.plan_interval and dist > self.min_replan_dist):
            self.try_plan(force=True)
            self.last_start_pose = self.start_pose

    def try_plan(self, force=False):
        self.get_logger().info(
            f"[DEBUG] try_plan called. map_data: {self.map_data is not None}, "
            f"costmap: {self.costmap is not None}, "
            f"start_pose: {self.start_pose is not None}, "
            f"current_plan: {len(self.current_plan)}"
        )
        if (
            self.map_data is None or self.start_pose is None or
            not self.current_plan or self.costmap is None
        ):
            self.get_logger().info("Waiting for map, start, and at least one goal...")
            return
        if not force and self.path_planned:
            return
        current_goal = self.current_plan[0]
        frame_id, pose = current_goal
        gx, gy, gyaw = pose
        if (frame_id, gx, gy) in self.completed_goals:
            self.get_logger().info(f"Current target '{frame_id}' already completed. No path will be planned.")
            self.active_path = None
            self.path_planned = False
            return
        start = self.pose_to_grid(self.start_pose.pose)
        goal = (
            int(round((gx - self.map_origin[0]) / self.map_resolution)),
            int(round((gy - self.map_origin[1]) / self.map_resolution))
        )
        self.get_logger().info(f"[DEBUG] Start grid: {start}, Goal grid: {goal}, Map shape: {self.map_data.shape}")
        self.get_logger().info(f"Start value: {self.map_data[start[1], start[0]]}, Goal value: {self.map_data[goal[1], goal[0]]}")
        if not (0 <= start[0] < self.map_data.shape[1] and 0 <= start[1] < self.map_data.shape[0]):
            self.get_logger().warn("[ERROR] Start is outside the map!")
            return
        if not (0 <= goal[0] < self.map_data.shape[1] and 0 <= goal[1] < self.map_data.shape[0]):
            self.get_logger().warn("[ERROR] Goal is outside the map!")
            return
        if self.map_data[start[1], start[0]] != 0:
            self.get_logger().warn(f"[ERROR] Start {start} is in an obstacle or unknown! Value: {self.map_data[start[1], start[0]]}")
            return
        if self.map_data[goal[1], goal[0]] != 0:
            self.get_logger().warn(f"[ERROR] Goal {goal} is in an obstacle or unknown! Value: {self.map_data[goal[1], goal[0]]}")
            return
        self.get_logger().info(f"Planning from {start} to {goal}")
        start_yaw = self.get_yaw_from_quaternion(self.start_pose.pose.orientation)
        goal_yaw = gyaw
        planner = HybridAStarNode(
            grid=self.map_data,
            costmap=self.costmap,
            start=start,
            goal=goal,
            start_yaw=start_yaw,
            goal_yaw=goal_yaw,
            wheelbase=self.wheelbase,
            max_steer_deg=self.max_steering_angle_deg,
            map_resolution=self.map_resolution,
            map_origin=self.map_origin
        )
        path = planner.plan()
        if path is not None:
            world_points = [(x, y, yaw) for x, y, yaw in path]
            interp_points = interpolate_path_points([(x, y) for x, y, _ in world_points], interp_dist=0.03)
            # Smoothing for centerline and smooth path (more aggressive)
            smooth_points = smooth_path([(x, y, 0.0) for x, y in interp_points], weight_data=0.1, weight_smooth=0.9)
            # Ensure final orientation matches goal
            if smooth_points:
                smooth_points[-1] = (smooth_points[-1][0], smooth_points[-1][1], goal_yaw)
            self.active_path = smooth_points
            self.path_planned = True
            self.last_plan_time = time.time()
            self.get_logger().info(f"Published hybrid A* path with {len(smooth_points)} waypoints (continuous).")
            self.get_logger().info(f"First 5 points: {[(x, y) for x, y, _ in smooth_points[:5]]}")
        else:
            self.active_path = None
            self.path_planned = False
            self.get_logger().warn("No path found by Hybrid A*! Check map, start, and goal positions.")

    def _continuous_path_publish_cb(self):
        if self.active_path:
            path_msg = Path()
            path_msg.header.frame_id = "map"
            path_msg.header.stamp = self.get_clock().now().to_msg()
            for x, y, yaw in self.active_path:
                pose = PoseStamped()
                pose.header.frame_id = "map"
                pose.pose.position.x = x
                pose.pose.position.y = y
                # Use the planned yaw for orientation
                pose.pose.orientation.x = 0.0
                pose.pose.orientation.y = 0.0
                pose.pose.orientation.z = math.sin(yaw/2)
                pose.pose.orientation.w = math.cos(yaw/2)
                path_msg.poses.append(pose)
            self.path_pub.publish(path_msg)

    def get_yaw_from_quaternion(self, q):
        qx = q.x
        qy = q.y
        qz = q.z
        qw = q.w
        siny_cosp = 2 * (qw * qz + qx * qy)
        cosy_cosp = 1 - 2 * (qy * qy + qz * qz)
        return math.atan2(siny_cosp, cosy_cosp)

def main(args=None):
    rclpy.init(args=args)
    node = AStarPlanner()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()