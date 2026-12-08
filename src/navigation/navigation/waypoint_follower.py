#!/usr/bin/env python3
import math
import subprocess
import time
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.parameter import Parameter
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32MultiArray
from tf2_ros import Buffer, TransformListener
from nav2_simple_commander.robot_navigator import BasicNavigator

FEET_TO_METERS = 0.3048
CURB_BUFFER_M = 0.85       # Keeps external tires (+/-0.365m) ~48.5cm inside sensed drop-off
HALF_ROBOT_W = 0.42
LOOKAHEAD_M = 2.0
OBSTACLE_CHECK_M = 2.6
BREADCRUMB_STEP_M = 0.30


def prompt_distance_meters() -> float:
    while True:
        try:
            raw = input("\nEnter sidewalk distance to clear in feet (e.g., 25): ").strip()
            feet = float(raw)
            if feet <= 1.0:
                print("Please enter a distance greater than 1 foot.")
                continue
            meters = feet * FEET_TO_METERS
            print(f"Configured mission distance: {feet:.1f} ft ({meters:.2f} m)")
            return meters
        except ValueError:
            print("Invalid number. Please enter a numeric value in feet (e.g., 20 or 30).")


def yaw_from_quat(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class AdaptiveSidewalkMission(Node):
    def __init__(self, target_dist_m: float):
        super().__init__(
            'adaptive_sidewalk_mission',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)]
        )
        self.target_dist_m = target_dist_m
        self.auger_pub = self.create_publisher(Bool, '/hardware/auger_enable', 10)
        self.path_pub = self.create_publisher(Path, '/recorded_plowed_path', 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(Float32MultiArray, '/perception/sidewalk_edges', self.edges_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)

        self.rx = 0.0
        self.ry = 0.0
        self.ryaw = 0.0
        self.prev_x = None
        self.prev_y = None
        self.pass_dist = 0.0

        self.plowed_path = []

        # SLAM map frame starts at (0, 0) where SnowBot spawns on the left lane (y_world = +0.65m)
        self.left_curb_map_y = 0.85
        self.right_curb_map_y = -1.35
        self.curb_heading_map = 0.0
        self.ahead_obs_ys = []
        self.state = 'PASS_1'

    def update_pose_from_tf(self) -> bool:
        try:
            tf = self.tf_buffer.lookup_transform(
                'odom', 'base_footprint', rclpy.time.Time(), timeout=Duration(seconds=0.2)
            )
            x = tf.transform.translation.x
            y = tf.transform.translation.y
            yaw = yaw_from_quat(tf.transform.rotation)

            if self.prev_x is not None and self.state in ('PASS_1', 'PASS_2'):
                step = math.hypot(x - self.prev_x, y - self.prev_y)
                if step < 0.5:
                    self.pass_dist += step

            if self.state == 'PASS_1':
                if not self.plowed_path or math.hypot(x - self.plowed_path[-1][0], y - self.plowed_path[-1][1]) >= BREADCRUMB_STEP_M:
                    self.plowed_path.append((x, y))
                    self.publish_recorded_path()

            self.prev_x = x
            self.prev_y = y
            self.rx = x
            self.ry = y
            self.ryaw = yaw
            return True
        except Exception:
            return False

    def publish_recorded_path(self):
        path_msg = Path()
        path_msg.header.frame_id = 'odom'
        path_msg.header.stamp = self.get_clock().now().to_msg()
        for idx, (px, py) in enumerate(self.plowed_path):
            yaw = self.ryaw
            if idx + 1 < len(self.plowed_path):
                nx, ny = self.plowed_path[idx + 1]
                yaw = math.atan2(ny - py, nx - px)
            path_msg.poses.append(self.make_map_pose(px, py, yaw))
        self.path_pub.publish(path_msg)

    def edges_cb(self, msg: Float32MultiArray):
        if len(msg.data) >= 4:
            lb, lm, rb, rm = msg.data[0], msg.data[1], msg.data[2], msg.data[3]
            if not math.isnan(lb) and 0.30 < lb < 2.6:
                perp_left = lb / math.hypot(1.0, lm)
                sensed_left_map = max(0.65, min(1.05, self.ry + perp_left * math.cos(self.ryaw)))
                self.left_curb_map_y = 0.90 * self.left_curb_map_y + 0.10 * sensed_left_map
                self.curb_heading_map = 0.92 * self.curb_heading_map + 0.08 * (self.ryaw + math.atan(lm))

            if not math.isnan(rb) and -2.6 < rb < -0.30:
                perp_right = abs(rb) / math.hypot(1.0, rm)
                sensed_right_map = max(-1.55, min(-1.15, self.ry - perp_right * math.cos(self.ryaw)))
                self.right_curb_map_y = 0.90 * self.right_curb_map_y + 0.10 * sensed_right_map

    def scan_cb(self, msg: LaserScan):
        obs_ys = []
        angle = msg.angle_min
        cos_y = math.cos(self.ryaw)
        sin_y = math.sin(self.ryaw)
        for r in msg.ranges:
            if msg.range_min < r < OBSTACLE_CHECK_M:
                lx = 0.24 + r * math.cos(angle)
                ly = r * math.sin(angle)
                if 0.30 < lx < OBSTACLE_CHECK_M:
                    mx = self.rx + (lx * cos_y - ly * sin_y)
                    my = self.ry + (lx * sin_y + ly * cos_y)
                    if (self.right_curb_map_y + 0.05) < my < (self.left_curb_map_y - 0.05):
                        obs_ys.append(my)
            angle += msg.angle_increment
        self.ahead_obs_ys = obs_ys

    def make_map_pose(self, gx: float, gy: float, yaw: float) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = 'odom'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(gx)
        pose.pose.position.y = float(gy)
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    def select_adaptive_lane_y(self, preferred_y: float, min_y: float, max_y: float) -> float:
        if not self.ahead_obs_ys:
            return preferred_y
        obs_min_y = min(self.ahead_obs_ys)
        obs_max_y = max(self.ahead_obs_ys)
        clearance_needed = HALF_ROBOT_W + 0.16
        if preferred_y > obs_max_y + clearance_needed or preferred_y < obs_min_y - clearance_needed:
            return preferred_y
        left_pass_y = obs_max_y + clearance_needed
        right_pass_y = obs_min_y - clearance_needed
        left_room = max_y - left_pass_y
        right_room = right_pass_y - min_y
        if left_room >= 0.0 and left_room >= right_room:
            return min(max_y, left_pass_y)
        elif right_room >= 0.0:
            return max(min_y, right_pass_y)
        return min(max_y, left_pass_y) if left_room > right_room else max(min_y, right_pass_y)

    def compute_lane_goal(self, lane_y: float) -> PoseStamped:
        remaining = max(0.8, self.target_dist_m - self.pass_dist)
        horizon = min(LOOKAHEAD_M, remaining)
        max_y = self.left_curb_map_y - CURB_BUFFER_M
        min_y = self.right_curb_map_y + CURB_BUFFER_M
        target_y = self.select_adaptive_lane_y(lane_y, min_y, max_y)
        gx = self.rx + horizon * math.cos(self.curb_heading_map)
        gy = target_y
        return self.make_map_pose(gx, gy, self.curb_heading_map)

    def build_return_poses(self) -> list:
        """Semicircular U-turn poses + reversed Pass 1 plowed path poses for goThroughPoses."""
        poses = []
        turn_r = 0.45
        cx = self.rx
        cy = self.ry - turn_r
        for deg in (60, 0, -60, -120):
            rad = math.radians(deg)
            px = cx + turn_r * math.cos(rad)
            py = cy + turn_r * math.sin(rad)
            poses.append(self.make_map_pose(px, py, rad - math.pi / 2.0))

        rev_pts = list(reversed(self.plowed_path))
        for idx, (px, py) in enumerate(rev_pts):
            yaw = math.pi
            if idx + 1 < len(rev_pts):
                nx, ny = rev_pts[idx + 1]
                yaw = math.atan2(ny - py, nx - px)
            poses.append(self.make_map_pose(px, py, yaw))
        return poses

    def build_start_pass2_poses(self) -> list:
        """Semicircular U-turn poses at the start onto the right lane (y_map = -0.50m)."""
        poses = []
        pass2_y = self.right_curb_map_y + CURB_BUFFER_M
        turn_r = max(0.35, 0.5 * abs(self.ry - pass2_y))
        cx = self.rx
        cy = self.ry - turn_r
        for deg in (120, 180, 240, 300):
            rad = math.radians(deg)
            px = cx + turn_r * math.cos(rad)
            py = cy + turn_r * math.sin(rad)
            poses.append(self.make_map_pose(px, py, rad + math.pi / 2.0))
        return poses

    def set_auger(self, state: bool):
        msg = Bool()
        msg.data = state
        self.auger_pub.publish(msg)
        self.get_logger().info(f"Auger state set to: {state}")


def main(args=None):
    target_dist_m = prompt_distance_meters()

    rclpy.init(args=args)
    mission = AdaptiveSidewalkMission(target_dist_m)
    navigator = BasicNavigator()
    navigator.waitUntilNav2Active(localizer='bt_navigator')

    start_wait = time.monotonic()
    while time.monotonic() - start_wait < 2.0:
        rclpy.spin_once(mission, timeout_sec=0.05)
        mission.update_pose_from_tf()

    mission.set_auger(True)
    mission.get_logger().info(
        f"Phase 1: Plowing Pass 1 from ({mission.rx:.2f}, {mission.ry:.2f}) | Target={target_dist_m:.2f}m"
    )

    last_goal_sent = 0.0
    last_goal_xy = None
    last_log = 0.0

    while rclpy.ok() and mission.state != 'DONE':
        rclpy.spin_once(mission, timeout_sec=0.05)
        if not mission.update_pose_from_tf():
            continue
        now = time.monotonic()

        if mission.state == 'PASS_1':
            if now - last_log >= 2.0:
                mission.get_logger().info(
                    f"Pass 1 progress: {mission.pass_dist:.2f}m / {mission.target_dist_m:.2f}m at ({mission.rx:.2f}, {mission.ry:.2f})"
                )
                last_log = now

            if mission.pass_dist >= mission.target_dist_m:
                mission.get_logger().info(
                    f"Pass 1 complete ({mission.pass_dist:.2f}m, {len(mission.plowed_path)} pts). "
                    "Saving SLAM map and turning around along plowed path..."
                )
                navigator.cancelTask()
                time.sleep(0.25)

                subprocess.Popen(
                    ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', 'sidewalk_map', '--ros-args', '-p', 'use_sim_time:=true'],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
                )

                return_poses = mission.build_return_poses()
                navigator.goThroughPoses(return_poses)
                mission.state = 'RETURN_TO_START'
            elif now - last_goal_sent >= 1.0:
                goal = mission.compute_lane_goal(mission.left_curb_map_y - CURB_BUFFER_M)
                gx, gy = goal.pose.position.x, goal.pose.position.y
                if last_goal_xy is None or math.hypot(gx - last_goal_xy[0], gy - last_goal_xy[1]) > 0.25 or navigator.isTaskComplete():
                    navigator.goToPose(goal)
                    last_goal_xy = (gx, gy)
                    last_goal_sent = now

        elif mission.state == 'RETURN_TO_START':
            start_pt = mission.plowed_path[0] if mission.plowed_path else (0.0, 0.0)
            if math.hypot(mission.rx - start_pt[0], mission.ry - start_pt[1]) < 0.40 or navigator.isTaskComplete():
                mission.get_logger().info("Returned to starting point! Turning onto right lane to start Pass 2...")
                navigator.cancelTask()
                time.sleep(0.25)
                navigator.goThroughPoses(mission.build_start_pass2_poses())
                mission.state = 'START_PASS_2_TURN'

        elif mission.state == 'START_PASS_2_TURN':
            if navigator.isTaskComplete():
                mission.get_logger().info("Phase 2: Starting second pass of plowing along right lane...")
                mission.pass_dist = 0.0
                last_goal_xy = None
                last_goal_sent = 0.0
                mission.state = 'PASS_2'

        elif mission.state == 'PASS_2':
            if mission.pass_dist >= mission.target_dist_m:
                mission.get_logger().info(f"Pass 2 complete ({mission.pass_dist:.2f}m)! Both sidewalk passes finished.")
                navigator.cancelTask()
                mission.state = 'DONE'
            elif now - last_goal_sent >= 1.0:
                goal = mission.compute_lane_goal(mission.right_curb_map_y + CURB_BUFFER_M)
                gx, gy = goal.pose.position.x, goal.pose.position.y
                if last_goal_xy is None or math.hypot(gx - last_goal_xy[0], gy - last_goal_xy[1]) > 0.25 or navigator.isTaskComplete():
                    navigator.goToPose(goal)
                    last_goal_xy = (gx, gy)
                    last_goal_sent = now

    mission.set_auger(False)
    mission.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
