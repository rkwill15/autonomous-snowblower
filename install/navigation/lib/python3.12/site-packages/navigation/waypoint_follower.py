#!/usr/bin/env python3
import math
import subprocess
import time
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32MultiArray
from tf2_ros import Buffer, TransformListener
from nav2_simple_commander.robot_navigator import BasicNavigator

FEET_TO_METERS = 0.3048
CURB_BUFFER_M = 0.68       # Keeps external tires (+/-0.365m) ~31.5cm inside sensed drop-off
HALF_ROBOT_W = 0.42
LOOKAHEAD_M = 2.0
OBSTACLE_CHECK_M = 2.8
BREADCRUMB_STEP_M = 0.20   # Dense 20cm breadcrumbs for exact path-following return


def prompt_distance_meters() -> float:
    while True:
        try:
            raw = input("\nEnter sidewalk distance to clear in feet (e.g., 30): ").strip()
            feet = float(raw)
            if feet <= 1.0:
                print("Please enter a distance greater than 1 foot.")
                continue
            meters = feet * FEET_TO_METERS
            print(f"Configured adaptive mission distance: {feet:.1f} ft ({meters:.2f} m)")
            return meters
        except ValueError:
            print("Invalid number. Please enter a numeric value in feet (e.g., 25 or 35.5).")


def yaw_from_quat(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class AdaptiveSidewalkMission(Node):
    def __init__(self, target_dist_m: float):
        super().__init__('adaptive_sidewalk_mission')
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

        # Exact map-frame path recorded while plowing Pass 1
        self.plowed_path = []

        self.left_curb_map_y = 0.68
        self.right_curb_map_y = -1.52
        self.curb_heading_map = 0.0
        self.ahead_obs_ys = []
        self.state = 'PASS_1'

    def update_pose_from_tf(self) -> bool:
        try:
            tf = self.tf_buffer.lookup_transform(
                'map', 'base_footprint', rclpy.time.Time(), timeout=Duration(seconds=0.2)
            )
            x = tf.transform.translation.x
            y = tf.transform.translation.y
            yaw = yaw_from_quat(tf.transform.rotation)

            if self.prev_x is not None and self.state == 'PASS_1':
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
        path_msg.header.frame_id = 'map'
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
                sensed_left_map = self.ry + perp_left * math.cos(self.ryaw)
                self.left_curb_map_y = 0.7 * self.left_curb_map_y + 0.3 * sensed_left_map
                self.curb_heading_map = 0.7 * self.curb_heading_map + 0.3 * (self.ryaw + math.atan(lm))

            if not math.isnan(rb) and -2.6 < rb < -0.30:
                perp_right = abs(rb) / math.hypot(1.0, rm)
                sensed_right_map = self.ry - perp_right * math.cos(self.ryaw)
                self.right_curb_map_y = 0.7 * self.right_curb_map_y + 0.3 * sensed_right_map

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
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(gx)
        pose.pose.position.y = float(gy)
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    def compute_pass1_goal(self) -> PoseStamped:
        remaining = max(0.8, self.target_dist_m - self.pass_dist)
        horizon = min(LOOKAHEAD_M, remaining)
        max_y = self.left_curb_map_y - CURB_BUFFER_M
        min_y = self.right_curb_map_y + CURB_BUFFER_M
        target_y = max(min_y, max_y)
        gx = self.rx + horizon * math.cos(self.curb_heading_map)
        gy = target_y + horizon * math.sin(self.curb_heading_map)
        return self.make_map_pose(gx, gy, self.curb_heading_map)

    def build_return_follow_path(self) -> Path:
        """Builds a smooth U-turn arc + exact reversed Pass 1 path for Nav2 FollowPath."""
        ret = Path()
        ret.header.frame_id = 'map'
        ret.header.stamp = self.get_clock().now().to_msg()

        # 1. Smooth 180-deg semicircular U-turn arc (radius 0.45m toward slab center) so Pure Pursuit never stalls
        turn_r = 0.45
        cx = self.rx
        cy = self.ry - turn_r
        for deg in range(75, -105, -20):
            rad = math.radians(deg)
            px = cx + turn_r * math.cos(rad)
            py = cy + turn_r * math.sin(rad)
            tangent_yaw = rad - math.pi / 2.0
            ret.poses.append(self.make_map_pose(px, py, tangent_yaw))

        # 2. Reversed plowed path waypoints back to the start
        rev_pts = list(reversed(self.plowed_path))
        for idx, (px, py) in enumerate(rev_pts):
            yaw = math.pi
            if idx + 1 < len(rev_pts):
                nx, ny = rev_pts[idx + 1]
                yaw = math.atan2(ny - py, nx - px)
            ret.poses.append(self.make_map_pose(px, py, yaw))

        return ret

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
    while time.monotonic() - start_wait < 2.5:
        rclpy.spin_once(mission, timeout_sec=0.05)
        mission.update_pose_from_tf()

    mission.set_auger(True)
    mission.get_logger().info(
        f"Starting SLAM-mapped Pass 1 from ({mission.rx:.2f}, {mission.ry:.2f})..."
    )

    last_goal_sent = 0.0
    last_goal_xy = None

    while rclpy.ok() and mission.state != 'DONE':
        rclpy.spin_once(mission, timeout_sec=0.05)
        if not mission.update_pose_from_tf():
            continue
        now = time.monotonic()

        if mission.state == 'PASS_1':
            if mission.pass_dist >= mission.target_dist_m:
                mission.get_logger().info(
                    f"Pass 1 complete ({mission.pass_dist:.2f}m, {len(mission.plowed_path)} path points). "
                    "Saving SLAM sidewalk map and following U-turn + exact plowed path back..."
                )
                navigator.cancelTask()
                time.sleep(0.3)

                # Save the generated SLAM map of the sidewalk to disk
                subprocess.Popen(
                    ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', 'sidewalk_map', '--ros-args', '-p', 'use_sim_time:=true'],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
                )

                # Execute continuous FollowPath along U-turn arc + reversed plowed path
                return_path = mission.build_return_follow_path()
                mission.path_pub.publish(return_path)
                navigator.followPath(return_path)
                mission.state = 'FOLLOW_RETURN_PATH'
            elif now - last_goal_sent >= 1.0:
                goal = mission.compute_pass1_goal()
                gx, gy = goal.pose.position.x, goal.pose.position.y
                if last_goal_xy is None or math.hypot(gx - last_goal_xy[0], gy - last_goal_xy[1]) > 0.30 or navigator.isTaskComplete():
                    navigator.goToPose(goal)
                    last_goal_xy = (gx, gy)
                    last_goal_sent = now

        elif mission.state == 'FOLLOW_RETURN_PATH':
            start_pt = mission.plowed_path[0] if mission.plowed_path else (0.0, 0.0)
            dist_to_start = math.hypot(mission.rx - start_pt[0], mission.ry - start_pt[1])
            if dist_to_start < 0.35 or navigator.isTaskComplete():
                mission.get_logger().info("Returned to start along SLAM-mapped plowed path! Mission complete.")
                mission.state = 'DONE'

    mission.set_auger(False)
    mission.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
