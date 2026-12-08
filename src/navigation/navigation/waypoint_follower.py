#!/usr/bin/env python3
"""SnowBot sidewalk mission.

  PASS_1      plow the LEFT lane out to the end node
  RETURN      drive back down the plowed path to the start node
  TURN_SPIN   pivot to face the right lane
  TURN_SHIFT  drive over to the right lane (and pivot to face down the sidewalk)
  PASS_2      plow the RIGHT lane out to the end node

Everything is expressed in the `odom` frame. Its origin is the pose the robot started from
(the diff-drive odometry starts at 0,0,0 wherever the robot is spawned), +x runs down the
sidewalk and +y is to the robot's left.

Each pass is ONE Nav2 NavigateThroughPoses goal made of lane nodes every `node_spacing_m`
ending at a real end node, so the robot genuinely arrives somewhere and the pass ends on
Nav2's own success result instead of an odometer guess. Obstacle avoidance comes from Nav2's
costmaps (LiDAR + ultrasonics + curb cloud) re-planning between the lane nodes.

Lanes are fixed numbers (parameters). They are deliberately NOT re-estimated from the depth
camera: that estimate is biased and used to creep the lane to the left (see README).

Every ~0.5 s a CSV row is written (default ~/snowblower_mission_log.csv) with the pose, the
lane error and the SLAM map->odom offset, so any remaining drift can be pinned on odometry,
SLAM or the planner.
"""
import csv
import math
import os
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.parameter import Parameter
from rcl_interfaces.msg import ParameterDescriptor
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import Bool, Float32MultiArray
from tf2_ros import Buffer, TransformListener
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

FEET_TO_METERS = 0.3048
# lets '-p distance_ft:=6' (parsed as an int) work as well as '6.0'
ANY_TYPE = ParameterDescriptor(dynamic_typing=True)
BREADCRUMB_STEP_M = 0.30
END_ACCEPT_RADIUS_M = 0.35   # "close enough to the end node" fallback
END_ACCEPT_WAIT_S = 8.0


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


def wrap_pi(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class AdaptiveSidewalkMission(Node):
    def __init__(self, target_dist_m=None):
        super().__init__(
            'adaptive_sidewalk_mission',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)]
        )
        self.declare_parameter('distance_ft', 0.0, ANY_TYPE)          # 0 -> ask on the terminal
        self.declare_parameter('lane_left_y', 0.0, ANY_TYPE)          # odom y of the left lane (= start line)
        self.declare_parameter('lane_right_y', -0.50, ANY_TYPE)       # odom y of the right lane
        self.declare_parameter('node_spacing_m', 1.0, ANY_TYPE)
        self.declare_parameter('max_retries', 2, ANY_TYPE)
        self.declare_parameter('log_csv', os.path.expanduser('~/snowblower_mission_log.csv'))

        if target_dist_m is None:
            feet = float(self.get_parameter('distance_ft').value)
            target_dist_m = feet * FEET_TO_METERS if feet > 1.0 else prompt_distance_meters()
        self.target_dist_m = float(target_dist_m)
        self.lane_left_y = float(self.get_parameter('lane_left_y').value)
        self.lane_right_y = float(self.get_parameter('lane_right_y').value)
        self.node_spacing_m = max(0.3, float(self.get_parameter('node_spacing_m').value))
        self.max_retries = int(self.get_parameter('max_retries').value)

        self.auger_pub = self.create_publisher(Bool, '/hardware/auger_enable', 10)
        self.path_pub = self.create_publisher(Path, '/recorded_plowed_path', 10)

        self.tf_buffer = Buffer()
        # spin_thread=True: TF gets its own executor thread. With the default, the buffer only
        # advanced one message per spin_once() call, fell far behind the ~30 Hz /tf stream and
        # froze the pose the mission saw.
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        # curb readings are only LOGGED for diagnostics; they no longer steer the robot
        self.create_subscription(Float32MultiArray, '/perception/sidewalk_edges', self.edges_cb, 10)
        self.sensed_lb = float('nan')
        self.sensed_rb = float('nan')

        self.rx = 0.0
        self.ry = 0.0
        self.ryaw = 0.0
        self.prev_x = None
        self.prev_y = None
        self.pass_dist = 0.0
        self.start_x = 0.0
        self.plowed_path = []

        self.state = 'PASS_1'
        self.cmd_sent = False
        self.retries = 0
        self.near_since = None
        self.need_backup = False     # set after a failed RETURN/TURN: back out before retrying
        self.backing_up = False
        self._last_status = 0.0
        self._last_log = 0.0
        self._csv = None
        self._csv_writer = None
        self._open_csv()

    # ------------------------------------------------------------------ helpers
    def _open_csv(self):
        path = str(self.get_parameter('log_csv').value)
        if not path:
            return
        try:
            self._csv = open(path, 'w', newline='')
            self._csv_writer = csv.writer(self._csv)
            self._csv_writer.writerow([
                'wall_s', 'sim_s', 'state', 'x', 'y', 'yaw_deg', 'lane_y', 'lane_err_m',
                'pass_dist_m', 'map_odom_x', 'map_odom_y', 'map_odom_yaw_deg',
                'sensed_left_curb_b', 'sensed_right_curb_b'])
        except OSError as exc:
            self.get_logger().warn(f'Could not open mission log {path}: {exc}')
            self._csv = None
            self._csv_writer = None

    def make_pose(self, gx: float, gy: float, yaw: float) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = 'odom'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(gx)
        pose.pose.position.y = float(gy)
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    make_map_pose = make_pose   # old name

    def edges_cb(self, msg: Float32MultiArray):
        if len(msg.data) >= 4:
            self.sensed_lb = float(msg.data[0])
            self.sensed_rb = float(msg.data[2])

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
                if not self.plowed_path or math.hypot(
                        x - self.plowed_path[-1][0], y - self.plowed_path[-1][1]) >= BREADCRUMB_STEP_M:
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
            path_msg.poses.append(self.make_pose(px, py, yaw))
        self.path_pub.publish(path_msg)

    def set_auger(self, state: bool):
        msg = Bool()
        msg.data = state
        self.auger_pub.publish(msg)
        self.get_logger().info(f"Auger state set to: {state}")

    def _map_to_odom(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'odom', rclpy.time.Time())
            t = tf.transform
            return t.translation.x, t.translation.y, math.degrees(yaw_from_quat(t.rotation))
        except Exception:
            return float('nan'), float('nan'), float('nan')

    def log_row(self):
        now = time.monotonic()
        if self._csv_writer is None or now - self._last_log < 0.5:
            return
        self._last_log = now
        lane = self.lane_right_y if self.state in ('TURN_SHIFT', 'PASS_2') else self.lane_left_y
        mx, my, myaw = self._map_to_odom()
        try:
            sim_s = self.get_clock().now().nanoseconds / 1e9
        except Exception:
            sim_s = float('nan')
        self._csv_writer.writerow([
            f'{now:.2f}', f'{sim_s:.2f}', self.state, f'{self.rx:.3f}', f'{self.ry:.3f}',
            f'{math.degrees(self.ryaw):.1f}', f'{lane:.3f}', f'{self.ry - lane:+.3f}',
            f'{self.pass_dist:.2f}', f'{mx:.3f}', f'{my:.3f}', f'{myaw:.2f}',
            f'{self.sensed_lb:.3f}', f'{self.sensed_rb:.3f}'])
        self._csv.flush()

    # ------------------------------------------------------------------ geometry
    @property
    def end_x(self) -> float:
        return self.start_x + self.target_dist_m

    def lane_nodes(self, lane_y: float) -> list:
        """Lane nodes every node_spacing_m AHEAD of the robot, ending exactly at the end node."""
        step = self.node_spacing_m
        x = max(self.rx, self.start_x) + step
        xs = []
        while x < self.end_x - 0.5 * step:
            xs.append(x)
            x += step
        xs.append(self.end_x)
        return [self.make_pose(px, lane_y, 0.0) for px in xs]

    def build_return_path(self) -> Path:
        """Reverse of the breadcrumbs, starting from the breadcrumb nearest the robot."""
        crumbs = list(self.plowed_path)
        if len(crumbs) < 2:
            crumbs = [(self.start_x, self.lane_left_y), (self.end_x, self.lane_left_y)]
        nearest = min(range(len(crumbs)),
                      key=lambda i: math.hypot(crumbs[i][0] - self.rx, crumbs[i][1] - self.ry))
        pts = [(self.rx, self.ry)] + list(reversed(crumbs[:nearest + 1]))
        thinned = [pts[0]]
        for p in pts[1:]:
            if math.hypot(p[0] - thinned[-1][0], p[1] - thinned[-1][1]) >= 0.10:
                thinned.append(p)
        if len(thinned) < 2:
            thinned.append((thinned[0][0] - 0.2, thinned[0][1]))
        path = Path()
        path.header.frame_id = 'odom'
        path.header.stamp = self.get_clock().now().to_msg()
        yaw = math.pi
        for i, (px, py) in enumerate(thinned):
            if i + 1 < len(thinned):
                yaw = math.atan2(thinned[i + 1][1] - py, thinned[i + 1][0] - px)
            path.poses.append(self.make_pose(px, py, yaw))
        return path

    def _save_map(self):
        try:
            subprocess.Popen(
                ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', 'sidewalk_map',
                 '--ros-args', '-p', 'use_sim_time:=true'],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except OSError as exc:
            self.get_logger().warn(f'Could not start map_saver_cli: {exc}')

    # ------------------------------------------------------------------ state machine
    def begin(self):
        self.start_x = self.rx
        self.pass_dist = 0.0
        self.plowed_path = []
        self.set_auger(True)
        self.get_logger().info(
            f'Mission start at odom ({self.rx:.2f}, {self.ry:.2f}); end node x={self.end_x:.2f} m '
            f'({self.target_dist_m:.2f} m); left lane y={self.lane_left_y:+.2f}, '
            f'right lane y={self.lane_right_y:+.2f}')

    def _send(self, nav, st: str) -> bool:
        try:
            if self.need_backup:
                self.need_backup = False
                self.get_logger().info(f'{st}: backing up 0.4 m to get clear before retrying')
                self.backing_up = bool(nav.backup(backup_dist=0.4, backup_speed=0.15, time_allowance=10))
                return self.backing_up
            if st == 'PASS_1':
                return bool(nav.goThroughPoses(self.lane_nodes(self.lane_left_y)))
            if st == 'RETURN':
                return bool(nav.followPath(self.build_return_path()))
            if st == 'TURN_SPIN':
                delta = wrap_pi(-math.pi / 2.0 - self.ryaw)
                self.get_logger().info(
                    f'Turn 1/2: pivoting {math.degrees(delta):+.0f} deg to face the right lane')
                return bool(nav.spin(spin_dist=delta, time_allowance=20))
            if st == 'TURN_SHIFT':
                self.get_logger().info('Turn 2/2: shifting to the right lane and facing down the sidewalk')
                return bool(nav.goToPose(self.make_pose(self.start_x, self.lane_right_y, 0.0)))
            if st == 'PASS_2':
                return bool(nav.goThroughPoses(self.lane_nodes(self.lane_right_y)))
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'{st}: sending the command failed: {exc}')
        return False

    def _advance(self, st: str):
        self.retries = 0
        self.cmd_sent = False
        self.near_since = None
        self.need_backup = False
        self.backing_up = False
        if st == 'PASS_1':
            self.get_logger().info(
                f'Pass 1 complete at ({self.rx:.2f}, {self.ry:.2f}): {self.pass_dist:.2f} m driven, '
                f'{len(self.plowed_path)} breadcrumbs. Saving map, returning along the plowed path.')
            self._save_map()
            self.state = 'RETURN'
        elif st == 'RETURN':
            self.get_logger().info('Back at the start node. Turning toward the right lane.')
            self.state = 'TURN_SPIN'
        elif st == 'TURN_SPIN':
            self.state = 'TURN_SHIFT'
        elif st == 'TURN_SHIFT':
            self.get_logger().info('Phase 2: plowing the right lane.')
            self.pass_dist = 0.0
            self.state = 'PASS_2'
        elif st == 'PASS_2':
            self.get_logger().info(f'Pass 2 complete ({self.pass_dist:.2f} m). Both passes finished.')
            self.state = 'DONE'

    def _failed_attempt(self, st: str, why: str):
        self.cmd_sent = False
        self.near_since = None
        self.backing_up = False
        # A stuck robot (e.g. wedged beside an obstacle, unable to rotate) needs room first;
        # Nav2's own recoveries only exist inside NavigateThroughPoses, not FollowPath/Spin.
        self.need_backup = st in ('RETURN', 'TURN_SPIN', 'TURN_SHIFT')
        if self.retries < self.max_retries:
            self.retries += 1
            self.get_logger().warn(f'{st}: {why}; retry {self.retries}/{self.max_retries}')
            time.sleep(0.5)
        else:
            self.get_logger().error(f'{st}: {why}; out of retries - aborting the mission')
            self.state = 'ABORT'

    def _close_to_end(self, st: str) -> bool:
        lane = self.lane_left_y if st == 'PASS_1' else self.lane_right_y
        return abs(self.rx - self.end_x) < END_ACCEPT_RADIUS_M and abs(self.ry - lane) < 0.5

    def _monitor(self, nav, st: str):
        now = time.monotonic()
        if now - self._last_status >= 2.0:
            self._last_status = now
            fb = nav.getFeedback()
            extra = ''
            if fb is not None:
                for name in ('number_of_poses_remaining', 'distance_remaining',
                             'distance_to_goal', 'number_of_recoveries'):
                    if hasattr(fb, name):
                        extra += f' {name}={getattr(fb, name):.2f}' \
                            if isinstance(getattr(fb, name), float) else f' {name}={getattr(fb, name)}'
            self.get_logger().info(
                f'{st}: at ({self.rx:.2f}, {self.ry:.2f}) yaw {math.degrees(self.ryaw):+.0f} deg,'
                f' driven {self.pass_dist:.2f} m,{extra}')
        if st in ('PASS_1', 'PASS_2') and self._close_to_end(st):
            self.near_since = self.near_since or now
            if now - self.near_since > END_ACCEPT_WAIT_S:
                self.get_logger().warn(f'{st}: at the end node but Nav2 has not reported success; accepting')
                nav.cancelTask()
                time.sleep(0.25)
                self._advance(st)
        else:
            self.near_since = None

    def step(self, nav):
        st = self.state
        if st in ('DONE', 'ABORT'):
            return
        self.log_row()
        if not self.cmd_sent:
            if st == 'TURN_SPIN' and abs(wrap_pi(-math.pi / 2.0 - self.ryaw)) < 0.08:
                self._advance(st)          # already facing the right lane
                return
            self.cmd_sent = self._send(nav, st)
            self.near_since = None
            if not self.cmd_sent:
                self._failed_attempt(st, 'Nav2 rejected the goal')
            return
        if not nav.isTaskComplete():
            self._monitor(nav, st)
            return
        if self.backing_up:           # back-up finished (or failed): now resend the real command
            self.backing_up = False
            self.cmd_sent = False
            return
        result = nav.getResult()
        if result == TaskResult.SUCCEEDED:
            self._advance(st)
        elif st in ('PASS_1', 'PASS_2') and self._close_to_end(st):
            self.get_logger().warn(f'{st}: Nav2 reported {result} but we are at the end node; accepting')
            self._advance(st)
        else:
            self._failed_attempt(st, f'Nav2 ended with {result}')

    def shutdown(self, nav):
        if self.state == 'ABORT':
            try:
                nav.cancelTask()
            except Exception:  # noqa: BLE001
                pass
        self.set_auger(False)
        if self._csv:
            self._csv.close()


def drain(node, max_callbacks=50):
    """Run every callback that is already waiting (spin_once only runs one)."""
    rclpy.spin_once(node, timeout_sec=0.05)
    for _ in range(max_callbacks):
        rclpy.spin_once(node, timeout_sec=0.0)


def main(args=None):
    rclpy.init(args=args)
    mission = AdaptiveSidewalkMission()
    navigator = BasicNavigator()
    navigator.waitUntilNav2Active(localizer='bt_navigator')

    start_wait = time.monotonic()
    while time.monotonic() - start_wait < 2.0:
        drain(mission)
        mission.update_pose_from_tf()
    mission.begin()

    while rclpy.ok() and mission.state not in ('DONE', 'ABORT'):
        drain(mission)
        if not mission.update_pose_from_tf():
            continue
        mission.step(navigator)

    mission.shutdown(navigator)
    mission.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
