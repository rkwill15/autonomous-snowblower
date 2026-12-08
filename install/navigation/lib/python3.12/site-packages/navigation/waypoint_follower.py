#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32MultiArray
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

FEET_TO_METERS = 0.3048
MAX_SIDEWALK_METERS = 13.5
CURB_SAFETY_MARGIN = 0.48  # 0.32m half-width + 0.06m tire buffer from drop-off


def prompt_distance_meters() -> float:
    while True:
        try:
            raw = input("\nEnter sidewalk distance to clear in feet (e.g., 30): ").strip()
            feet = float(raw)
            if feet <= 1.0:
                print("Please enter a distance greater than 1 foot.")
                continue
            meters = feet * FEET_TO_METERS
            if meters > MAX_SIDEWALK_METERS:
                print(
                    f"{feet:.1f} ft ({meters:.2f} m) exceeds the simulated 14 m slab limit; "
                    f"clamping to {MAX_SIDEWALK_METERS:.2f} m ({MAX_SIDEWALK_METERS / FEET_TO_METERS:.1f} ft)."
                )
                return MAX_SIDEWALK_METERS
            print(f"Configured mission distance: {feet:.1f} ft ({meters:.2f} m)")
            return meters
        except ValueError:
            print("Invalid number. Please enter a numeric value in feet (e.g., 25 or 35.5).")


def create_pose(navigator: BasicNavigator, x: float, y: float, yaw_deg: float) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)

    yaw_rad = math.radians(yaw_deg)
    pose.pose.orientation.z = math.sin(yaw_rad / 2.0)
    pose.pose.orientation.w = math.cos(yaw_rad / 2.0)
    return pose


class SidewalkMissionNode(Node):
    def __init__(self):
        super().__init__('sidewalk_mission_node')
        self.auger_pub = self.create_publisher(Bool, '/hardware/auger_enable', 10)
        self.create_subscription(Float32MultiArray, '/perception/sidewalk_edges', self.edges_cb, 10)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)

        self.robot_y = 0.0
        self.detected_left_rel = None
        self.detected_right_rel = None
        self.get_logger().info("Sidewalk Mission Node initialized. Waiting for edge perception...")

    def odom_cb(self, msg: Odometry):
        self.robot_y = msg.pose.pose.position.y

    def edges_cb(self, msg: Float32MultiArray):
        if len(msg.data) >= 2:
            self.detected_left_rel = msg.data[0]
            self.detected_right_rel = msg.data[1]

    def set_auger(self, state: bool):
        msg = Bool()
        msg.data = state
        self.auger_pub.publish(msg)
        self.get_logger().info(f"Auger state set to: {state}")


def main(args=None):
    target_dist_m = prompt_distance_meters()

    rclpy.init(args=args)
    mission_node = SidewalkMissionNode()
    navigator = BasicNavigator()

    navigator.waitUntilNav2Active(localizer='bt_navigator')

    # Wait up to 3 seconds for CurbEdgeDetector to lock onto left and right sidewalk edges
    for _ in range(30):
        rclpy.spin_once(mission_node, timeout_sec=0.1)
        if mission_node.detected_left_rel is not None and mission_node.detected_right_rel is not None:
            break

    if mission_node.detected_left_rel is not None and mission_node.detected_right_rel is not None:
        left_edge_y = mission_node.robot_y + mission_node.detected_left_rel
        right_edge_y = mission_node.robot_y + mission_node.detected_right_rel
        mission_node.get_logger().info(
            f"Detected sidewalk edges in map frame -> Left: {left_edge_y:.2f}m, Right: {right_edge_y:.2f}m"
        )
    else:
        # Fallback to nominal slab boundaries if camera hasn't published yet
        left_edge_y, right_edge_y = 1.50, -0.70
        mission_node.get_logger().warn("Using nominal sidewalk edges (1.50m, -0.70m).")

    # Compute fixed-chute clearing tracks along the left edge first, then return along the right edge
    left_track_y = left_edge_y - CURB_SAFETY_MARGIN
    right_track_y = right_edge_y + CURB_SAFETY_MARGIN
    center_y = 0.5 * (left_track_y + right_track_y)

    mission_node.get_logger().info(
        f"Planned tracks -> Pass 1 (Left Edge): y={left_track_y:.2f}m | Pass 2 (Right Edge): y={right_track_y:.2f}m"
    )

    waypoints = [
        create_pose(navigator, 1.2, left_track_y, 0.0),             # 1. Align with detected LEFT edge
        create_pose(navigator, target_dist_m, left_track_y, 0.0),   # 2. Clear along LEFT edge to target ft
        create_pose(navigator, target_dist_m, center_y, -90.0),     # 3. Turn inward safely away from curb
        create_pose(navigator, target_dist_m, right_track_y, 180.0),# 4. Align with detected RIGHT edge
        create_pose(navigator, 0.5, right_track_y, 180.0),          # 5. Clear along RIGHT edge back to start
    ]

    mission_node.set_auger(True)
    navigator.followWaypoints(waypoints)

    while not navigator.isTaskComplete():
        feedback = navigator.getFeedback()
        if feedback:
            mission_node.get_logger().info(
                f"Executing waypoint {feedback.current_waypoint + 1}/{len(waypoints)}"
            )
        rclpy.spin_once(mission_node, timeout_sec=0.5)

    mission_node.set_auger(False)

    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        mission_node.get_logger().info("Full sidewalk left-and-right edge clearing completed!")
    else:
        mission_node.get_logger().error(f"Mission failed or canceled with code: {result}")

    mission_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
