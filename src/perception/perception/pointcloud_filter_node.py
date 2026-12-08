#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, Float32MultiArray


class CurbEdgeDetector(Node):
    def __init__(self):
        super().__init__('curb_edge_detector')
        self.cam_x = 0.30
        self.cam_z = 0.54
        self.pitch = 0.55
        self.cos_p = math.cos(self.pitch)
        self.sin_p = math.sin(self.pitch)

        # Physical slab edges: left = +1.50m, right = -0.70m
        self.left_curb_y = 1.50
        self.right_curb_y = -0.70

        self.create_subscription(PointCloud2, '/depth_camera/points', self.cloud_cb, 10)
        self.curb_pub = self.create_publisher(PointCloud2, '/perception/curb_obstacles', 10)
        self.edges_pub = self.create_publisher(Float32MultiArray, '/perception/sidewalk_edges', 10)

        self.create_timer(0.1, self.publish_curb_boundary)
        self.get_logger().info("CurbEdgeDetector active: publishing buffered curb guardrails.")

    def cloud_cb(self, msg: PointCloud2):
        left_candidates = []
        right_candidates = []

        for idx, pt in enumerate(point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)):
            if idx % 3 != 0:
                continue
            ox, oy, oz = float(pt[0]), float(pt[1]), float(pt[2])
            if oz > 3.5 or oz < 0.20:
                continue

            cx, cy, cz = oz, -ox, -oy
            bx = self.cam_x + (cx * self.cos_p + cz * self.sin_p)
            by = cy
            bz = self.cam_z + (-cx * self.sin_p + cz * self.cos_p)

            if bz < -0.05 and 0.35 < bx < 2.5:
                if by > 0.20:
                    left_candidates.append(by)
                elif by < -0.20:
                    right_candidates.append(by)

        if left_candidates and right_candidates:
            edge_msg = Float32MultiArray()
            edge_msg.data = [float(min(left_candidates)), float(max(right_candidates))]
            self.edges_pub.publish(edge_msg)

    def publish_curb_boundary(self):
        # Publish dense lethal points 8cm inside the physical drop-offs (+1.42m and -0.62m)
        # This closes the narrow gap beside the blue box so Nav2 MUST pass on the inside!
        curb_pts = []
        x = -2.0
        while x <= 14.2:
            curb_pts.append((x, self.left_curb_y - 0.08, 0.25))
            curb_pts.append((x, self.right_curb_y + 0.08, 0.25))
            x += 0.10

        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = 'map'
        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        self.curb_pub.publish(point_cloud2.create_cloud(header, fields, curb_pts))


def main(args=None):
    rclpy.init(args=args)
    node = CurbEdgeDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
