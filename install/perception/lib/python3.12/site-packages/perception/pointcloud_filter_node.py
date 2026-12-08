#!/usr/bin/env python3
import math
from collections import deque
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, Float32MultiArray


def fit_line_2d(pts):
    """Ordinary least squares fit y = m*x + b in base_footprint."""
    n = len(pts)
    if n < 3:
        return None
    sum_x = sum(p[0] for p in pts)
    sum_y = sum(p[1] for p in pts)
    sum_xx = sum(p[0] * p[0] for p in pts)
    sum_xy = sum(p[0] * p[1] for p in pts)
    denom = n * sum_xx - sum_x * sum_x
    if abs(denom) < 1e-5:
        return 0.0, sum_y / n
    m = (n * sum_xy - sum_x * sum_y) / denom
    b = (sum_y - m * sum_x) / n
    if abs(m) > 0.85:
        return None
    return m, b


class CurbEdgeDetector(Node):
    def __init__(self):
        super().__init__('curb_edge_detector')
        self.cam_x = 0.30
        self.cam_z = 0.54
        self.pitch = 0.55
        self.cos_p = math.cos(self.pitch)
        self.sin_p = math.sin(self.pitch)

        self.recent_clouds = deque(maxlen=5)
        self.logged_lock = False

        self.create_subscription(PointCloud2, '/depth_camera/points', self.cloud_cb, 10)
        self.curb_pub = self.create_publisher(PointCloud2, '/perception/curb_obstacles', 10)
        self.edges_pub = self.create_publisher(Float32MultiArray, '/perception/sidewalk_edges', 10)
        self.get_logger().info("Adaptive CurbEdgeDetector active: sensing live curb drop-offs.")

    def cloud_cb(self, msg: PointCloud2):
        pts = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        if pts.size == 0:
            return

        # Subsample every 2nd point for fast 10 Hz execution
        pts = pts[::2]
        ox = pts[:, 0]
        oy = pts[:, 1]
        oz = pts[:, 2]

        valid = (oz > 0.20) & (oz < 3.8)
        ox, oy, oz = ox[valid], oy[valid], oz[valid]

        # Optical frame (ox=right, oy=down, oz=forward) -> base_footprint
        cx = oz
        cy = -ox
        cz = -oy

        bx = self.cam_x + (cx * self.cos_p + cz * self.sin_p)
        by = cy
        bz = self.cam_z + (-cx * self.sin_p + cz * self.cos_p)

        # Drop-off below concrete surface (concrete bz ~ 0.0, ground bz ~ -0.12)
        drop_mask = (bz < -0.04) & (bx > 0.30) & (bx < 3.2)
        dx = bx[drop_mask]
        dy = by[drop_mask]

        frame_pts = [(float(x), float(y), 0.20) for x, y in zip(dx, dy)]
        self.recent_clouds.append(frame_pts)
        merged_pts = [p for frame in self.recent_clouds for p in frame]

        header = Header()
        header.stamp = msg.header.stamp
        header.frame_id = 'base_footprint'
        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        self.curb_pub.publish(point_cloud2.create_cloud(header, fields, merged_pts))

        left_bins = {}
        right_bins = {}
        for x, y in zip(dx, dy):
            x_bin = round(float(x), 1)
            fy = float(y)
            if fy > 0.15:
                if x_bin not in left_bins or fy < left_bins[x_bin]:
                    left_bins[x_bin] = fy
            elif fy < -0.15:
                if x_bin not in right_bins or fy > right_bins[x_bin]:
                    right_bins[x_bin] = fy

        left_fit = fit_line_2d([(x, y) for x, y in left_bins.items()])
        right_fit = fit_line_2d([(x, y) for x, y in right_bins.items()])

        if (left_fit or right_fit) and not self.logged_lock:
            self.logged_lock = True
            self.get_logger().info(f"Locked onto live curb drop-offs! Left={left_fit}, Right={right_fit}")

        l_b, l_m = (left_fit[1], left_fit[0]) if left_fit else (float('nan'), float('nan'))
        r_b, r_m = (right_fit[1], right_fit[0]) if right_fit else (float('nan'), float('nan'))

        edge_msg = Float32MultiArray()
        edge_msg.data = [float(l_b), float(l_m), float(r_b), float(r_m)]
        self.edges_pub.publish(edge_msg)


def main(args=None):
    rclpy.init(args=args)
    node = CurbEdgeDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
