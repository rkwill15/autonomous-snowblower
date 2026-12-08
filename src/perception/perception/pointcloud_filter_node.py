#!/usr/bin/env python3
import math
from collections import deque
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField, LaserScan
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, Float32MultiArray


def fit_line_2d(pts):
    n = len(pts)
    if n < 4:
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
    if abs(m) > 0.50:
        return None
    return m, b


class CurbEdgeDetector(Node):
    def __init__(self):
        super().__init__('curb_edge_detector')
        # Camera mount in base_footprint: x=0.30m, y=+0.08m (left of centre), z=0.54m,
        # pitched down 0.55 rad (~31.5 deg).  Matches snowbot.urdf.xacro.
        self.cam_x = 0.30
        self.cam_y = 0.08
        self.cam_z = 0.54
        # The ground beyond a curb is only visible past the curb's "shadow", so the
        # first visible ground point sits 15-35 cm outside the real edge.  When true,
        # every drop-off point is slid along its own line of sight up to the sidewalk
        # plane, which puts the curb obstacles and the edge fit on the real edge.
        self.declare_parameter('project_to_slab', True)
        self.declare_parameter('curb_height', 0.12)   # slab top above the ground beside it
        self.project_to_slab = bool(self.get_parameter('project_to_slab').value)
        self.curb_height = float(self.get_parameter('curb_height').value)
        self.pitch = 0.55
        self.cos_p = math.cos(self.pitch)
        self.sin_p = math.sin(self.pitch)

        self.recent_clouds = deque(maxlen=5)
        self.latest_scan = None
        self.logged_mode = False

        self.create_subscription(PointCloud2, '/depth_camera/points', self.cloud_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)

        self.curb_pub = self.create_publisher(PointCloud2, '/perception/curb_obstacles', 10)
        self.edges_pub = self.create_publisher(Float32MultiArray, '/perception/sidewalk_edges', 10)
        self.slam_scan_pub = self.create_publisher(LaserScan, '/slam_scan', 10)

    def scan_cb(self, msg: LaserScan):
        self.latest_scan = msg

    def cloud_cb(self, msg: PointCloud2):
        pts = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        if pts.size == 0:
            return

        pts = pts[::2]
        px, py, pz = pts[:, 0], pts[:, 1], pts[:, 2]

        # Detect whether Gazebo published in link frame (+X forward, +Y left, +Z up)
        # or ROS optical frame (+Z forward, -X left, -Y up)
        finite = np.isfinite(px) & np.isfinite(py) & np.isfinite(pz)
        px, py, pz = px[finite], py[finite], pz[finite]
        if px.size == 0:
            return

        if np.mean(np.abs(px)) > np.mean(np.abs(pz)):
            # Gazebo Harmonic link frame: +X forward, +Y left, +Z up
            cx, cy, cz = px, py, pz
            mode = "link_frame (+X fwd, +Y left, +Z up)"
        else:
            # ROS optical frame: +Z forward, -X left, -Y up
            cx, cy, cz = pz, -px, -py
            mode = "optical_frame (+Z fwd, -X left, -Y up)"

        if not self.logged_mode:
            self.logged_mode = True
            self.get_logger().info(f"Depth cloud detected in {mode}")

        valid = (cx > 0.25) & (cx < 3.5)
        cx, cy, cz = cx[valid], cy[valid], cz[valid]

        # Rotate by camera downward pitch (0.55 rad) into base_footprint (bz=0 is concrete top)
        bx = self.cam_x + (cx * self.cos_p + cz * self.sin_p)
        by = self.cam_y + cy          # was "cy": ignored the camera's +0.08 m lateral mount offset
        bz = self.cam_z + (-cx * self.sin_p + cz * self.cos_p)

        # True 12cm concrete curb drop-off sits between -0.18m and -0.06m below concrete surface
        drop_mask = (bz < -0.06) & (bz > -0.22) & (bx > 0.35) & (bx < 3.0)
        dx, dy = bx[drop_mask], by[drop_mask]

        if self.project_to_slab and dx.size:
            # Slide each point along its camera ray up to the sidewalk plane.  For ground
            # 12 cm below the slab that scales its offset from the camera by
            # 0.54 / (0.54 + 0.12) = 0.82, which cancels the curb-corner shadow.  The
            # factor is a constant on purpose: using each point's own (pitch-sensitive)
            # bz would turn any robot tilt into a range-dependent lateral error.
            k = self.cam_z / (self.cam_z + self.curb_height)
            dx = self.cam_x + k * (dx - self.cam_x)
            dy = self.cam_y + k * (dy - self.cam_y)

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

        left_bins, right_bins = {}, {}
        for x, y in zip(dx, dy):
            x_bin = round(float(x), 1)
            fy = float(y)
            # Only bin points outside SnowBot's own wheel width (+/-0.45m)
            if fy > 0.45 and (x_bin not in left_bins or fy < left_bins[x_bin]):
                left_bins[x_bin] = fy
            elif fy < -0.45 and (x_bin not in right_bins or fy > right_bins[x_bin]):
                right_bins[x_bin] = fy

        left_fit = fit_line_2d([(x, y) for x, y in left_bins.items()])
        right_fit = fit_line_2d([(x, y) for x, y in right_bins.items()])

        l_b, l_m = (left_fit[1], left_fit[0]) if left_fit else (float('nan'), float('nan'))
        r_b, r_m = (right_fit[1], right_fit[0]) if right_fit else (float('nan'), float('nan'))

        edge_msg = Float32MultiArray()
        edge_msg.data = [float(l_b), float(l_m), float(r_b), float(r_m)]
        self.edges_pub.publish(edge_msg)

        # Fuse curb points + LiDAR into 360-deg /slam_scan for slam_toolbox
        num_bins = 360
        ranges = [float('inf')] * num_bins
        angle_min = -math.pi
        angle_inc = (2.0 * math.pi) / num_bins

        for px_c, py_c, _ in merged_pts:
            r = math.hypot(px_c, py_c)
            if 0.25 < r < 12.0:
                idx = int((math.atan2(py_c, px_c) - angle_min) / angle_inc) % num_bins
                if r < ranges[idx]:
                    ranges[idx] = r

        if self.latest_scan is not None:
            ang = self.latest_scan.angle_min
            for r in self.latest_scan.ranges:
                if self.latest_scan.range_min < r < 12.0:
                    lx = 0.24 + r * math.cos(ang)
                    ly = r * math.sin(ang)
                    rr = math.hypot(lx, ly)
                    idx = int((math.atan2(ly, lx) - angle_min) / angle_inc) % num_bins
                    if rr < ranges[idx]:
                        ranges[idx] = rr
                ang += self.latest_scan.angle_increment

        scan_out = LaserScan()
        scan_out.header = header
        scan_out.angle_min = angle_min
        scan_out.angle_max = math.pi - angle_inc
        scan_out.angle_increment = angle_inc
        scan_out.range_min = 0.15
        scan_out.range_max = 12.0
        scan_out.ranges = ranges
        self.slam_scan_pub.publish(scan_out)


def main(args=None):
    rclpy.init(args=args)
    node = CurbEdgeDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
