#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge
import cv2 as cv
import numpy as np
from sensor_msgs.msg import Image, Imu, NavSatFix
from nav_msgs.msg import Odometry
from sbc_plus_msgs.msg import Keyframe, BevGrid
from geometry_msgs.msg import PoseWithCovariance
from .bev import depth_to_bev
from .geom_utils import imu_gravity_align
from .line_edges import edge_map

KF_STEP = 10           # frames per keyframe (start simple)
MIN_MOVE = 0.5         # meters to force new KF


class Frontend(Node):
    def __init__(self):
        super().__init__('sbc_plus_frontend')
        self.br = CvBridge()
        self.img_sub = self.create_subscription(Image, '/camera/color/image_raw', self.on_image, 10)
        self.dep_sub = self.create_subscription(Image, '/camera/depth/image_raw', self.on_depth, 10)
        self.imu_sub = self.create_subscription(Imu, '/imu/data', self.on_imu, 200)
        self.gps_sub = self.create_subscription(NavSatFix, '/gps/fix', self.on_gps, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.on_odom, 50)

        self.kf_pub = self.create_publisher(Keyframe, '/sbc_plus/keyframe', 10)
        self.bev_pub = self.create_publisher(BevGrid, '/sbc_plus/bev', 10)

        self.frame_count = 0
        self.last_kf_pose = None
        self.cur_img = None
        self.cur_dep = None
        self.cur_imu = None
        self.cur_gps = None
        self.cur_odom = None
        self.K = np.array([[525, 0, 319.5], [0, 525, 239.5], [0, 0, 1]], dtype=np.float32)
        self.T_cam_imu = np.eye(4, dtype=np.float32)
        self.is_uav = bool(int(self.declare_parameter('is_uav', 0).value))

    def on_image(self, msg):
        self.cur_img = self.br.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        self.try_emit(msg.header)

    def on_depth(self, msg):
        self.cur_dep = self.br.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        self.try_emit(msg.header)

    def on_imu(self, msg):
        self.cur_imu = msg

    def on_gps(self, msg):
        self.cur_gps = msg

    def on_odom(self, msg):
        self.cur_odom = msg

    def try_emit(self, header):
        if self.cur_img is None or self.cur_dep is None or self.cur_odom is None:
            return
        self.frame_count += 1
        make_kf = (self.frame_count % KF_STEP == 0)
        if self.last_kf_pose is not None:
            p = self.cur_odom.pose.pose.position
            lp = self.last_kf_pose
            d = np.linalg.norm([p.x-lp[0], p.y-lp[1], p.z-lp[2]])
            if d > MIN_MOVE:
                make_kf = True
        if not make_kf:
            return
        
        # gravity align (roll/pitch) for BEV stability
        R_align = imu_gravity_align(self.cur_imu)
        bev_grid, bev_meta = depth_to_bev(self.cur_dep, self.K, R_align)
        edges = edge_map(self.cur_img)
        bev_grid = np.clip(bev_grid + (edges*0.2), 0, 1)
        bev_msg = BevGrid()
        bev_msg.header = header
        bev_msg.resolution = float(bev_meta['res'])
        bev_msg.width = int(bev_meta['W'])
        bev_msg.height = int(bev_meta['H'])
        bev_msg.grid = (bev_grid*255.0).astype(np.uint8).tobytes()
        self.bev_pub.publish(bev_msg)

        kf = Keyframe()
        kf.header = header
        kf.image = self.br.cv2_to_imgmsg(self.cur_img, encoding='bgr8')
        kf.depth = self.br.cv2_to_imgmsg(self.cur_dep, encoding='passthrough')
        kf.odom = self.cur_odom
        kf.imu_mean = self.cur_imu if self.cur_imu else Imu()
        kf.gps = self.cur_gps if self.cur_gps else NavSatFix()
        kf.K = self.k.reshape(-1).tolist()
        kf.T_cam_imu = self.t_cam_imu.reshape(-1).tolist()
        kf.is_uav = self.is_uav
        self.kf_pub.publish(kf)
        p = self.cur_odom.pose.pose.position
        self.last_kf_pose = (p.x, p.y, p.z)


def main():
    rclpy.init()
    node = Frontend()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
