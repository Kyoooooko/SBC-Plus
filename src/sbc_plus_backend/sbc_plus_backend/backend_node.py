#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sbc_plus_msgs.msg import LoopConstraint, Keyframe
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from .factor_graph import FactorGraph


class Backend(Node):
    def __init__(self):
        super().__init__('sbc_plus_backend')
        self.sub_kf = self.create_subscription(Keyframe, '/sbc_plus/keyframe', self.on_kf, 10)
        self.sub_loop = self.create_subscription(LoopConstraint, '/sbc_plus/loop', self.on_loop, 10)
        self.pub_path = self.create_publisher(Path, '/sbc_plus/path', 10)
        self.fg = FactorGraph()
        self.prev = None

    def on_kf(self, kf):
        # use odom as initial; store node
        p = kf.odom.pose.pose
        pose6 = [p.position.x, p.position.y, p.position.z, 0.0, 0.0, 0.0]
        idx = self.fg.add_node(pose6)
        if self.prev is not None:
            rel = [p.position.x - self.prev[0], p.position.y - self.prev[1], p.position.z - self.prev[2], 0, 0, 0]
            self.fg.add_odom(idx-1, idx, rel)
        self.prev = pose6
        self.publish_path()

    def on_loop(self, lc):
        # add loop as between factor (use xyz + yaw only for simplicity)
        rel = [lc.rel_pose.pose.position.x, lc.rel_pose.pose.position.y, lc.rel_pose.pose.position.z, 0, 0, 0]
        # naive linking: last two nodes
        n = len(self.fg.nodes)
        if n > 2:
            self.fg.add_loop(n-1, max(0, n-1-5), rel)
            self.publish_path(optimize=True)

    def publish_path(self, optimize=False):
        if optimize:
            traj = self.fg.optimize()
        else:
            import numpy as np
            traj = np.array(self.fg.nodes)
        path = Path(); path.header.frame_id = 'map'
        for i in range(len(traj)):
            ps = PoseStamped(); ps.header.frame_id='map'
            ps.pose.position.x = float(traj[i, 0]); ps.pose.position.y = float(traj[i, 1]); ps.pose.position.z = float(traj[i, 2])
            path.poses.append(ps)
        self.pub_path.publish(path)


def main():
    rclpy.init(); rclpy.spin(Backend()); rclpy.shutdown()


if __name__=='__main__':
    main()
