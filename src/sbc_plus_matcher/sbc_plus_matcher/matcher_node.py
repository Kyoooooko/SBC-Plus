#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sbc_plus_msgs.msg import Keyframe, RetrievalCandidate, LoopConstraint
from cv_bridge import CvBridge
import numpy as np
import cv2 as cv
from .lightglue_runner import Matcher
from .pose_est import estimate_relative_pose

class MatchNode(Node):
    def __init__(self):
        super().__init__('sbc_plus_matcher')
        self.sub_kf = self.create_subscription(Keyframe, '/sbc_plus/keyframe', self.on_kf, 10)
        self.sub_ret = self.create_subscription(RetrievalCandidate, '/sbc_plus/retrieval', self.on_ret, 10)
        self.pub = self.create_publisher(LoopConstraint, '/sbc_plus/loop', 10)
        self.br = CvBridge()
        self.kf_store = {}
        self.matcher = Matcher(use_lightglue=True)
        self.K = np.array([[525,0,319.5],[0,525,239.5],[0,0,1]], dtype=np.float32)

    def on_kf(self, kf):
        img = self.br.imgmsg_to_cv2(kf.image, 'bgr8')
        self.kf_store[kf.header.stamp.sec*1000 + kf.header.stamp.nanosec//1000000] = (kf, img)

    def on_ret(self, ret: RetrievalCandidate):
        # very simple id mapping (since we used local integer ids in retrieval)
        # here we assume the latest incoming kf is the query; in practice share a consistent ID index via service or tf.
        if len(self.kf_store) < 2: return
        kf_items = sorted(self.kf_store.items(), key=lambda x:x[0])
        q_stamp, (q_kf, q_img) = kf_items[-1]
        for cid in ret.candidate_ids[:3]:  # check top‑3
            # naive: pick earlier ones as candidates
            cand_stamp, (c_kf, c_img) = kf_items[max(0,len(kf_items)-2-cid)]
            pts1, pts2 = self.matcher.match(q_img, c_img)
            if len(pts1) < 30:
                continue
            R, t, inl = estimate_relative_pose(pts1, pts2, self.K, method='essential')
            if inl is None or inl.sum() < 25:
                continue
            lc = LoopConstraint()
            lc.header = q_kf.header
            lc.from_kf = 0
            lc.to_kf = 0
            # pack rel pose into PoseWithCovariance (R,t -> quaternion)
            qw, qx, qy, qz = rot_to_quat(R)
            lc.rel_pose.pose.orientation.w = float(qw)
            lc.rel_pose.pose.orientation.x = float(qx)
            lc.rel_pose.pose.orientation.y = float(qy)
            lc.rel_pose.pose.orientation.z = float(qz)
            lc.rel_pose.pose.position.x = float(t[0])
            lc.rel_pose.pose.position.y = float(t[1])
            lc.rel_pose.pose.position.z = float(t[2])
            lc.inlier_ratio = float(inl.mean())
            lc.score = float(inl.sum())
            self.pub.publish(lc)

def rot_to_quat(R):
    import numpy as np
    qw = np.sqrt(1.0 + np.trace(R)) / 2.0
    qx = (R[2,1]-R[1,2])/(4*qw)
    qy = (R[0,2]-R[2,0])/(4*qw)
    qz = (R[1,0]-R[0,1])/(4*qw)
    return qw,qx,qy,qz

def main():
    rclpy.init(); rclpy.spin(MatchNode()); rclpy.shutdown()
    
if __name__=='__main__':
    main()