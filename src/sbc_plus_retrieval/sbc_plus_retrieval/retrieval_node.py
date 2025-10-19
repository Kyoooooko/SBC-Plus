#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sbc_plus_msgs.msg import Keyframe, RetrievalCandidate
from cv_bridge import CvBridge
import numpy as np
import torch
import cv2 as cv
from .backbones import ResNetGeM

class Retrieval(Node):
    def __init__(self):
        super().__init__('sbc_plus_retrieval')
        self.sub = self.create_subscription(Keyframe, '/sbc_plus/keyframe', self.on_kf, 10)
        self.pub = self.create_publisher(RetrievalCandidate, '/sbc_plus/retrieval', 10)
        self.br = CvBridge()
        self.db = []      # [(id, vec, is_uav)]
        self.id_counter = 0
        self.device = 'cuda' if torch.cuda.is_available() else 'cpu'
        self.model = ResNetGeM().to(self.device).eval()
        self.topk = self.declare_parameter('topk', 10).value

    def encode(self, img):
        x = cv.cvtColor(img, cv.COLOR_BGR2RGB)
        x = cv.resize(x, (480, 320))
        x = torch.from_numpy(x).permute(2,0,1).float()/255.0
        x = (x - 0.5)/0.5
        x = x.unsqueeze(0).to(self.device)
        with torch.no_grad():
            z = self.model(x)
        return z.squeeze(0).cpu().numpy().astype(np.float32)
       
    def on_kf(self, kf: Keyframe):
        img = self.br.imgmsg_to_cv2(kf.image, 'bgr8')
        vec = self.encode(img)
        self.db.append((self.id_counter, vec, bool(kf.is_uav)))
        q_id = self.id_counter
        self.id_counter += 1
        # cross-view only: query UAV against UGV and vice versa
        q_is_uav = bool(kf.is_uav)
        cand = [(i, v) for (i, v, is_uav) in self.db if is_uav != q_is_uav and i != q_id]
        if len(cand) == 0:
            return
        ids = np.array([i for (i, _) in cand])
        M = np.stack([v for (_, v) in cand], axis=0)
        s = M @ vec
        topk = min(self.topk, len(s))
        idx = np.argpartition(-s, topk-1)[:topk]
        order = idx[np.argsort(-s[idx])]
        out = RetrievalCandidate()
        out.header = kf.header
        out.query_kf_id = q_id
        out.candidate_ids = ids[order].tolist()
        out.scores = s[order].astype(np.float32).tolist()
        self.pub.publish(out)

def main():
    rclpy.init(); rclpy.spin(Retrieval()); rclpy.shutdown()

if __name__=='__main__':
    main()

