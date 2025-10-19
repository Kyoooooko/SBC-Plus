try:
    import gtsam
    HAS_GTSAM = True
except Exception:
    HAS_GTSAM = False

import numpy as np


class FactorGraph:
    def __init__(self):
        self.nodes = []  # (pose)
        self.edges = []  # (i,j, RelPose, info)
        if HAS_GTSAM:
            self.graph = gtsam.NonlinearFactorGraph()
            self.init = gtsam.Values()
            self.noise_odom = gtsam.noiseModel.Diagonal.Sigmas(np.array([.1, .1, .1, .05, .05, .05]))
            self.noise_loop = gtsam.noiseModel.Robust.Create(
                gtsam.noiseModel.mEstimator.Huber(1.0),
                gtsam.noiseModel.Diagonal.Sigmas(np.array([.2, .2, .2, .1, .1, .1]))
            )

    def add_node(self, pose6):
        self.nodes.append(pose6)
        if HAS_GTSAM:
            i = len(self.nodes)-1
            self.init.insert(i, to_pose3(pose6))
        return len(self.nodes)-1
    
    def add_odom(self, i, j, rel6):
        self.edges.append((i, j, rel6, 'odom'))
        if HAS_GTSAM:
            self.graph.add(gtsam.BetweenFactorPose3(i, j, to_pose3(rel6), self.noise_odom))

    def add_loop(self, i, j, rel6):
        self.edges.append((i, j, rel6, 'loop'))
        if HAS_GTSAM:
            self.graph.add(gtsam.BetweenFactorPose3(i, j, to_pose3(rel6), self.noise_loop))

    def optimize(self):
        if not HAS_GTSAM:
            return np.array(self.nodes)
        params = gtsam.LevenbergMarquardtParams(); params.setMaxIterations(50)
        opt = gtsam.LevenbergMarquardtOptimizer(self.graph, self.init, params)
        res = opt.optimize()
        traj = []
        for i in range(len(self.nodes)):
            p = res.atPose3(i)
            t = p.translation(); r = p.rotation().rpy()
            traj.append([t.x(), t.y(), t.z(), r[0], r[1], r[2]])
        return np.array(traj)
    

def to_pose3(p6):
    import math
    x, y, z, rx, ry, rz = p6
    import gtsam
    return gtsam.Pose3(gtsam.Rot3.Ypr(rz, ry, rx), gtsam.Point3(x, y, z))
