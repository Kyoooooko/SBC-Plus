import numpy as np
import cv2 as cv

def estimate_relative_pose(kps1, kps2, K, method='fundamental'):
    pts1 = np.array(kps1, dtype=np.float32)
    pts2 = np.array(kps2, dtype=np.float32)
    if method == 'essential':
        E, mask = cv.findEssentialMat(pts1, pts2, K, method=cv.RANSAC, prob=0.999, threshold=1.0)
        _, R, t, mask2 = cv.recoverPose(E, pts1, pts2, K)
        inlier = mask2.ravel().astype(bool)
        return R, t.reshape(3), inlier
    else:
        F, mask = cv.findFundamentalMat(pts1, pts2, cv.FM_RANSAC, 1.0, 0.999)
        inlier = mask.ravel().astype(bool)
        return None, None, inlier