# Minimal LightGlue ORB fallback wrapper
import torch, cv2 as cv, numpy as np

class Matcher:
    def __init__(self, use_lightglue=True):
        self.use_lightglue = use_lightglue and torch.cuda.is_available()
        if self.use_lightglue:
            try:
                from lightglue import LightGlue, SuperPoint
                self.feat = SuperPoint(max_num_keypoints=4096)
                self.glue = LightGlue(feature_extractor='superpoint')
                self.feat.eval(); self.glue.eval()
            except Exception:
                self.use_lightglue = False
        if not self.use_lightglue:
            self.orb = cv.ORB_create(4000)
            self.bf = cv.BFMatcher(cv.NORM_HAMMING, crossCheck=True)
            
    @torch.no_grad()
    def match(self, img1, img2):
        if self.use_lightglue:
            from lightglue.utils import rbd
            dev = 'cuda'
            def prep(x):
                g = cv.cvtColor(x, cv.COLOR_BGR2GRAY)
                t = torch.from_numpy(g)[None,None].float()/255.
                return t.to(dev)
            t1, t2 = prep(img1), prep(img2)
            feats1 = self.feat({'image': t1})
            feats2 = self.feat({'image': t2})
            matches = self.glue({**feats1, **{'image0': t1}}, {**feats2, **{'image1': t2}})
            mkpts0 = rbd(matches['keypoints0']).cpu().numpy()
            mkpts1 = rbd(matches['keypoints1']).cpu().numpy()
            return mkpts0, mkpts1
        else:
            g1 = cv.cvtColor(img1, cv.COLOR_BGR2GRAY)
            g2 = cv.cvtColor(img2, cv.COLOR_BGR2GRAY)
            k1, d1 = self.orb.detectAndCompute(g1, None)
            k2, d2 = self.orb.detectAndCompute(g2, None)
            if d1 is None or d2 is None:
                return np.zeros((0,2)), np.zeros((0,2))
            m = sorted(self.bf.match(d1, d2), key=lambda x:x.distance)[:2000]
            pts1 = np.float32([k1[i.queryIdx].pt for i in m])
            pts2 = np.float32([k2[i.trainIdx].pt for i in m])
            return pts1, pts2
