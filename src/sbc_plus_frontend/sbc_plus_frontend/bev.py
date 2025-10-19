import numpy as np

def depth_to_bev(depth, K, R_align, z_min=0.0, z_max=5.0, res=0.1, size=200):
    """Project depth image to BEV occupancy/edge grid (simple splat).
    Returns grid[H,W] in [0,1] and metadata.
    """
    H_img, W_img = depth.shape[:2]
    fx, fy, cx, cy = K[0,0], K[1,1], K[0,2], K[1,2]
    xs = np.arange(W_img); ys = np.arange(H_img)
    u, v = np.meshgrid(xs, ys)
    z = depth.astype(np.float32)
    valid = (z > 0.1) & (z < z_max)
    X = (u - cx) * z / fx
    Y = (v - cy) * z / fy
    pts = np.stack([X[valid], Y[valid], z[valid]], axis=0)
    # align to gravity (flatten roll/pitch)
    pts_al = R_align @ pts
    x, y, zc = pts_al[0], pts_al[1], pts_al[2]
    sel = (zc > z_min) & (zc < z_max)
    x, y = x[sel], y[sel]
    W = H = size
    grid = np.zeros((H, W), np.float32)
    # center at (0,0), forward=y
    ix = np.clip((x/res + W/2).astype(int), 0, W-1)
    iy = np.clip((y/res + H/2).astype(int), 0, H-1)
    grid[iy, ix] = np.maximum(grid[iy, ix], 1.0)
    return grid, {'res': res, 'W': W, 'H': H}