import cv2 as cv
import numpy as np

def edge_map(img_bgr):
    g = cv.cvtColor(img_bgr, cv.COLOR_BGR2GRAY)
    g = cv.GaussianBlur(g, (5,5), 0)
    e = cv.Canny(g, 64, 128)
    e = (e > 0).astype(np.float32)
    return e