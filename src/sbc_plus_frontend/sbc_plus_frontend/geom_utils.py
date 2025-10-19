import numpy as np
from sensor_msgs.msg import Imu


def imu_gravity_align(imu: Imu):
    # very rough: use accel as gravity, build roll/pitch remove; yaw left free
    if imu is None:
        return np.eye(3, dtype=np.float32)
    ax = imu.linear_acceleration.x
    ay = imu.linear_acceleration.y
    az = imu.linear_acceleration.z
    g = np.array([ax, ay, az], dtype=np.float32)
    g = g / (np.linalg.norm(g) + 1e-8)
    # target gravity = [0, 0, -1]
    t = np.array([0, 0, -1.0], dtype=np.float32)
    v = np.cross(g, t)
    s = np.linalg.norm(v)
    c = float(np.dot(g, t))
    if s < 1e-6:
        return np.eye(3, dtype=np.float32)
    vx, vy, vz = v/s
    K = np.array([[0, -vz, vy], [vz, 0, -vx], [-vy, vx, 0]], dtype=np.float32)
    R = np.eye(3, dtype=np.float32) + K + K@K*((1-c)/(s**2))
    return R.astype(np.float32)
