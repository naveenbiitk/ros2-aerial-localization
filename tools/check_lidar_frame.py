#!/usr/bin/env python3
"""
Check that LiDAR points and IMU data share one orientation.

Livox drivers can rotate the points and leave the IMU alone. Point-LIO then
needs that rotation in extrinsic_R, or it diverges when the sensor turns. This
compares the planes in the raw points with gravity from the accelerometer.

Usage: check_lidar_frame.py <rosbag2> [start seconds] [duration seconds]
Use a moment when the sensor is still and can see the ground.
Needs: pip install rosbags numpy
"""
import sys

import numpy as np
from rosbags.rosbag2 import Reader
from rosbags.typesys import get_types_from_msg, get_typestore, Stores

POINT = """uint32 offset_time
float32 x
float32 y
float32 z
uint8 reflectivity
uint8 tag
uint8 line
"""
CUSTOM = """std_msgs/Header header
uint64 timebase
uint32 point_num
uint8 lidar_id
uint8[3] rsvd
livox_ros_driver2/CustomPoint[] points
"""


def load(path, start, duration):
    """Return points and mean specific force in the time window."""
    store = get_typestore(Stores.ROS2_HUMBLE)
    types = get_types_from_msg(POINT, 'livox_ros_driver2/msg/CustomPoint')
    types.update(get_types_from_msg(
        CUSTOM, 'livox_ros_driver2/msg/CustomMsg'))
    store.register(types)
    points, acc = [], []
    with Reader(path) as reader:
        begin = reader.start_time + int(start * 1e9)
        use = [c for c in reader.connections
               if c.topic in ('/livox/lidar', '/livox/imu')]
        for c, _, raw in reader.messages(
                connections=use, start=begin,
                stop=begin + int(duration * 1e9)):
            msg = store.deserialize_cdr(raw, c.msgtype)
            if c.topic == '/livox/imu':
                a = msg.linear_acceleration
                acc.append((a.x, a.y, a.z))
            else:
                points.extend((p.x, p.y, p.z) for p in msg.points)
    return np.array(points), np.mean(acc, axis=0)


def planes(points, count=5):
    """Yield (share of points, unit normal) for the largest planes."""
    rng = np.random.default_rng(0)
    total = len(points)
    for _ in range(count):
        best = None
        for _ in range(500):
            p = points[rng.integers(len(points), size=3)]
            n = np.cross(p[1] - p[0], p[2] - p[0])
            if np.linalg.norm(n) < 1e-2:
                continue
            near = np.abs((points - p[0]) @ (n / np.linalg.norm(n))) < 0.08
            if best is None or near.sum() > best.sum():
                best = near
        group = points[best]
        normal = np.linalg.eigh(np.cov(group.T))[1][:, 0]
        yield len(group) / total, normal
        points = points[~best]
        if len(points) < 3000:
            return


def main():
    """Print the angle between scene planes and gravity."""
    path = sys.argv[1]
    start = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
    duration = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0
    points, up = load(path, start, duration)
    up = up / np.linalg.norm(up)
    r = np.linalg.norm(points, axis=1)
    points = points[(r > 1.0) & (r < 60.0)]
    points = points[np.random.default_rng(0).permutation(len(points))[:40000]]
    print('up from the accelerometer:', up.round(3))
    print('share  angle to accelerometer up  angle to point-cloud z')
    for share, n in planes(points):
        by_imu = np.degrees(np.arccos(min(1.0, abs(n @ up))))
        by_z = np.degrees(np.arccos(min(1.0, abs(n[2]))))
        print(f'{share:5.0%}  {by_imu:10.1f}  {by_z:22.1f}')
    print('Ground should be near 0 and walls near 90 in the first column.')
    print('If that is only true in the second, the driver levelled the points:')
    tilt = np.degrees(np.arctan2(up[0], up[2]))
    print(f'set extrinsic_R to a rotation about y of about {tilt:.0f} degrees')
    print('(use the exact value from the driver settings if you have it).')


if __name__ == '__main__':
    main()
