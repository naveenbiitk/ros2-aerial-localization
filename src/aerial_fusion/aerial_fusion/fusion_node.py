"""ROS 2 node around FusionCore."""
from dataclasses import fields
import json
import math
import os

# The matrices are tiny. Threads only burn CPU that Point-LIO needs.
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')  # noqa: before numpy

from geometry_msgs.msg import (QuaternionStamped, TwistWithCovarianceStamped,
                               Vector3Stamped)
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import String

from aerial_fusion.core import (FusionCore, matrix_to_quat, Params, valid_fix,
                                yaw_matrix)

EARTH_RADIUS_M = 6378137.0


def seconds(stamp):
    """Convert a ROS stamp to seconds."""
    return stamp.sec + stamp.nanosec * 1e-9


class FusionNode(Node):
    """Publish fused odometry, its map-frame copy and a health message."""

    def __init__(self):
        """Read parameters and connect the topics."""
        super().__init__('aerial_fusion')
        values = {}
        for f in fields(Params):
            default = f.default
            if isinstance(default, tuple):
                default = list(default)
            value = self.declare_parameter(f.name, default).value
            values[f.name] = (tuple(value) if isinstance(f.default, tuple)
                              else value)
        self.core = FusionCore(Params(**values))
        topic = self.declare_parameter
        self.odom_frame = topic('odom_frame', 'fused_odom').value
        self.map_frame = topic('map_frame', 'enu').value
        self.body_frame = topic('body_frame', 'aircraft').value
        self.origin = None
        self.last_state = None

        self.odom_pub = self.create_publisher(Odometry, '/fused/odom', 50)
        self.map_pub = self.create_publisher(Odometry, '/fused/enu', 50)
        self.aiding_pub = self.create_publisher(Odometry, '/fused/aiding', 50)
        self.status_pub = self.create_publisher(String, '/fused/status', 10)
        sensor = qos_profile_sensor_data
        self.create_subscription(
            Odometry, topic('lidar_topic', '/aft_mapped_to_init').value,
            self.lidar_callback, 50)
        self.create_subscription(
            Vector3Stamped,
            topic('velocity_topic', '/dji_osdk_ros/velocity').value,
            self.velocity_callback, sensor)
        self.create_subscription(
            QuaternionStamped,
            topic('attitude_topic', '/dji_osdk_ros/attitude').value,
            self.attitude_callback, sensor)
        self.create_subscription(
            TwistWithCovarianceStamped,
            topic('second_velocity_topic', '/ublox_vel').value,
            self.second_callback, sensor)
        self.create_subscription(
            NavSatFix, topic('gnss_topic', '/ublox_fix').value,
            self.gnss_callback, sensor)
        self.create_subscription(
            Imu, topic('imu_topic', '/livox/imu').value,
            self.imu_callback, sensor)
        self.create_timer(1.0, self.publish_status)

    def velocity_callback(self, msg):
        """Add aircraft velocity and publish the pose at its rate."""
        t = seconds(msg.header.stamp)
        v = np.array([msg.vector.x, msg.vector.y, msg.vector.z])
        if self.core.add_velocity(t, v):
            v = yaw_matrix(self.core.yaw_jump) @ v
            self.publish(msg.header.stamp, t, v)
            self.publish_aiding(msg.header.stamp, t, v)

    def attitude_callback(self, msg):
        """Add aircraft attitude."""
        q = msg.quaternion
        self.core.add_attitude(seconds(msg.header.stamp),
                               (q.x, q.y, q.z, q.w))

    def imu_callback(self, msg):
        """Add the angular rate, which shows sudden compass errors."""
        w = msg.angular_velocity
        before = self.core.counts['heading_jumps']
        self.core.add_gyro(seconds(msg.header.stamp), (w.x, w.y, w.z))
        if self.core.counts['heading_jumps'] > before:
            self.report_heading('jumped')

    def report_heading(self, what):
        """Log a heading correction."""
        self.get_logger().warning(
            f'Aircraft heading {what}. Jumps removed: '
            f'{np.degrees(self.core.yaw_jump):.0f} deg, map turned: '
            f'{np.degrees(self.core.yaw_error):.0f} deg')

    def second_callback(self, msg):
        """Add the independent GNSS velocity."""
        v = msg.twist.twist.linear
        before = self.core.counts['heading_fixes']
        variance = max(msg.twist.covariance[0], msg.twist.covariance[7])
        sigma = float(np.sqrt(variance)) if variance > 0 else 0.0
        self.core.add_second_velocity(seconds(msg.header.stamp),
                                      (v.x, v.y, v.z), sigma)
        if self.core.counts['heading_fixes'] > before:
            self.report_heading('disagrees with GNSS')

    def lidar_callback(self, msg):
        """Add a LiDAR odometry pose."""
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.core.add_lidar(seconds(msg.header.stamp), (p.x, p.y, p.z),
                            (q.x, q.y, q.z, q.w))
        if self.core.state != self.last_state:
            self.get_logger().info(f'LiDAR odometry: {self.core.state}')
            self.last_state = self.core.state
            self.publish_status()

    def gnss_callback(self, msg):
        """Add a GNSS position after checking that it is a real fix."""
        if not valid_fix(msg.latitude, msg.longitude, msg.status.status):
            self.core.counts['gnss_rejected'] += 1
            return
        if self.origin is None:
            self.origin = (msg.latitude, msg.longitude, msg.altitude)
        lat, lon, alt = self.origin
        north = np.radians(msg.latitude - lat) * EARTH_RADIUS_M
        east = (np.radians(msg.longitude - lon) * EARTH_RADIUS_M
                * np.cos(np.radians(lat)))
        variance = max(msg.position_covariance[0], msg.position_covariance[8])
        sigma = float(np.sqrt(variance)) if variance > 0 else 0.0
        self.core.add_gnss(seconds(msg.header.stamp),
                           (east, north, msg.altitude - alt), sigma)

    def publish(self, stamp, t, velocity):
        """Publish the fused pose in the odom and ENU frames."""
        pose = self.core.pose(t)
        if pose is None:
            return
        twist = pose[1].T @ velocity
        for pub, frame, (p, rotation, sigma) in (
                (self.odom_pub, self.odom_frame, pose),
                (self.map_pub, self.map_frame, self.core.map_pose(t))):
            q = matrix_to_quat(rotation)
            msg = Odometry()
            msg.header.stamp = stamp
            msg.header.frame_id = frame
            msg.child_frame_id = self.body_frame
            msg.pose.pose.position.x = float(p[0])
            msg.pose.pose.position.y = float(p[1])
            msg.pose.pose.position.z = float(p[2])
            (msg.pose.pose.orientation.x, msg.pose.pose.orientation.y,
             msg.pose.pose.orientation.z,
             msg.pose.pose.orientation.w) = (float(a) for a in q)
            for i in range(3):
                msg.pose.covariance[7 * i] = float(sigma[i] ** 2)
            msg.twist.twist.linear.x = float(twist[0])
            msg.twist.twist.linear.y = float(twist[1])
            msg.twist.twist.linear.z = float(twist[2])
            pub.publish(msg)

    def publish_aiding(self, stamp, t, velocity):
        """Publish velocity and attitude of the LiDAR IMU for Point-LIO."""
        rotation = self.core.lidar_rotation(t)
        if rotation is None or self.core.suspect_velocity:
            return
        v = rotation.T @ velocity
        q = matrix_to_quat(rotation)
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = 'lidar_imu'
        (msg.pose.pose.orientation.x, msg.pose.pose.orientation.y,
         msg.pose.pose.orientation.z,
         msg.pose.pose.orientation.w) = (float(a) for a in q)
        (msg.twist.twist.linear.x, msg.twist.twist.linear.y,
         msg.twist.twist.linear.z) = (float(a) for a in v)
        self.aiding_pub.publish(msg)

    def publish_status(self):
        """Publish the state and counters as JSON."""
        self.status_pub.publish(String(data=json.dumps({
            'state': self.core.state,
            'velocity_suspect': self.core.suspect_velocity,
            'heading_jump_deg': round(math.degrees(self.core.yaw_jump), 1),
            'map_turn_deg': round(math.degrees(self.core.yaw_error), 1),
            **self.core.counts})))


def main(args=None):
    """Run the node."""
    rclpy.init(args=args)
    node = FusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()
