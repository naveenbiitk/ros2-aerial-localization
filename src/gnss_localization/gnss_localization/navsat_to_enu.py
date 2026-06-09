import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from std_srvs.srv import Trigger


EARTH_RADIUS_M = 6378137.0


def geodetic_delta_to_enu(origin, latitude, longitude, altitude):
    origin_lat, origin_lon, origin_alt = origin
    lat_rad = math.radians(origin_lat)
    east = math.radians(longitude - origin_lon) * EARTH_RADIUS_M * math.cos(lat_rad)
    north = math.radians(latitude - origin_lat) * EARTH_RADIUS_M
    up = (
        altitude - origin_alt
        if not math.isnan(altitude) and not math.isnan(origin_alt)
        else 0.0
    )
    return east, north, up


class NavSatToEnu(Node):
    def __init__(self):
        super().__init__('navsat_to_enu')
        self.input_topic = self.declare_parameter('input_topic', '/ublox_fix').value
        self.odom_topic = self.declare_parameter('odom_topic', '/gnss/odom').value
        self.path_topic = self.declare_parameter('path_topic', '/gnss/path').value
        self.frame_id = self.declare_parameter('frame_id', 'map').value
        self.child_frame_id = self.declare_parameter('child_frame_id', 'gnss').value
        self.use_altitude = self.declare_parameter('use_altitude', True).value

        self.origin = None
        self.path = Path()
        self.path.header.frame_id = self.frame_id

        self.odom_pub = self.create_publisher(Odometry, self.odom_topic, 10)
        self.path_pub = self.create_publisher(Path, self.path_topic, 10)
        self.sub = self.create_subscription(NavSatFix, self.input_topic, self.fix_callback, 50)
        self.reset_service = self.create_service(Trigger, 'reset_origin', self.reset_origin)
        self.get_logger().info(f'Publishing local GNSS odometry from {self.input_topic}')

    def reset_origin(self, request, response):
        self.origin = None
        self.path.poses.clear()
        response.success = True
        response.message = 'Origin will be reset on the next valid NavSatFix'
        return response

    def fix_callback(self, msg):
        if math.isnan(msg.latitude) or math.isnan(msg.longitude):
            return

        if self.origin is None:
            self.origin = (msg.latitude, msg.longitude, msg.altitude)
            self.get_logger().info(
                f'GNSS origin set to lat={msg.latitude:.8f}, lon={msg.longitude:.8f}'
            )

        east, north, up = self.to_enu(msg.latitude, msg.longitude, msg.altitude)

        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = self.frame_id
        odom.child_frame_id = self.child_frame_id
        odom.pose.pose.position.x = east
        odom.pose.pose.position.y = north
        odom.pose.pose.position.z = up if self.use_altitude else 0.0
        odom.pose.pose.orientation.w = 1.0
        self.odom_pub.publish(odom)

        pose = PoseStamped()
        pose.header = odom.header
        pose.pose = odom.pose.pose
        self.path.header.stamp = msg.header.stamp
        self.path.poses.append(pose)
        self.path_pub.publish(self.path)

    def to_enu(self, lat, lon, alt):
        return geodetic_delta_to_enu(self.origin, lat, lon, alt)


def main(args=None):
    rclpy.init(args=args)
    node = NavSatToEnu()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()
