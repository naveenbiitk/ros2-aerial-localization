import time

import rclpy
from diagnostic_msgs.msg import DiagnosticStatus
from rclpy.node import Node
from sensor_msgs.msg import Imu, MagneticField


class Bno08xNode(Node):
    def __init__(self):
        super().__init__('bno08x_node')
        self.frame_id = self.declare_parameter('frame_id', 'imu_link').value
        self.i2c_address = self.declare_parameter('i2c_address', 0x4A).value
        self.frequency = float(self.declare_parameter('frequency', 200.0).value)

        self.raw_pub = self.create_publisher(Imu, 'bno08x/raw', 10)
        self.mag_pub = self.create_publisher(MagneticField, 'bno08x/mag', 10)
        self.status_pub = self.create_publisher(DiagnosticStatus, 'bno08x/status', 10)

        self.sensor = self.open_sensor()
        self.timer = self.create_timer(1.0 / self.frequency, self.publish_sample)
        self.get_logger().info('BNO08x node started')

    def open_sensor(self):
        try:
            import board
            import busio
            from adafruit_bno08x import (
                BNO_REPORT_ACCELEROMETER,
                BNO_REPORT_GYROSCOPE,
                BNO_REPORT_MAGNETOMETER,
                BNO_REPORT_ROTATION_VECTOR,
            )
            from adafruit_bno08x.i2c import BNO08X_I2C
        except ImportError as exc:
            raise RuntimeError(
                'Missing BNO08x hardware dependencies. Install board, busio, '
                'and adafruit-circuitpython-bno08x on the target computer.'
            ) from exc

        i2c = busio.I2C(board.SCL, board.SDA, frequency=800000)
        sensor = BNO08X_I2C(i2c, address=self.i2c_address)
        sensor.enable_feature(BNO_REPORT_ACCELEROMETER)
        sensor.enable_feature(BNO_REPORT_GYROSCOPE)
        sensor.enable_feature(BNO_REPORT_MAGNETOMETER)
        sensor.enable_feature(BNO_REPORT_ROTATION_VECTOR)
        time.sleep(0.5)
        return sensor

    def publish_sample(self):
        stamp = self.get_clock().now().to_msg()

        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = self.frame_id
        accel_x, accel_y, accel_z = self.sensor.acceleration
        gyro_x, gyro_y, gyro_z = self.sensor.gyro
        quat_i, quat_j, quat_k, quat_real = self.sensor.quaternion
        imu.linear_acceleration.x = accel_x
        imu.linear_acceleration.y = accel_y
        imu.linear_acceleration.z = accel_z
        imu.angular_velocity.x = gyro_x
        imu.angular_velocity.y = gyro_y
        imu.angular_velocity.z = gyro_z
        imu.orientation.w = quat_real
        imu.orientation.x = quat_i
        imu.orientation.y = quat_j
        imu.orientation.z = quat_k
        imu.orientation_covariance[0] = -1.0
        imu.linear_acceleration_covariance[0] = -1.0
        imu.angular_velocity_covariance[0] = -1.0
        self.raw_pub.publish(imu)

        mag = MagneticField()
        mag.header.stamp = stamp
        mag.header.frame_id = self.frame_id
        mag_x, mag_y, mag_z = self.sensor.magnetic
        mag.magnetic_field.x = mag_x
        mag.magnetic_field.y = mag_y
        mag.magnetic_field.z = mag_z
        mag.magnetic_field_covariance[0] = -1.0
        self.mag_pub.publish(mag)

        status = DiagnosticStatus()
        status.level = DiagnosticStatus.OK
        status.name = 'bno08x'
        status.message = 'OK'
        self.status_pub.publish(status)


def main(args=None):
    rclpy.init(args=args)
    node = Bno08xNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()
