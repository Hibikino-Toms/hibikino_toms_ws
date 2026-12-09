"""Estimate the stationary MID360 gyro bias and publish EKF-ready IMU data."""

import math
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class LivoxImuBiasCorrector(Node):
    def __init__(self):
        super().__init__('livox_imu_bias_corrector')
        self.declare_parameter('imu_topic', '/livox/imu')
        self.declare_parameter('odom_topic', '/wheel/odom')
        self.declare_parameter('output_topic', '/livox/imu_corrected')
        self.declare_parameter('odom_timeout_sec', 0.3)
        self.declare_parameter('bias_calibration_sec', 1.0)
        self.declare_parameter('stationary_linear_speed_m_s', 0.01)
        self.declare_parameter('stationary_angular_speed_rad_s', 0.02)
        self.declare_parameter('gyro_z_variance', 2.5e-6)

        self.odom_timeout = float(self.get_parameter('odom_timeout_sec').value)
        self.bias_duration = float(self.get_parameter('bias_calibration_sec').value)
        self.linear_threshold = float(
            self.get_parameter('stationary_linear_speed_m_s').value)
        self.angular_threshold = float(
            self.get_parameter('stationary_angular_speed_rad_s').value)
        self.gyro_z_variance = float(self.get_parameter('gyro_z_variance').value)
        settings = (self.odom_timeout, self.bias_duration, self.linear_threshold,
                    self.angular_threshold, self.gyro_z_variance)
        if not all(math.isfinite(value) and value > 0.0 for value in settings):
            raise ValueError('IMU bias corrector parameters must be finite and positive')

        self.odom_at = None
        self.still_since = None
        self.bias_samples = []
        self.bias_sample_at = None
        self.gyro_bias_z = None
        self.publisher = self.create_publisher(
            Imu, str(self.get_parameter('output_topic').value), 10)
        self.create_subscription(
            Odometry, str(self.get_parameter('odom_topic').value),
            self.odometry_callback, qos_profile_sensor_data)
        self.create_subscription(
            Imu, str(self.get_parameter('imu_topic').value),
            self.imu_callback, qos_profile_sensor_data)
        self.get_logger().info(
            'Waiting for fresh stationary wheel odometry to calibrate Livox gyro bias')

    def odometry_callback(self, msg):
        now = time.monotonic()
        self.odom_at = now
        linear = msg.twist.twist.linear.x
        angular = msg.twist.twist.angular.z
        stationary = (math.isfinite(linear) and math.isfinite(angular)
                      and abs(linear) <= self.linear_threshold
                      and abs(angular) <= self.angular_threshold)
        if stationary:
            if self.still_since is None:
                self.still_since = now
        else:
            self.still_since = None
            if self.gyro_bias_z is None:
                self.bias_samples.clear()
                self.bias_sample_at = None

    def imu_callback(self, msg):
        now = time.monotonic()
        rate = msg.angular_velocity.z
        if not math.isfinite(rate):
            return

        if self.gyro_bias_z is None:
            if (self.odom_at is None or now - self.odom_at > self.odom_timeout
                    or self.still_since is None):
                self.bias_samples.clear()
                self.bias_sample_at = None
                self.still_since = None
                return
            if self.bias_sample_at is None:
                self.bias_sample_at = now
            self.bias_samples.append(rate)
            if (now - self.bias_sample_at < self.bias_duration
                    or len(self.bias_samples) < 20):
                return
            self.gyro_bias_z = math.fsum(self.bias_samples) / len(self.bias_samples)
            self.get_logger().info(
                f'Livox gyro bias calibrated: z={self.gyro_bias_z:.8f} rad/s '
                f'from {len(self.bias_samples)} stationary samples')
            self.bias_samples.clear()

        corrected = Imu()
        corrected.header = msg.header
        corrected.orientation = msg.orientation
        corrected.angular_velocity = msg.angular_velocity
        corrected.angular_velocity.z -= self.gyro_bias_z
        corrected.linear_acceleration = msg.linear_acceleration

        # MID360 publishes zero-filled covariance and no orientation estimate.
        # Supply a measured gyro covariance and mark the unused fields unavailable.
        corrected.orientation_covariance[0] = -1.0
        corrected.angular_velocity_covariance[0] = 1.0e3
        corrected.angular_velocity_covariance[4] = 1.0e3
        corrected.angular_velocity_covariance[8] = self.gyro_z_variance
        corrected.linear_acceleration_covariance[0] = -1.0
        self.publisher.publish(corrected)


def main(args=None):
    rclpy.init(args=args)
    node = LivoxImuBiasCorrector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
