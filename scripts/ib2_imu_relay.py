#!/usr/bin/env python3
"""Relay ib2_msgs/IMU (Int-Ball2) to sensor_msgs/Imu for the stereo-inertial node.

Subscribes: imu_in  (ib2_msgs/msg/IMU)
Publishes:  imu_out (sensor_msgs/msg/Imu)
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from ib2_msgs.msg import IMU
from sensor_msgs.msg import Imu


class Ib2ImuRelay(Node):

    def __init__(self):
        super().__init__('ib2_imu_relay')
        self.frame_id = self.declare_parameter('frame_id', 'imu_link').value

        qos = QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(Imu, 'imu_out', qos)
        self.sub = self.create_subscription(IMU, 'imu_in', self.callback, qos)

    def callback(self, msg):
        out = Imu()
        out.header.stamp = msg.stamp
        out.header.frame_id = self.frame_id
        # Orientation is not provided by ib2_msgs/IMU.
        out.orientation_covariance[0] = -1.0
        out.linear_acceleration.x = float(msg.acc_x)
        out.linear_acceleration.y = float(msg.acc_y)
        out.linear_acceleration.z = float(msg.acc_z)
        out.angular_velocity.x = float(msg.gyro_x)
        out.angular_velocity.y = float(msg.gyro_y)
        out.angular_velocity.z = float(msg.gyro_z)
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = Ib2ImuRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
