#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster


class MockSensorPublisher(Node):
    def __init__(self):
        super().__init__('mock_sensor_publisher')
        self.odom_pub = self.create_publisher(Odometry, '/wheel/odom', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data', 10)
        self.tf_broadcaster = StaticTransformBroadcaster(self)

        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'base_footprint'
        t.child_frame_id = 'base_link'
        t.transform.translation.z = 0.15
        t.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t)

        self.t = 0.0
        self.timer = self.create_timer(0.05, self.publish_data)

    def publish_data(self):
        now = self.get_clock().now().to_msg()
        self.t += 0.05

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = 2.0 * math.sin(0.2 * self.t)
        odom.pose.pose.position.y = 2.0 * (1.0 - math.cos(0.2 * self.t))
        odom.twist.twist.linear.x = 0.4
        odom.twist.twist.angular.z = 0.2
        odom.pose.covariance[0] = 0.05
        odom.pose.covariance[7] = 0.05
        odom.pose.covariance[35] = 0.02
        self.odom_pub.publish(odom)

        imu = Imu()
        imu.header.stamp = now
        imu.header.frame_id = 'imu_link'
        imu.angular_velocity.z = 0.2
        imu.linear_acceleration.x = 0.02
        imu.orientation.w = 1.0
        imu.angular_velocity_covariance[8] = 0.01
        self.imu_pub.publish(imu)


def main():
    rclpy.init()
    node = MockSensorPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()