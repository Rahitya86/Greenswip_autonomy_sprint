#!/usr/bin/env python3
"""Automated unit and integration tests for Module A (Localization & EKF)."""

import math
import os
import signal
import subprocess
import time
import unittest

import yaml

MODULE_DIR = os.path.dirname(os.path.abspath(__file__))
EKF_FIXED_PATH = os.path.join(MODULE_DIR, 'ekf_fixed.yaml')
LAUNCH_PATH = os.path.join(MODULE_DIR, 'launch', 'localization.launch.py')


class TestEkfConfiguration(unittest.TestCase):
    """Static verification of ekf_fixed.yaml parameters."""

    @classmethod
    def setUpClass(cls):
        with open(EKF_FIXED_PATH, 'r', encoding='utf-8') as f:
            cls.cfg = yaml.safe_load(f)['ekf_filter_node']['ros__parameters']

    def test_frames_consistent_with_mock_sensors(self):
        self.assertEqual(self.cfg['map_frame'], 'map')
        self.assertEqual(self.cfg['odom_frame'], 'odom')
        self.assertEqual(self.cfg['base_link_frame'], 'base_footprint')
        self.assertEqual(self.cfg['world_frame'], 'odom')
        self.assertTrue(self.cfg['publish_tf'])

    def test_sensor_timeout_exceeds_sensor_period(self):
        # mock_sensors.py publishes at 20 Hz (0.05 s period)
        self.assertGreaterEqual(self.cfg['sensor_timeout'], 0.15)
        self.assertGreater(self.cfg['frequency'], 0.0)

    def test_odom0_config_velocity_only(self):
        odom_cfg = self.cfg['odom0_config']
        self.assertEqual(len(odom_cfg), 15)
        # Do not fuse invalid orientation / absolute pose from mock_sensors.py
        self.assertFalse(any(odom_cfg[0:6]))
        # Fuse vx, vy, vyaw
        self.assertTrue(odom_cfg[6])
        self.assertTrue(odom_cfg[11])

    def test_imu0_config_yaw_rate_only(self):
        imu_cfg = self.cfg['imu0_config']
        self.assertEqual(len(imu_cfg), 15)
        # Only vyaw (index 11) should be fused; ax (index 12) must be false
        self.assertTrue(imu_cfg[11])
        self.assertFalse(imu_cfg[12])
        self.assertEqual(sum(1 for x in imu_cfg if x), 1)

    def test_covariance_matrices_valid(self):
        for key in ('process_noise_covariance', 'initial_estimate_covariance'):
            mat = self.cfg[key]
            self.assertEqual(len(mat), 225)
            for i in range(15):
                self.assertGreater(mat[i * 15 + i], 0.0)


class TestLiveLocalizationStack(unittest.TestCase):
    """End-to-end ROS 2 Humble verification of localization.launch.py."""

    def test_ekf_tf_and_odometry_stability(self):
        try:
            import rclpy
            from nav_msgs.msg import Odometry
            from rclpy.duration import Duration
            from rclpy.node import Node
            from sensor_msgs.msg import Imu
            import tf2_ros
        except ImportError as exc:
            self.skipTest(f'ROS 2 Python environment not sourced: {exc}')

        os.environ['ROS_DOMAIN_ID'] = '91'
        env = os.environ.copy()

        proc = subprocess.Popen(
            ['ros2', 'launch', LAUNCH_PATH],
            env=env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            preexec_fn=os.setsid,
        )

        rclpy.init()
        node = Node('test_localization_probe')
        tf_buffer = tf2_ros.Buffer()
        tf_listener = tf2_ros.TransformListener(tf_buffer, node)

        wheel_msgs = []
        imu_msgs = []
        filtered_msgs = []

        node.create_subscription(Odometry, '/wheel/odom', wheel_msgs.append, 10)
        node.create_subscription(Imu, '/imu/data', imu_msgs.append, 10)
        node.create_subscription(Odometry, '/odometry/filtered', filtered_msgs.append, 10)

        try:
            # Wait up to 8s for initial messages and TF
            t_start = time.monotonic()
            while time.monotonic() - t_start < 8.0:
                rclpy.spin_once(node, timeout_sec=0.05)
                if len(filtered_msgs) >= 90 and len(wheel_msgs) >= 30 and len(imu_msgs) >= 30:
                    break

            self.assertGreaterEqual(len(wheel_msgs), 20, 'Missing /wheel/odom messages')
            self.assertGreaterEqual(len(imu_msgs), 20, 'Missing /imu/data messages')
            self.assertGreaterEqual(len(filtered_msgs), 60, 'Insufficient /odometry/filtered messages')

            # Verify TF resolution for odom -> base_link and odom -> imu_link
            tf_base = tf_buffer.lookup_transform(
                'odom', 'base_link', rclpy.time.Time(), timeout=Duration(seconds=2.0)
            )
            tf_imu = tf_buffer.lookup_transform(
                'odom', 'imu_link', rclpy.time.Time(), timeout=Duration(seconds=2.0)
            )
            self.assertAlmostEqual(tf_base.transform.translation.z, 0.15, places=3)
            self.assertAlmostEqual(tf_imu.transform.translation.z, 0.20, places=3)

            # Check publishing frequency (~30 Hz) over a fresh 3-second window
            filtered_msgs.clear()
            t_w0 = time.monotonic()
            while time.monotonic() - t_w0 < 3.0:
                rclpy.spin_once(node, timeout_sec=0.02)
            elapsed = time.monotonic() - t_w0
            rate_hz = len(filtered_msgs) / elapsed
            self.assertGreater(rate_hz, 25.0)
            self.assertLess(rate_hz, 35.0)

            # Check smooth yaw progression (~0.2 rad/s) and no position jumps
            def extract_yaw(msg):
                q = msg.pose.pose.orientation
                return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

            yaws = [extract_yaw(m) for m in filtered_msgs]
            unwrapped = [yaws[0]]
            for y in yaws[1:]:
                dy = math.atan2(math.sin(y - unwrapped[-1]), math.cos(y - unwrapped[-1]))
                self.assertLess(abs(dy), 0.1, f'Unexpected yaw jump: {dy:.4f} rad')
                unwrapped.append(unwrapped[-1] + dy)

            yaw_rate_est = (unwrapped[-1] - unwrapped[0]) / elapsed
            self.assertAlmostEqual(yaw_rate_est, 0.2, delta=0.05)

            for m0, m1 in zip(filtered_msgs[:-1], filtered_msgs[1:]):
                dx = m1.pose.pose.position.x - m0.pose.pose.position.x
                dy = m1.pose.pose.position.y - m0.pose.pose.position.y
                step = math.hypot(dx, dy)
                self.assertLess(step, 0.1, f'Unexpected position jump: {step:.4f} m')
        finally:
            node.destroy_node()
            rclpy.shutdown()
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGINT)
                proc.wait(timeout=5)
            except Exception:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)


if __name__ == '__main__':
    unittest.main()
