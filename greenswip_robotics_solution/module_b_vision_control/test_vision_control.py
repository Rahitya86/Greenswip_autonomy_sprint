#!/usr/bin/env python3
"""Automated unit and integration tests for Module B (Vision Control & Safety)."""

import os
import unittest

import cv2
import numpy as np
import rclpy
from std_msgs.msg import Bool

from vision_control import (
    DampedSteeringController,
    TargetDetection,
    VisionControlNode,
    detect_green_target,
    render_tracking_overlay,
)

MODULE_DIR = os.path.dirname(os.path.abspath(__file__))
SAMPLE_VIDEO = os.path.join(os.path.dirname(MODULE_DIR), 'resources', 'sample_path.mp4')


def make_synthetic_green_frame(width: int = 640, height: int = 480, cx: int = 320, cy: int = 240) -> np.ndarray:
    """Create a BGR frame with a green square centered at (cx, cy)."""
    frame = np.full((height, width, 3), 128, dtype=np.uint8)
    half = 30
    x0 = max(0, cx - half)
    x1 = min(width, cx + half)
    y0 = max(0, cy - half)
    y1 = min(height, cy + half)
    frame[y0:y1, x0:x1] = (20, 200, 20)  # Pure green in BGR -> HSV hue ~60
    return frame


class FakeVideoCapture:
    """Deterministic OpenCV VideoCapture mock for unit tests."""

    def __init__(self, frames):
        self._frames = list(frames)
        self._idx = 0
        self._opened = True

    def isOpened(self) -> bool:
        return self._opened

    def read(self):
        if self._idx < len(self._frames):
            frame = self._frames[self._idx]
            self._idx += 1
            return True, frame
        return False, None

    def release(self) -> None:
        self._opened = False


class FakeClock:
    """Deterministic monotonic clock for watchdog tests."""

    def __init__(self, start: float = 100.0):
        self.now = start

    def __call__(self) -> float:
        return self.now

    def advance(self, dt: float) -> None:
        self.now += dt


class TestDampedSteeringController(unittest.TestCase):
    """Tests 1-6: Steering direction, deadband, speed modulation, and saturation."""

    def test_1_target_centered_angular_zero(self):
        ctrl = DampedSteeringController(max_linear_vel=0.5, max_angular_vel=0.8)
        det = TargetDetection(detected=True, cx=320.0, cy=240.0, area=3600.0, image_width=640, image_height=480)
        lin, ang, err = ctrl.compute(det)
        self.assertEqual(ang, 0.0)
        self.assertAlmostEqual(err, 0.0, places=6)
        self.assertAlmostEqual(lin, 0.5, places=6)

        # Within 5% deadband (e.g. cx = 330 => |err| = 10/320 = 0.03125 <= 0.05)
        det_near = TargetDetection(detected=True, cx=330.0, cy=240.0, area=3600.0, image_width=640, image_height=480)
        lin2, ang2, _ = ctrl.compute(det_near)
        self.assertEqual(ang2, 0.0)
        self.assertAlmostEqual(lin2, 0.5, places=6)

    def test_2_target_left_positive_angular_z(self):
        ctrl = DampedSteeringController(max_linear_vel=0.5, max_angular_vel=0.8)
        det = TargetDetection(detected=True, cx=120.0, cy=240.0, area=3600.0, image_width=640, image_height=480)
        _, ang, err = ctrl.compute(det)
        self.assertLess(err, 0.0)
        self.assertGreater(ang, 0.0)

    def test_3_target_right_negative_angular_z(self):
        ctrl = DampedSteeringController(max_linear_vel=0.5, max_angular_vel=0.8)
        det = TargetDetection(detected=True, cx=520.0, cy=240.0, area=3600.0, image_width=640, image_height=480)
        _, ang, err = ctrl.compute(det)
        self.assertGreater(err, 0.0)
        self.assertLess(ang, 0.0)

    def test_4_sharp_turn_reduces_linear_velocity(self):
        ctrl = DampedSteeringController(max_linear_vel=0.5, max_angular_vel=0.8)
        centered = TargetDetection(detected=True, cx=320.0, cy=240.0, area=3600.0, image_width=640, image_height=480)
        sharp = TargetDetection(detected=True, cx=20.0, cy=240.0, area=3600.0, image_width=640, image_height=480)
        lin_center, _, _ = ctrl.compute(centered)
        for _ in range(10):
            lin_sharp, ang_sharp, _ = ctrl.compute(sharp)
        self.assertLess(lin_sharp, lin_center)
        self.assertGreater(abs(ang_sharp), 0.5)

    def test_5_max_linear_velocity_enforced(self):
        ctrl = DampedSteeringController(max_linear_vel=0.5, max_angular_vel=0.8)
        for cx in (0.0, 160.0, 320.0, 480.0, 640.0):
            det = TargetDetection(detected=True, cx=cx, cy=240.0, area=3600.0, image_width=640, image_height=480)
            lin, _, _ = ctrl.compute(det)
            self.assertGreaterEqual(lin, 0.0)
            self.assertLessEqual(lin, 0.5)

    def test_6_max_angular_velocity_enforced(self):
        ctrl = DampedSteeringController(max_linear_vel=0.5, max_angular_vel=0.8, kp_angular=5.0, smoothing_alpha=1.0)
        for cx in (0.0, 640.0):
            det = TargetDetection(detected=True, cx=cx, cy=240.0, area=3600.0, image_width=640, image_height=480)
            _, ang, _ = ctrl.compute(det)
            self.assertLessEqual(abs(ang), 0.8 + 1e-9)


class TestVisionControlNodeSafety(unittest.TestCase):
    """Tests 7-10: Manual override, 0.5s camera watchdog, EOF, and real sample_path.mp4."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        if rclpy.ok():
            rclpy.shutdown()

    def _attach_spy_publisher(self, node: VisionControlNode):
        published = []
        orig_pub = node.cmd_pub.publish

        def spy(msg):
            published.append((msg.linear.x, msg.angular.z))
            orig_pub(msg)

        node.cmd_pub.publish = spy
        return published

    def test_7_and_8_manual_override_stop_and_resume(self):
        frames = [make_synthetic_green_frame(cx=140) for _ in range(10)]
        clock = FakeClock()
        node = VisionControlNode(
            clock_fn=clock,
            video_capture_factory=lambda _: FakeVideoCapture(frames),
            enable_display=False,
        )
        published = self._attach_spy_publisher(node)
        try:
            # First autonomous frame moves robot
            node.process_frame()
            self.assertGreater(published[-1][0], 0.0)
            self.assertGreater(published[-1][1], 0.0)

            # Manual override True -> immediate zero Twist
            node.manual_override_callback(Bool(data=True))
            self.assertEqual(published[-1], (0.0, 0.0))

            # Subsequent frame processing MUST NOT overwrite manual stop
            node.process_frame()
            self.assertEqual(published[-1], (0.0, 0.0))

            # Release override -> autonomous motion resumes on next frame
            node.manual_override_callback(Bool(data=False))
            node.process_frame()
            self.assertGreater(published[-1][0], 0.0)
            self.assertGreater(published[-1][1], 0.0)
        finally:
            node.destroy_node()

    def test_9_camera_watchdog_0_5s_timeout(self):
        frames = [make_synthetic_green_frame(cx=500)]
        clock = FakeClock(start=10.0)
        node = VisionControlNode(
            clock_fn=clock,
            video_capture_factory=lambda _: FakeVideoCapture(frames),
            enable_display=False,
        )
        published = self._attach_spy_publisher(node)
        try:
            node.process_frame()
            self.assertGreater(published[-1][0], 0.0)
            self.assertLess(published[-1][1], 0.0)

            # Advance 0.40s (< 0.5s): watchdog does NOT trip yet
            clock.advance(0.40)
            count_before = len(published)
            node.watchdog_callback()
            self.assertEqual(len(published), count_before)

            # Advance another 0.11s (total 0.51s >= 0.5s): watchdog publishes zero Twist
            clock.advance(0.11)
            node.watchdog_callback()
            self.assertEqual(published[-1], (0.0, 0.0))
        finally:
            node.destroy_node()

    def test_10_video_eof_publishes_zero_twist(self):
        frames = [make_synthetic_green_frame(cx=150)]
        clock = FakeClock()
        node = VisionControlNode(
            clock_fn=clock,
            video_capture_factory=lambda _: FakeVideoCapture(frames),
            enable_display=False,
        )
        published = self._attach_spy_publisher(node)
        try:
            # Frame 1: moving
            node.process_frame()
            self.assertGreater(published[-1][0], 0.0)

            # Frame 2: EOF -> zero Twist
            node.process_frame()
            self.assertEqual(published[-1], (0.0, 0.0))

            # Subsequent ticks stay zero
            node.process_frame()
            node.watchdog_callback()
            self.assertEqual(published[-1], (0.0, 0.0))
        finally:
            node.destroy_node()

    def test_sample_path_mp4_detection_and_bounds(self):
        self.assertTrue(os.path.exists(SAMPLE_VIDEO), f'Missing sample video: {SAMPLE_VIDEO}')
        cap = cv2.VideoCapture(SAMPLE_VIDEO)
        self.assertTrue(cap.isOpened())
        ctrl = DampedSteeringController(max_linear_vel=0.5, max_angular_vel=0.8)
        detected_count = 0
        angular_vals = []
        linear_vals = []
        try:
            while True:
                ret, frame = cap.read()
                if not ret:
                    break
                det = detect_green_target(frame)
                if det.detected:
                    detected_count += 1
                lin, ang, _ = ctrl.compute(det)
                self.assertGreaterEqual(lin, 0.0)
                self.assertLessEqual(lin, 0.5)
                self.assertLessEqual(abs(ang), 0.8 + 1e-9)
                linear_vals.append(lin)
                angular_vals.append(ang)
        finally:
            cap.release()

        self.assertEqual(detected_count, 450)
        self.assertGreater(max(angular_vals), 0.2)
        self.assertLess(min(angular_vals), -0.2)
        self.assertIn(0.0, angular_vals)

    def test_render_tracking_overlay_preserves_shape(self):
        frame = make_synthetic_green_frame(cx=180, cy=240)
        det = detect_green_target(frame)
        annotated = render_tracking_overlay(frame, det, 0.35, 0.42, -0.44, 'TRACKING')
        self.assertEqual(annotated.shape, frame.shape)
        self.assertFalse(np.array_equal(annotated, frame))


if __name__ == '__main__':
    unittest.main()
