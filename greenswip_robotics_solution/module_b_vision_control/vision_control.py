#!/usr/bin/env python3
"""Module B: Vision-based target tracking node with damping, speed modulation,
manual override, and an independent 0.5 s monotonic camera watchdog.
"""

from dataclasses import dataclass
import os
import threading
import time
from typing import Callable, Optional, Tuple

import cv2
from geometry_msgs.msg import Twist
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool


@dataclass
class TargetDetection:
    """Result of target detection in a single BGR video frame."""

    detected: bool
    cx: Optional[float] = None
    cy: Optional[float] = None
    area: float = 0.0
    image_width: int = 0
    image_height: int = 0


def detect_green_target(
    frame: np.ndarray,
    hsv_lower: Tuple[int, int, int] = (35, 60, 60),
    hsv_upper: Tuple[int, int, int] = (85, 255, 255),
    min_area: float = 300.0,
) -> TargetDetection:
    """Detect the dominant green target object in a BGR frame using HSV thresholding."""
    if frame is None or frame.size == 0:
        return TargetDetection(detected=False)

    h, w = frame.shape[:2]
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(
        hsv,
        np.array(hsv_lower, dtype=np.uint8),
        np.array(hsv_upper, dtype=np.uint8),
    )

    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return TargetDetection(detected=False, image_width=w, image_height=h)

    largest = max(contours, key=cv2.contourArea)
    area = float(cv2.contourArea(largest))
    if area < min_area:
        return TargetDetection(detected=False, area=area, image_width=w, image_height=h)

    moments = cv2.moments(largest)
    if moments['m00'] <= 0.0:
        return TargetDetection(detected=False, area=area, image_width=w, image_height=h)

    cx = float(moments['m10'] / moments['m00'])
    cy = float(moments['m01'] / moments['m00'])
    return TargetDetection(
        detected=True,
        cx=cx,
        cy=cy,
        area=area,
        image_width=w,
        image_height=h,
    )


class DampedSteeringController:
    """Computes damped Twist commands with deadband hysteresis and speed modulation."""

    def __init__(
        self,
        max_linear_vel: float = 0.5,
        max_angular_vel: float = 0.8,
        deadband_enter: float = 0.05,
        deadband_exit: float = 0.07,
        kp_angular: float = 1.2,
        smoothing_alpha: float = 0.35,
        speed_min_factor: float = 0.25,
        speed_turn_gain: float = 0.75,
    ) -> None:
        self.max_linear_vel = float(max_linear_vel)
        self.max_angular_vel = float(max_angular_vel)
        self.deadband_enter = float(deadband_enter)
        self.deadband_exit = max(float(deadband_exit), float(deadband_enter))
        self.kp_angular = float(kp_angular)
        self.smoothing_alpha = float(np.clip(smoothing_alpha, 0.0, 1.0))
        self.speed_min_factor = float(np.clip(speed_min_factor, 0.0, 1.0))
        self.speed_turn_gain = float(np.clip(speed_turn_gain, 0.0, 1.0))

        self._prev_angular = 0.0
        self._in_deadband = True

    def reset(self) -> None:
        """Reset smoothing filter and deadband hysteresis state."""
        self._prev_angular = 0.0
        self._in_deadband = True

    @staticmethod
    def normalized_error(cx: float, image_width: int) -> float:
        """Compute normalized horizontal error in [-1.0, 1.0]."""
        if image_width <= 0:
            return 0.0
        center_x = image_width / 2.0
        return float(np.clip((cx - center_x) / center_x, -1.0, 1.0))

    def compute(self, detection: TargetDetection) -> Tuple[float, float, float]:
        """Return (linear_x, angular_z, normalized_error) for the current detection."""
        if not detection.detected or detection.cx is None or detection.image_width <= 0:
            self.reset()
            return 0.0, 0.0, 0.0

        norm_err = self.normalized_error(detection.cx, detection.image_width)
        abs_err = abs(norm_err)

        # Hysteresis deadband prevents oscillation right on the deadband boundary.
        if self._in_deadband:
            if abs_err > self.deadband_exit:
                self._in_deadband = False
        else:
            if abs_err <= self.deadband_enter:
                self._in_deadband = True

        if self._in_deadband:
            self._prev_angular = 0.0
            angular_z = 0.0
        else:
            # ROS REP-103: target left of center (norm_err < 0) => +angular.z (CCW).
            raw_angular = -self.kp_angular * norm_err
            raw_angular = float(np.clip(raw_angular, -self.max_angular_vel, self.max_angular_vel))
            smoothed = (
                self.smoothing_alpha * raw_angular
                + (1.0 - self.smoothing_alpha) * self._prev_angular
            )
            angular_z = float(np.clip(smoothed, -self.max_angular_vel, self.max_angular_vel))
            self._prev_angular = angular_z

        # Automatically reduce forward speed during sharp turns.
        turn_ratio = abs(angular_z) / self.max_angular_vel if self.max_angular_vel > 0.0 else 0.0
        speed_scale = max(self.speed_min_factor, 1.0 - self.speed_turn_gain * turn_ratio)
        linear_x = float(np.clip(self.max_linear_vel * speed_scale, 0.0, self.max_linear_vel))
        return linear_x, angular_z, norm_err


def render_tracking_overlay(
    frame: np.ndarray,
    detection: TargetDetection,
    linear_x: float,
    angular_z: float,
    norm_err: float,
    status_text: str,
    deadband_enter: float = 0.05,
) -> np.ndarray:
    """Draw target tracking, deadband guides, and velocity HUD onto a copy of frame."""
    annotated = frame.copy()
    h, w = annotated.shape[:2]
    cx_img = w // 2
    db_px = int(deadband_enter * cx_img)

    # Center guide and deadband zone lines
    cv2.line(annotated, (cx_img, 0), (cx_img, h), (200, 200, 200), 1)
    cv2.line(annotated, (cx_img - db_px, 0), (cx_img - db_px, h), (255, 255, 0), 1)
    cv2.line(annotated, (cx_img + db_px, 0), (cx_img + db_px, h), (255, 255, 0), 1)

    if detection.detected and detection.cx is not None and detection.cy is not None:
        tx, ty = int(round(detection.cx)), int(round(detection.cy))
        cv2.circle(annotated, (tx, ty), 8, (0, 255, 0), -1)
        cv2.circle(annotated, (tx, ty), 14, (0, 255, 0), 2)
        cv2.arrowedLine(annotated, (cx_img, ty), (tx, ty), (0, 200, 255), 2, tipLength=0.2)

    # Top status HUD bar
    cv2.rectangle(annotated, (0, 0), (w, 56), (20, 20, 20), -1)
    status_color = (0, 255, 0) if status_text == 'TRACKING' else (0, 200, 255)
    if status_text in ('MANUAL OVERRIDE', 'WATCHDOG STOP', 'VIDEO EOF', 'TARGET LOST'):
        status_color = (0, 0, 255)
    cv2.putText(
        annotated,
        f'STATE: {status_text}',
        (10, 22),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        status_color,
        2,
    )
    cv2.putText(
        annotated,
        f'v={linear_x:.2f} m/s | w={angular_z:+.2f} rad/s | err={norm_err:+.2f}',
        (10, 46),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        (255, 255, 255),
        1,
    )
    return annotated


def resolve_video_path(video_path: str) -> str:
    """Resolve video_path from CWD or fallback to ../resources/<basename>."""
    if os.path.isabs(video_path) or os.path.exists(video_path):
        return video_path
    module_dir = os.path.dirname(os.path.abspath(__file__))
    solution_root = os.path.dirname(module_dir)
    candidate = os.path.join(solution_root, 'resources', os.path.basename(video_path))
    if os.path.exists(candidate):
        return candidate
    return video_path


class VisionControlNode(Node):
    """ROS 2 node tracking the target in video and publishing damped /cmd_vel."""

    def __init__(
        self,
        clock_fn: Callable[[], float] = time.monotonic,
        video_capture_factory: Optional[Callable[[str], cv2.VideoCapture]] = None,
        enable_display: Optional[bool] = None,
    ) -> None:
        super().__init__('vision_control_node')
        default_video = os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
            'resources',
            'sample_path.mp4',
        )
        self.declare_parameter('video_path', default_video)
        self.declare_parameter('max_linear_vel', 0.5)
        self.declare_parameter('max_angular_vel', 0.8)
        self.declare_parameter('deadband_enter', 0.05)
        self.declare_parameter('deadband_exit', 0.07)
        self.declare_parameter('kp_angular', 1.2)
        self.declare_parameter('smoothing_alpha', 0.35)
        self.declare_parameter('speed_min_factor', 0.25)
        self.declare_parameter('speed_turn_gain', 0.75)
        self.declare_parameter('watchdog_timeout', 0.46)
        self.declare_parameter('min_contour_area', 300.0)
        self.declare_parameter('frame_rate_hz', 30.0)
        self.declare_parameter('show_display', True)
        self.declare_parameter('display_video', True)

        self._now = clock_fn
        self._state_lock = threading.Lock()
        self._display_lock = threading.Lock()
        self._manual_override = False
        self._watchdog_tripped = False
        self._eof_reached = False
        self._last_frame_time = self._now()
        self._last_frame: Optional[np.ndarray] = None
        self._latest_display_frame: Optional[np.ndarray] = None

        self.watchdog_timeout = float(self.get_parameter('watchdog_timeout').value)
        self.min_contour_area = float(self.get_parameter('min_contour_area').value)
        frame_rate = max(1.0, float(self.get_parameter('frame_rate_hz').value))
        if enable_display is not None:
            self.show_display = bool(enable_display)
        else:
            self.show_display = bool(
                self.get_parameter('show_display').value
                and self.get_parameter('display_video').value
            )
        if self.show_display and not os.environ.get('DISPLAY'):
            self.get_logger().warn('DISPLAY environment variable is unset; disabling cv2.imshow() window.')
            self.show_display = False
        self._window_name = 'GreenSwip Vision Control'

        self.controller = DampedSteeringController(
            max_linear_vel=float(self.get_parameter('max_linear_vel').value),
            max_angular_vel=float(self.get_parameter('max_angular_vel').value),
            deadband_enter=float(self.get_parameter('deadband_enter').value),
            deadband_exit=float(self.get_parameter('deadband_exit').value),
            kp_angular=float(self.get_parameter('kp_angular').value),
            smoothing_alpha=float(self.get_parameter('smoothing_alpha').value),
            speed_min_factor=float(self.get_parameter('speed_min_factor').value),
            speed_turn_gain=float(self.get_parameter('speed_turn_gain').value),
        )

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.debug_img_pub = self.create_publisher(Image, '/vision_control/debug_image', 10)
        # Keep frame processing mutually exclusive so a slow/stalled frame read
        # occupies at most one worker thread and cannot starve watchdog/override.
        self._frame_cb_group = MutuallyExclusiveCallbackGroup()
        self._safety_cb_group = ReentrantCallbackGroup()

        self.override_sub = self.create_subscription(
            Bool,
            '/manual_override',
            self.manual_override_callback,
            10,
            callback_group=self._safety_cb_group,
        )

        video_param = str(self.get_parameter('video_path').value)
        self.video_path = resolve_video_path(video_param)
        cap_factory = video_capture_factory or cv2.VideoCapture
        self.cap = cap_factory(self.video_path)
        if not self.cap.isOpened():
            self.get_logger().error(f'Failed to open video source: {self.video_path}')
        else:
            self.get_logger().info(f'Opened video source: {self.video_path}')

        self.frame_timer = self.create_timer(
            1.0 / frame_rate,
            self.process_frame,
            callback_group=self._frame_cb_group,
        )
        # Independent 50 Hz watchdog timer guarantees stop within 0.50 s even if CV blocks.
        self.watchdog_timer = self.create_timer(
            0.02,
            self.watchdog_callback,
            callback_group=self._safety_cb_group,
        )

    @staticmethod
    def _zero_twist() -> Twist:
        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.angular.z = 0.0
        return cmd

    def _publish_zero(self) -> None:
        self.cmd_pub.publish(self._zero_twist())

    def manual_override_callback(self, msg: Bool) -> None:
        """Immediately halt autonomous commands when manual override is True."""
        with self._state_lock:
            active = bool(msg.data)
            prev = self._manual_override
            self._manual_override = active
            if active:
                self.controller.reset()
                self._publish_zero()
                if not prev:
                    self.get_logger().warn('Manual override ACTIVE (/manual_override=True): stopping robot.')
            elif prev:
                self.get_logger().info('Manual override RELEASED (/manual_override=False): resuming autonomous control.')

    def watchdog_callback(self) -> None:
        """Monitor monotonic time since last valid frame and enforce safety stop."""
        with self._state_lock:
            if self._eof_reached:
                self.controller.reset()
                self._publish_zero()
                return
            elapsed = self._now() - self._last_frame_time
            if elapsed >= self.watchdog_timeout:
                if not self._watchdog_tripped:
                    self._watchdog_tripped = True
                    self.get_logger().error(
                        f'Camera watchdog triggered: no new frame for {elapsed:.3f}s (>= {self.watchdog_timeout:.2f}s). Publishing zero velocity.'
                    )
                self.controller.reset()
                self._publish_zero()
            elif self._manual_override:
                self._publish_zero()

    def _publish_debug_view(
        self,
        frame: np.ndarray,
        detection: TargetDetection,
        linear_x: float,
        angular_z: float,
        norm_err: float,
        status_text: str,
    ) -> None:
        """Render HUD overlay, publish /vision_control/debug_image, and update cv2 window."""
        annotated = render_tracking_overlay(
            frame=frame,
            detection=detection,
            linear_x=linear_x,
            angular_z=angular_z,
            norm_err=norm_err,
            status_text=status_text,
            deadband_enter=self.controller.deadband_enter,
        )
        if self.debug_img_pub.get_subscription_count() > 0:
            img_msg = Image()
            img_msg.header.stamp = self.get_clock().now().to_msg()
            img_msg.header.frame_id = 'camera_link'
            img_msg.height, img_msg.width = annotated.shape[:2]
            img_msg.encoding = 'bgr8'
            img_msg.is_bigendian = 0
            img_msg.step = int(annotated.shape[1] * annotated.shape[2])
            img_msg.data = annotated.tobytes()
            self.debug_img_pub.publish(img_msg)

        if self.show_display:
            with self._display_lock:
                self._latest_display_frame = annotated

    def get_latest_display_frame(self) -> Optional[np.ndarray]:
        """Return a copy of the latest annotated frame for main-thread GUI rendering."""
        with self._display_lock:
            if self._latest_display_frame is None:
                return None
            return self._latest_display_frame.copy()

    def process_frame(self) -> None:
        """Acquire a frame, run target tracking, and publish damped velocity if safe."""
        if not self.cap.isOpened():
            with self._state_lock:
                self._publish_zero()
            return

        ret, frame = self.cap.read()
        if not ret or frame is None:
            with self._state_lock:
                if not self._eof_reached:
                    self._eof_reached = True
                    self.get_logger().warn('Video EOF reached: stopping robot and publishing zero velocity.')
                self.controller.reset()
                self._publish_zero()
                last_frame = self._last_frame
            if last_frame is not None:
                self._publish_debug_view(
                    last_frame, TargetDetection(detected=False), 0.0, 0.0, 0.0, 'VIDEO EOF'
                )
            return

        # Compute detection outside the state lock so slow CV processing does not block watchdog/override.
        detection = detect_green_target(frame, min_area=self.min_contour_area)

        with self._state_lock:
            self._last_frame = frame
            self._last_frame_time = self._now()
            if self._watchdog_tripped:
                self._watchdog_tripped = False
                self.get_logger().info('Camera feed recovered: clearing watchdog state.')

            # Never overwrite an active manual stop or EOF stop.
            if self._manual_override or self._eof_reached:
                self.controller.reset()
                self._publish_zero()
                linear_x, angular_z, norm_err = 0.0, 0.0, 0.0
                status_text = 'MANUAL OVERRIDE' if self._manual_override else 'VIDEO EOF'
            else:
                linear_x, angular_z, norm_err = self.controller.compute(detection)
                cmd = Twist()
                cmd.linear.x = float(linear_x)
                cmd.angular.z = float(angular_z)
                self.cmd_pub.publish(cmd)
                if not detection.detected:
                    status_text = 'TARGET LOST'
                elif angular_z == 0.0:
                    status_text = 'DEADBAND'
                else:
                    status_text = 'TRACKING'

        self._publish_debug_view(frame, detection, linear_x, angular_z, norm_err, status_text)

    def destroy_node(self) -> bool:
        """Publish final zero Twist, release video capture, and close display windows."""
        try:
            self._publish_zero()
        except Exception:
            pass
        if hasattr(self, 'cap') and self.cap is not None:
            self.cap.release()
        if getattr(self, 'show_display', False):
            try:
                cv2.destroyAllWindows()
            except cv2.error:
                pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VisionControlNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)

    if node.show_display:
        spin_thread = threading.Thread(target=executor.spin, daemon=True)
        spin_thread.start()
        try:
            while rclpy.ok():
                frame = node.get_latest_display_frame()
                if frame is not None:
                    try:
                        cv2.imshow(node._window_name, frame)
                        key = cv2.waitKey(15) & 0xFF
                        if key == ord('q'):
                            node.get_logger().info("Received 'q' in display window; shutting down.")
                            break
                    except cv2.error as exc:
                        node.get_logger().warn(f'OpenCV display unavailable ({exc}); disabling GUI.')
                        node.show_display = False
                        break
                else:
                    time.sleep(0.015)
        except KeyboardInterrupt:
            pass
        finally:
            executor.shutdown()
            spin_thread.join(timeout=2.0)
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    else:
        try:
            executor.spin()
        except KeyboardInterrupt:
            pass
        finally:
            executor.shutdown()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
