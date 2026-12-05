#!/usr/bin/env python3
"""Module C: Sequential 3-waypoint Nav2 mission commander with /pause_nav interrupt."""

import math
import threading
import time
from typing import List, Optional, Tuple

from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool


def create_pose_stamped(
    frame_id: str,
    x: float,
    y: float,
    yaw_rad: float,
    stamp,
) -> PoseStamped:
    """Create a 2D PoseStamped in the specified frame from (x, y, yaw)."""
    pose = PoseStamped()
    pose.header.frame_id = frame_id
    pose.header.stamp = stamp
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.position.z = 0.0
    half_yaw = 0.5 * yaw_rad
    pose.pose.orientation.x = 0.0
    pose.pose.orientation.y = 0.0
    pose.pose.orientation.z = math.sin(half_yaw)
    pose.pose.orientation.w = math.cos(half_yaw)
    return pose


def default_waypoints(stamp) -> List[PoseStamped]:
    """Return three sequential waypoints in the map frame suited for Ackermann turns."""
    specs: List[Tuple[float, float, float]] = [
        (2.0, 0.0, 0.0),
        (4.0, 2.0, math.pi / 2.0),
        (2.0, 4.0, math.pi),
    ]
    return [create_pose_stamped('map', x, y, yaw, stamp) for x, y, yaw in specs]


class PauseMonitorNode(Node):
    """Subscribes to /pause_nav (std_msgs/Bool) and latches mission cancellation."""

    def __init__(self) -> None:
        super().__init__('nav2_pause_monitor')
        self._lock = threading.Lock()
        self._pause_requested = False
        self._pause_latched = False
        self.sub = self.create_subscription(Bool, '/pause_nav', self._pause_cb, 10)

    def _pause_cb(self, msg: Bool) -> None:
        with self._lock:
            if msg.data:
                if not self._pause_requested:
                    self.get_logger().warn(
                        'Received /pause_nav=True: requesting immediate navigation cancellation.'
                    )
                self._pause_requested = True
                self._pause_latched = True
            else:
                self._pause_requested = False
                if self._pause_latched:
                    self.get_logger().info(
                        'Received /pause_nav=False: cancelled mission will NOT auto-restart.'
                    )

    @property
    def pause_requested(self) -> bool:
        with self._lock:
            return self._pause_requested


class AckermannMissionCommander:
    """Coordinates a 3-waypoint Nav2 mission with /pause_nav interruption.

    Supports both full Nav2 (`navigate_to_pose`) and `resources/mock_nav2_server.py`
    (`follow_waypoints` action server, which omits `navigate_to_pose` and lifecycle
    nodes such as `amcl` and `bt_navigator`).
    """

    def __init__(
        self,
        navigator: BasicNavigator,
        pause_monitor: PauseMonitorNode,
        poll_period_s: float = 0.0,
        action_mode: str = 'auto',
    ) -> None:
        self.navigator = navigator
        self.pause_monitor = pause_monitor
        self.poll_period_s = poll_period_s
        self.action_mode = action_mode
        self.resolved_mode: Optional[str] = None
        self.cancelled_by_pause = False

    def wait_for_nav2(self, timeout_s: float = 10.0, require_lifecycle: bool = False) -> bool:
        """Wait for NavigateToPose or FollowWaypoints action server (and optional Nav2 lifecycle)."""
        if require_lifecycle:
            self.navigator.waitUntilNav2Active()
            self.resolved_mode = 'navigate_to_pose'
            return True

        nav_client = getattr(self.navigator, 'nav_to_pose_client', None)
        fw_client = getattr(self.navigator, 'follow_waypoints_client', None)

        if self.action_mode in ('navigate_to_pose', 'follow_waypoints'):
            self.resolved_mode = self.action_mode
            target_client = nav_client if self.action_mode == 'navigate_to_pose' else fw_client
            if target_client is not None and hasattr(target_client, 'wait_for_server'):
                return bool(target_client.wait_for_server(timeout_sec=timeout_s))
            return True

        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if nav_client is not None and nav_client.wait_for_server(timeout_sec=0.2):
                self.resolved_mode = 'navigate_to_pose'
                self.navigator.get_logger().info('Connected to NavigateToPose action server.')
                return True
            if fw_client is not None and fw_client.wait_for_server(timeout_sec=0.2):
                self.resolved_mode = 'follow_waypoints'
                self.navigator.get_logger().info(
                    'Connected to FollowWaypoints action server (compatible with mock_nav2_server.py).'
                )
                return True

        self.navigator.get_logger().error(
            f'Neither navigate_to_pose nor follow_waypoints action server became available within {timeout_s:.1f}s.'
        )
        return False

    def _send_waypoint(self, goal: PoseStamped) -> bool:
        mode = self.resolved_mode or (
            'follow_waypoints' if self.action_mode == 'follow_waypoints' else 'navigate_to_pose'
        )
        if mode == 'follow_waypoints':
            return bool(self.navigator.followWaypoints([goal]))
        return bool(self.navigator.goToPose(goal))

    def execute_mission(self, waypoints: Optional[List[PoseStamped]] = None) -> TaskResult:
        """Execute waypoints sequentially in map frame unless paused/cancelled or failed."""
        if waypoints is None:
            waypoints = default_waypoints(self.navigator.get_clock().now().to_msg())

        total = len(waypoints)
        for idx, goal in enumerate(waypoints, start=1):
            rclpy.spin_once(self.pause_monitor, timeout_sec=0.0)
            if self.pause_monitor.pause_requested:
                self.cancelled_by_pause = True
                self.pause_monitor.get_logger().warn(
                    f'Mission paused before waypoint {idx}/{total}; aborting remaining waypoints.'
                )
                return TaskResult.CANCELED

            self.navigator.get_logger().info(
                f'Sending waypoint {idx}/{total} in frame "{goal.header.frame_id}": '
                f'x={goal.pose.position.x:.2f}, y={goal.pose.position.y:.2f}'
            )
            accepted = self._send_waypoint(goal)
            if accepted is False:
                self.navigator.get_logger().error(f'Waypoint {idx}/{total} goal was rejected.')
                return TaskResult.FAILED

            while not self.navigator.isTaskComplete():
                rclpy.spin_once(self.pause_monitor, timeout_sec=0.0)
                if self.pause_monitor.pause_requested:
                    self.cancelled_by_pause = True
                    self.pause_monitor.get_logger().warn(
                        f'Cancelling active navigation task at waypoint {idx}/{total} due to /pause_nav=True.'
                    )
                    self.navigator.cancelTask()
                    t_wait = time.monotonic()
                    while not self.navigator.isTaskComplete() and (time.monotonic() - t_wait) < 5.0:
                        rclpy.spin_once(self.pause_monitor, timeout_sec=0.05)
                    result = self.navigator.getResult()
                    if result == TaskResult.CANCELED:
                        self.navigator.get_logger().warn(
                            f'Cancellation confirmed with result: {result}. Remaining waypoints will NOT be submitted.'
                        )
                    else:
                        self.navigator.get_logger().warn(
                            f'Cancel requested; server returned {result} (mock_nav2_server.py blocks '
                            'cancel_callback during synchronous time.sleep). Aborting mission without '
                            'submitting remaining waypoints.'
                        )
                    return TaskResult.CANCELED

                feedback = self.navigator.getFeedback()
                if feedback is not None and hasattr(feedback, 'distance_remaining'):
                    self.navigator.get_logger().info(
                        f'Waypoint {idx}/{total} distance remaining: {feedback.distance_remaining:.2f} m',
                        throttle_duration_sec=2.0,
                    )
                if self.poll_period_s > 0.0:
                    time.sleep(self.poll_period_s)

            result = self.navigator.getResult()
            if result == TaskResult.SUCCEEDED:
                self.navigator.get_logger().info(f'Waypoint {idx}/{total} succeeded.')
            elif result == TaskResult.CANCELED:
                self.navigator.get_logger().warn(
                    f'Waypoint {idx}/{total} was canceled; stopping mission.'
                )
                return TaskResult.CANCELED
            else:
                self.navigator.get_logger().error(
                    f'Waypoint {idx}/{total} failed with result: {result}. Aborting mission.'
                )
                return TaskResult.FAILED

        self.navigator.get_logger().info('All 3 waypoints completed successfully!')
        return TaskResult.SUCCEEDED


def main(args=None) -> int:
    rclpy.init(args=args)
    navigator = BasicNavigator()
    pause_monitor = PauseMonitorNode()

    navigator.declare_parameter('wait_for_lifecycle', False)
    navigator.declare_parameter('server_timeout_s', 10.0)
    navigator.declare_parameter('action_mode', 'auto')
    require_lifecycle = bool(navigator.get_parameter('wait_for_lifecycle').value)
    timeout_s = float(navigator.get_parameter('server_timeout_s').value)
    action_mode = str(navigator.get_parameter('action_mode').value)

    commander = AckermannMissionCommander(navigator, pause_monitor, action_mode=action_mode)
    exit_code = 0
    try:
        if not commander.wait_for_nav2(timeout_s=timeout_s, require_lifecycle=require_lifecycle):
            return 1
        result = commander.execute_mission()
        if result != TaskResult.SUCCEEDED:
            exit_code = 1
    except KeyboardInterrupt:
        navigator.get_logger().warn('Interrupted by user; cancelling active task if any.')
        navigator.cancelTask()
        exit_code = 130
    finally:
        pause_monitor.destroy_node()
        navigator.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return exit_code


if __name__ == '__main__':
    raise SystemExit(main())
