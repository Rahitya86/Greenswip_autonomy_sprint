#!/usr/bin/env python3
"""Automated tests for Module C (Nav2 Ackermann Config & Mission Commander)."""

import ast
import os
import signal
import subprocess
import threading
import time
import unittest

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowWaypoints, NavigateToPose
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool
import yaml

from nav2_commander_task import (
    AckermannMissionCommander,
    PauseMonitorNode,
    default_waypoints,
)

MODULE_DIR = os.path.dirname(os.path.abspath(__file__))
NAV2_PARAMS_PATH = os.path.join(MODULE_DIR, 'nav2_params.yaml')


class TestNav2AckermannParams(unittest.TestCase):
    """Static and live-server verification of nav2_params.yaml for Ackermann kinematics."""

    @classmethod
    def setUpClass(cls):
        with open(NAV2_PARAMS_PATH, 'r', encoding='utf-8') as f:
            cls.params = yaml.safe_load(f)

    def test_regulated_pure_pursuit_ackermann_settings(self):
        ctrl = self.params['controller_server']['ros__parameters']
        rpp = ctrl['FollowPath']
        self.assertEqual(
            rpp['plugin'],
            'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
        )
        self.assertFalse(rpp['use_rotate_to_heading'])
        self.assertFalse(rpp['allow_reversing'])
        self.assertAlmostEqual(rpp['regulated_linear_scaling_min_radius'], 1.2)
        self.assertTrue(rpp['use_regulated_linear_velocity_scaling'])
        self.assertTrue(rpp['use_collision_detection'])
        self.assertLessEqual(rpp['min_lookahead_dist'], rpp['lookahead_dist'])
        self.assertLessEqual(rpp['lookahead_dist'], rpp['max_lookahead_dist'])

    def test_smac_hybrid_astar_settings(self):
        planner = self.params['planner_server']['ros__parameters']['GridBased']
        self.assertEqual(planner['plugin'], 'nav2_smac_planner/SmacPlannerHybrid')
        self.assertEqual(planner['motion_model_for_search'], 'DUBIN')
        self.assertAlmostEqual(planner['minimum_turning_radius'], 1.2)
        self.assertFalse(planner['allow_unknown'])
        self.assertGreaterEqual(planner['angle_quantization_bins'], 36)

    def test_exact_rectangular_footprint_no_circular_radius(self):
        expected = [[0.4, 0.3], [0.4, -0.3], [-0.4, -0.3], [-0.4, 0.3]]
        for map_name in ('local_costmap', 'global_costmap'):
            cm = self.params[map_name][map_name]['ros__parameters']
            self.assertNotIn('robot_radius', cm)
            parsed = ast.literal_eval(cm['footprint'])
            self.assertEqual(parsed, expected)
            self.assertGreater(cm['inflation_layer']['inflation_radius'], 0.3)

    def test_behavior_server_disables_spin(self):
        behaviors = self.params['behavior_server']['ros__parameters']['behavior_plugins']
        self.assertNotIn('spin', behaviors)

    def test_real_nav2_servers_configure_with_params(self):
        """Verify ROS 2 Humble controller_server and planner_server configure cleanly."""
        env = os.environ.copy()
        ctrl_proc = subprocess.Popen(
            [
                'ros2', 'run', 'nav2_controller', 'controller_server',
                '--ros-args', '--params-file', NAV2_PARAMS_PATH,
            ],
            env=env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            preexec_fn=os.setsid,
        )
        plan_proc = subprocess.Popen(
            [
                'ros2', 'run', 'nav2_planner', 'planner_server',
                '--ros-args', '--params-file', NAV2_PARAMS_PATH,
            ],
            env=env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            preexec_fn=os.setsid,
        )
        try:
            time.sleep(2.0)
            cfg_ctrl = subprocess.check_output(
                ['ros2', 'lifecycle', 'set', '/controller_server', 'configure'],
                env=env, text=True, timeout=8,
            )
            cfg_plan = subprocess.check_output(
                ['ros2', 'lifecycle', 'set', '/planner_server', 'configure'],
                env=env, text=True, timeout=8,
            )
            self.assertIn('Transitioning successful', cfg_ctrl)
            self.assertIn('Transitioning successful', cfg_plan)

            out_ctrl = subprocess.check_output(
                ['ros2', 'param', 'get', '/controller_server', 'FollowPath.use_rotate_to_heading'],
                env=env, text=True, timeout=5,
            )
            out_plan = subprocess.check_output(
                ['ros2', 'param', 'get', '/planner_server', 'GridBased.motion_model_for_search'],
                env=env, text=True, timeout=5,
            )
            out_rad = subprocess.check_output(
                ['ros2', 'param', 'get', '/planner_server', 'GridBased.minimum_turning_radius'],
                env=env, text=True, timeout=5,
            )
            self.assertIn('False', out_ctrl)
            self.assertIn('DUBIN', out_plan)
            self.assertIn('1.2', out_rad)
        finally:
            for p in (ctrl_proc, plan_proc):
                try:
                    os.killpg(os.getpgid(p.pid), signal.SIGINT)
                    p.wait(timeout=3)
                except Exception:
                    os.killpg(os.getpgid(p.pid), signal.SIGKILL)


class _MockLogger:
    def __init__(self):
        self.messages = []

    def info(self, msg, **_kwargs):
        self.messages.append(('INFO', msg))

    def warn(self, msg, **_kwargs):
        self.messages.append(('WARN', msg))

    def error(self, msg, **_kwargs):
        self.messages.append(('ERROR', msg))


class _FakeClock:
    def now(self):
        class _Now:
            @staticmethod
            def to_msg():
                return PoseStamped().header.stamp
        return _Now()


class _FakeNavigator:
    """In-memory BasicNavigator stand-in for deterministic commander logic unit tests."""

    def __init__(self, outcomes=None, ticks_per_goal=3):
        self.outcomes = list(outcomes or [TaskResult.SUCCEEDED] * 3)
        self.ticks_per_goal = ticks_per_goal
        self.submitted_goals = []
        self.cancel_called = 0
        self._tick = 0
        self._active_idx = -1
        self._canceled = False
        self._logger = _MockLogger()
        self._clock = _FakeClock()

    def get_logger(self):
        return self._logger

    def get_clock(self):
        return self._clock

    def goToPose(self, pose):
        self.submitted_goals.append(pose)
        self._active_idx += 1
        self._tick = 0
        self._canceled = False
        return True

    def followWaypoints(self, poses):
        for p in poses:
            self.submitted_goals.append(p)
        self._active_idx += 1
        self._tick = 0
        self._canceled = False
        return True

    def isTaskComplete(self):
        if self._canceled:
            return True
        self._tick += 1
        return self._tick >= self.ticks_per_goal

    def getFeedback(self):
        return None

    def cancelTask(self):
        self.cancel_called += 1
        self._canceled = True

    def getResult(self):
        if self._canceled:
            return TaskResult.CANCELED
        return self.outcomes[self._active_idx]


class _TestNav2ActionServer(Node):
    """Test-harness ActionServer supporting both NavigateToPose and FollowWaypoints."""

    def __init__(self, step_delay_s: float = 0.04, total_steps: int = 5):
        super().__init__('test_nav2_action_server')
        self.step_delay_s = step_delay_s
        self.total_steps = total_steps
        self.received_goals = []
        self.canceled_goals = 0
        self._nav_server = ActionServer(
            self,
            NavigateToPose,
            'navigate_to_pose',
            execute_callback=self._execute_nav_cb,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
        )
        self._fw_server = ActionServer(
            self,
            FollowWaypoints,
            'follow_waypoints',
            execute_callback=self._execute_fw_cb,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
        )

    def _execute_nav_cb(self, goal_handle):
        self.received_goals.append(goal_handle.request.pose)
        for step in range(self.total_steps):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.canceled_goals += 1
                return NavigateToPose.Result()
            fb = NavigateToPose.Feedback()
            fb.distance_remaining = float(self.total_steps - step) * 0.25
            goal_handle.publish_feedback(fb)
            time.sleep(self.step_delay_s)
        goal_handle.succeed()
        return NavigateToPose.Result()

    def _execute_fw_cb(self, goal_handle):
        for pose in goal_handle.request.poses:
            self.received_goals.append(pose)
            for _ in range(self.total_steps):
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    self.canceled_goals += 1
                    return FollowWaypoints.Result()
                time.sleep(self.step_delay_s)
        goal_handle.succeed()
        return FollowWaypoints.Result()


class TestAckermannMissionCommander(unittest.TestCase):
    """Unit and live ROS 2 action tests for nav2_commander_task.py."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        if rclpy.ok():
            rclpy.shutdown()

    def test_sequential_three_waypoints_succeed(self):
        pause_node = PauseMonitorNode()
        nav = _FakeNavigator()
        cmd = AckermannMissionCommander(nav, pause_node, poll_period_s=0.0)
        try:
            wps = default_waypoints(nav.get_clock().now().to_msg())
            self.assertEqual(len(wps), 3)
            self.assertTrue(all(wp.header.frame_id == 'map' for wp in wps))
            res = cmd.execute_mission(wps)
            self.assertEqual(res, TaskResult.SUCCEEDED)
            self.assertEqual(len(nav.submitted_goals), 3)
        finally:
            pause_node.destroy_node()

    def test_failed_waypoint_aborts_mission(self):
        pause_node = PauseMonitorNode()
        nav = _FakeNavigator(outcomes=[TaskResult.SUCCEEDED, TaskResult.FAILED, TaskResult.SUCCEEDED])
        cmd = AckermannMissionCommander(nav, pause_node, poll_period_s=0.0)
        try:
            res = cmd.execute_mission()
            self.assertEqual(res, TaskResult.FAILED)
            self.assertEqual(len(nav.submitted_goals), 2)
        finally:
            pause_node.destroy_node()

    def test_pause_nav_cancels_and_does_not_continue_or_autorestart(self):
        pause_node = PauseMonitorNode()
        nav = _FakeNavigator(ticks_per_goal=5)
        cmd = AckermannMissionCommander(nav, pause_node, poll_period_s=0.0)
        try:
            pause_node._pause_cb(Bool(data=True))
            res = cmd.execute_mission()
            self.assertEqual(res, TaskResult.CANCELED)
            self.assertEqual(len(nav.submitted_goals), 0)

            pause_node._pause_cb(Bool(data=False))
            self.assertFalse(pause_node.pause_requested)
            self.assertTrue(cmd.cancelled_by_pause)
        finally:
            pause_node.destroy_node()

    def test_live_basic_navigator_three_waypoints_and_pause_cancel(self):
        server = _TestNav2ActionServer(step_delay_s=0.04, total_steps=5)
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(server)
        spin_thread = threading.Thread(target=executor.spin, daemon=True)
        spin_thread.start()

        nav = BasicNavigator()
        pause_node = PauseMonitorNode()
        pub_node = Node('test_pause_publisher')
        pause_pub = pub_node.create_publisher(Bool, '/pause_nav', 10)
        try:
            cmd = AckermannMissionCommander(nav, pause_node, poll_period_s=0.0, action_mode='follow_waypoints')
            self.assertTrue(cmd.wait_for_nav2(timeout_s=5.0, require_lifecycle=False))
            res_ok = cmd.execute_mission()
            self.assertEqual(res_ok, TaskResult.SUCCEEDED)
            self.assertEqual(len(server.received_goals), 3)

            server.received_goals.clear()
            server.total_steps = 40
            cmd2 = AckermannMissionCommander(nav, pause_node, poll_period_s=0.0, action_mode='follow_waypoints')

            def trigger_pause():
                time.sleep(0.25)
                pause_pub.publish(Bool(data=True))
                rclpy.spin_once(pub_node, timeout_sec=0.05)

            t = threading.Thread(target=trigger_pause, daemon=True)
            t.start()
            res_cancel = cmd2.execute_mission()
            t.join(timeout=2.0)

            self.assertEqual(res_cancel, TaskResult.CANCELED)
            self.assertEqual(len(server.received_goals), 1)
            self.assertEqual(server.canceled_goals, 1)
        finally:
            pub_node.destroy_node()
            pause_node.destroy_node()
            nav.destroy_node()
            executor.shutdown()
            server.destroy_node()
            spin_thread.join(timeout=2.0)


if __name__ == '__main__':
    unittest.main()
