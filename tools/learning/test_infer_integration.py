"""Phase 5 mock and simulation integration tests for tools.learning.infer.

Validates RobotControllerBridge connected to the real frozen G1_23_ArmController
and Inspire_Controller_DFX classes (with mocked DDS channels), reusing their
motion limits, watchdogs, arm-stop-blocks-DFX coupling, and hold-on-stop.
"""
import types
import unittest
from unittest.mock import patch
import time

import numpy as np

from teleop.robot_control import robot_arm, robot_hand_inspire
from tools.learning.data import NAMES
from tools.learning.guard import ActionGate
from tools.learning.infer import REAL_AUTONOMOUS_EXECUTION_ENABLED, RobotControllerBridge


class FakePublisher:
    def __init__(self, topic, msg_type):
        self.topic = topic
        self.msg_type = msg_type
        self.written = []
        self.closed = False
        self.fail_writes = False

    def Init(self):
        return 0

    def Write(self, msg):
        if self.fail_writes:
            return False
        self.written.append(msg)
        return True

    def Close(self):
        self.closed = True


class FakeArmSubscriber:
    def __init__(self, topic, msg_type):
        self.topic = topic
        self.closed = False
        self.fresh = True
        self.q = np.zeros(robot_arm.G1_23_Num_Motors, dtype=np.float64)

    def Init(self):
        return 0

    def Read(self, timeout=None):
        time.sleep(0.002 if self.fresh else (timeout or 0.002))
        if not self.fresh:
            return None
        motors = [types.SimpleNamespace(q=float(v), dq=0.0) for v in self.q]
        return types.SimpleNamespace(mode_machine=5, motor_state=motors)

    def Close(self):
        self.closed = True


class FakeHandSubscriber:
    def __init__(self, topic, msg_type):
        self.topic = topic
        self.callback = None
        self.closed = False

    def Init(self, callback, queue_len=10):
        self.callback = callback
        self.emit()
        return 0

    def emit(self, values=None, lost=0):
        vals = [0.8] * 12 if values is None else values
        msg = types.SimpleNamespace(
            states=[types.SimpleNamespace(q=float(v), lost=lost) for v in vals]
        )
        if self.callback is not None:
            self.callback(msg)

    def Close(self):
        self.closed = True


class InferPhase5IntegrationTest(unittest.TestCase):
    def _make_bridge(self, watchdog_timeout=0.25):
        arm_pubs = []
        hand_pubs = []
        arm_subs = []
        hand_subs = []

        def make_arm_pub(topic, msg_type):
            p = FakePublisher(topic, msg_type)
            arm_pubs.append(p)
            return p

        def make_hand_pub(topic, msg_type):
            p = FakePublisher(topic, msg_type)
            hand_pubs.append(p)
            return p

        def make_arm_sub(topic, msg_type):
            s = FakeArmSubscriber(topic, msg_type)
            arm_subs.append(s)
            return s

        def make_hand_sub(topic, msg_type):
            s = FakeHandSubscriber(topic, msg_type)
            hand_subs.append(s)
            return s

        patches = [
            patch.object(robot_arm, "ChannelPublisher", side_effect=make_arm_pub),
            patch.object(robot_arm, "ChannelSubscriber", side_effect=make_arm_sub),
            patch.object(robot_hand_inspire, "ChannelPublisher", side_effect=make_hand_pub),
            patch.object(robot_hand_inspire, "ChannelSubscriber", side_effect=make_hand_sub),
        ]
        for p in patches:
            p.start()
            self.addCleanup(p.stop)

        bridge = RobotControllerBridge(
            arm_topic="rt/arm_sdk",
            simulation_mode=False,
            watchdog_timeout=watchdog_timeout,
            arm_cls=robot_arm.G1_23_ArmController,
            hand_cls=robot_hand_inspire.Inspire_Controller_DFX,
            arm_limits=robot_arm.G1_23_ARM_POSITION_LIMITS,
        )
        self.addCleanup(bridge.safe_stop)
        return bridge, arm_pubs[0], hand_pubs[0], arm_subs[0], hand_subs[0]

    def test_real_autonomous_execution_disabled_by_default(self):
        self.assertFalse(REAL_AUTONOMOUS_EXECUTION_ENABLED)

    def test_closed_loop_action_gate_and_controller_limits(self):
        bridge, arm_pub, hand_pub, _arm_sub, hand_sub = self._make_bridge(watchdog_timeout=0.5)
        stops = []
        gate = ActionGate(
            send=bridge.send,
            stop=lambda: (stops.append(True), bridge.safe_stop()),
            timeout_s=0.5,
        )
        # Valid 22-channel action (10 arm rad + 12 DFX normalized [0, 1])
        action = [0.1, 0.05, 0.0, 0.2, 0.0, 0.1, -0.05, 0.0, 0.2, 0.0] + [0.6] * 6 + [0.7] * 6
        hand_sub.emit()
        gate.submit(action, time.monotonic())
        time.sleep(0.03)

        self.assertEqual(len(stops), 0)
        self.assertGreater(len(arm_pub.written), 0)
        self.assertEqual(len(hand_pub.written), 1)
        # Verify arm controller preserved kp/kd/mode/mode_machine/arm_sdk enable flag
        last_arm_cmd = arm_pub.written[-1]
        self.assertEqual(last_arm_cmd.mode_machine, 5)
        self.assertEqual(last_arm_cmd.motor_cmd[robot_arm.G1_23_JointIndex.kNotUsedJoint0].q, 1.0)
        self.assertEqual(last_arm_cmd.motor_cmd[robot_arm.G1_23_JointArmIndex.kLeftShoulderPitch].mode, 1)
        self.assertGreater(last_arm_cmd.motor_cmd[robot_arm.G1_23_JointArmIndex.kLeftShoulderPitch].kp, 0.0)
        for cmd in last_arm_cmd.motor_cmd[:15]:
            self.assertEqual((cmd.mode, cmd.q, cmd.kp, cmd.kd), (0, 0.0, 0.0, 0.0))
        # Verify hand controller wired left (6..11) and right (0..5) normalized targets
        last_hand_cmd = hand_pub.written[-1]
        self.assertAlmostEqual(last_hand_cmd.cmds[6].q, 0.6)
        self.assertAlmostEqual(last_hand_cmd.cmds[0].q, 0.7)

        # Trigger safe stop: confirms hold_current_position and closes both controllers
        bridge.safe_stop()
        self.assertTrue(bridge.stopped)
        self.assertTrue(bridge.hold_confirmed)
        self.assertTrue(bridge.arm_ctrl._stop_event.is_set())
        self.assertTrue(bridge.hand_ctrl._stop_event.is_set())
        self.assertTrue(arm_pub.closed)
        self.assertTrue(hand_pub.closed)

    def test_fault_trips_action_gate_and_blocks_further_writes(self):
        bridge, _arm_pub, hand_pub, _arm_sub, _hand_sub = self._make_bridge(watchdog_timeout=0.5)
        stops = []
        gate = ActionGate(
            send=bridge.send,
            stop=lambda: (stops.append(True), bridge.safe_stop()),
            timeout_s=0.5,
        )
        # Out-of-range arm target trips ActionGate and triggers safe_stop
        bad_action = [9.0] + [0.0] * 9 + [0.7] * 12
        with self.assertRaises(ValueError):
            gate.submit(bad_action, time.monotonic())
        self.assertEqual(len(stops), 1)
        self.assertTrue(bridge.stopped)
        self.assertTrue(bridge.hold_confirmed)
        self.assertEqual(len(hand_pub.written), 0)

    def test_arm_stop_event_blocks_dfx_writes(self):
        bridge, _arm_pub, hand_pub, _arm_sub, _hand_sub = self._make_bridge(watchdog_timeout=0.5)
        # Simulate arm controller stop/fault
        bridge.arm_ctrl._stop_event.set()
        named = dict(zip(NAMES, [0.0] * 10 + [0.5] * 12))
        with self.assertRaises(RuntimeError):
            bridge.send(named)
        self.assertEqual(len(hand_pub.written), 0)
        self.assertTrue(bridge.hand_ctrl._stop_event.is_set())


    def test_feedback_and_target_timeouts_stop_both_controllers(self):
        for stale_feedback in (True, False):
            with self.subTest(stale_feedback=stale_feedback):
                bridge, _arm_pub, hand_pub, arm_sub, _hand_sub = self._make_bridge(watchdog_timeout=0.2)
                named = dict(zip(NAMES, [0.0] * 10 + [0.5] * 12))
                if stale_feedback:
                    arm_sub.fresh = False
                else:
                    bridge.send(named)
                self.assertTrue(bridge.arm_ctrl._stop_event.wait(1.0))
                self.assertTrue(bridge.hand_ctrl._stop_event.wait(1.0))
                with self.assertRaisesRegex(RuntimeError, "watchdog"):
                    bridge.send(named)
                self.assertEqual(len(hand_pub.written), 0 if stale_feedback else 1)
                self.assertTrue(hand_pub.closed)

    def test_failed_hand_write_stops_bridge_immediately(self):
        bridge, arm_pub, hand_pub, _arm_sub, _hand_sub = self._make_bridge(watchdog_timeout=0.5)
        hand_pub.fail_writes = True
        named = dict(zip(NAMES, [0.0] * 10 + [0.5] * 12))
        with self.assertRaisesRegex(RuntimeError, "Inspire DFX command publication failed"):
            bridge.send(named)
        self.assertTrue(bridge.stopped)
        self.assertTrue(arm_pub.closed)
        self.assertTrue(hand_pub.closed)


if __name__ == "__main__":
    unittest.main()
