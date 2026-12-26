"""Phase 5 mock and simulation integration tests for tools.learning.infer.

Validates RobotControllerBridge connected to the real frozen G1_23_ArmController
and Inspire_Controller_DFX classes (with mocked DDS channels), reusing their
motion limits, watchdogs, arm-stop-blocks-DFX coupling, and hold-on-stop.
"""
import copy
import json
from threading import Event
import types
import unittest
from unittest.mock import Mock, patch
import time

import cv2
import numpy as np

from teleop.robot_control import robot_arm, robot_hand_inspire
from tools.learning.data import NAMES
from tools.learning.guard import ActionGate
from tools.learning.infer import (
    ARM_IDS, HAND_IDS, REAL_AUTONOMOUS_EXECUTION_ENABLED, RobotControllerBridge, run_live,
)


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
        self.written.append(copy.deepcopy(msg))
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
    def _make_bridge(self, watchdog_timeout=0.25, simulation_mode=False):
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
            simulation_mode=simulation_mode,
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

    def _run_sim(self, predict, *, steps=6, freeze=None, timeout=0.25, fps=25, chunk_steps=3):
        bridge, arm_pub, hand_pub, arm_sub, hand_sub = self._make_bridge(timeout, simulation_mode=True)
        callbacks = {}
        endpoints = []

        def subscribe(topic, _):
            sub = Mock()
            endpoints.append(sub)
            sub.Init.side_effect = lambda callback, _: callbacks.update({topic: callback})
            return sub

        camera = Mock()
        camera.recv.return_value = cv2.imencode(".jpg", np.full((96, 128, 3), 42, np.uint8))[1].tobytes()
        command_count = 0

        def poll(timeout_ms):
            nonlocal command_count
            if freeze == "camera" and hand_pub.written:
                time.sleep(timeout_ms / 1000)
                return False
            # The control workers observe the previous command before the next camera sample.
            time.sleep(0.010)
            if len(hand_pub.written) > command_count:
                arm_sub.q[:] = [motor.q for motor in arm_pub.written[-1].motor_cmd]
                command_count = len(hand_pub.written)
                hand_sub.emit([motor.q for motor in hand_pub.written[-1].cmds])
            if freeze != "arm" or not command_count:
                motors = [types.SimpleNamespace(q=q) for q in arm_sub.q]
                callbacks["rt/lowstate"](types.SimpleNamespace(motor_state=motors))
            if freeze != "hand" or not command_count:
                values = [m.q for m in hand_pub.written[-1].cmds] if command_count else [0.8] * 12
                motors = [types.SimpleNamespace(q=q, lost=0) for q in values]
                callbacks["rt/inspire/state"](types.SimpleNamespace(states=motors))
            return True

        camera.poll.side_effect = poll
        context = Mock()
        context.socket.return_value = camera
        args = types.SimpleNamespace(
            fixture_camera_port=5559, interface="lo", camera="127.0.0.1",
            sim=True, operator_armed=True, arm_topic="rt/arm_sdk", fps=fps,
            timeout=timeout, max_steps=steps, chunk_steps=chunk_steps,
        )
        with (
            patch("unitree_sdk2py.core.channel.ChannelFactoryInitialize") as factory,
            patch("unitree_sdk2py.core.channel.ChannelSubscriber", side_effect=subscribe) as subscribers,
            patch("zmq.Context", return_value=context),
            patch("tools.learning.infer.RobotControllerBridge", return_value=bridge),
        ):
            try:
                result = run_live(predict, args)
            finally:
                factory.assert_called_once_with(173, "lo")
                camera.close.assert_called_once_with(linger=0)
                context.term.assert_called_once_with()
                self.assertTrue(bridge.stopped and arm_pub.closed and hand_pub.closed)
                self.assertTrue(bridge.arm_ctrl._stop_event.is_set())
                self.assertTrue(bridge.hand_ctrl._stop_event.is_set())
                self.assertEqual(subscribers.call_count, 2)
                for endpoint in endpoints:
                    endpoint.Close.assert_called_once_with()
        return result, arm_pub.written, hand_pub.written

    @staticmethod
    def _fixture_chunk(start, length):
        return np.array([
            [0.01 * (step + 1), 0.02, 0.03, 0.04, 0.05,
             -0.01 * (step + 1), -0.02, -0.03, 0.04, -0.05]
            + [0.25 + 0.02 * step + 0.01 * finger for finger in range(6)]
            + [0.55 + 0.02 * step + 0.01 * finger for finger in range(6)]
            for step in range(start, start + length)
        ])

    def test_live_chunk_order_feedback_and_cadence(self):
        for label, horizon, delay in (("ACT fixture", 3, 0.004), ("GR00T fixture", 16, 0.105)):
            with self.subTest(label=label):
                seen = []
                expected = self._fixture_chunk(0, 6)

                def predict(rgb, state):
                    if rgb[0, 0, 0] == 0:
                        return self._fixture_chunk(0, horizon)
                    self.assertTrue(np.all(rgb == 42))
                    start = 3 * len(seen)
                    seen.append(np.array(state))
                    time.sleep(delay)
                    return self._fixture_chunk(start, horizon)

                result, arm_commands, hand_commands = self._run_sim(predict)
                self.assertEqual((result["steps"], result["stops"], len(seen)), (6, 0, 2))
                self.assertTrue(result["hold_confirmed"])
                hand_targets = [[cmd.cmds[i].q for i in HAND_IDS] for cmd in hand_commands]
                np.testing.assert_allclose(hand_targets, expected[:, 10:], atol=1e-7)
                np.testing.assert_allclose(seen[0], [0.0] * 10 + [0.8] * 12, atol=1e-7)
                np.testing.assert_allclose(seen[1], expected[2], atol=1e-7)
                published_arms = [[cmd.motor_cmd[i].q for i in ARM_IDS] for cmd in arm_commands]
                for row in expected:
                    self.assertLess(np.min(np.max(np.abs(published_arms - row[:10]), axis=1)), 1e-7)
                intervals = result["control_interval_ms"]
                self.assertGreaterEqual(min(intervals), 39)
                self.assertLess(max(intervals), 155 if delay > 0.1 else 75)
                self.assertLess(max(result["action_observation_age_ms"]), 250)
                print(json.dumps({"scenario": label, "prediction_calls": len(seen),
                                  "feedback_max_error": float(np.max(np.abs(seen[1] - expected[2]))),
                                  **result}))

    def test_expiring_chunk_is_replanned_from_fresh_feedback(self):
        seen = []

        def predict(rgb, state):
            if rgb[0, 0, 0] == 0:
                return self._fixture_chunk(0, 6)
            start = 4 * len(seen)
            seen.append(state)
            time.sleep(0.085)
            return self._fixture_chunk(start, 6)

        result, _, hand_commands = self._run_sim(predict, steps=4, timeout=0.16, chunk_steps=6)
        expected = self._fixture_chunk(0, 6)[[0, 1, 4, 5]]
        self.assertEqual((result["steps"], result["stops"], len(seen)), (4, 0, 2))
        np.testing.assert_allclose(seen[1], expected[1])
        np.testing.assert_allclose([[cmd.cmds[i].q for i in HAND_IDS] for cmd in hand_commands], expected[:, 10:])
        self.assertLess(max(result["action_observation_age_ms"]), 160)
        print(json.dumps({"scenario": "expire pending chunk", "prediction_calls": len(seen),
                          "executed_fixture_rows": [0, 1, 4, 5], **result}))

    def test_live_observation_and_inference_watchdogs(self):
        for fault in ("camera", "arm", "hand", "inference"):
            with self.subTest(fault=fault):
                calls = 0
                late_result = Event()

                def predict(rgb, _):
                    nonlocal calls
                    if rgb[0, 0, 0] != 0:
                        calls += 1
                    if fault == "inference" and calls == 2:
                        time.sleep(0.35)
                        late_result.set()
                    return self._fixture_chunk(0, 1)

                result, _, hand_commands = self._run_sim(predict, steps=20, freeze=fault, chunk_steps=1)
                self.assertEqual(result["stops"], 1)
                self.assertEqual(len(hand_commands), result["steps"])
                self.assertGreaterEqual(result["steps"], 1)
                if fault == "inference":
                    self.assertFalse(late_result.is_set())
                    self.assertTrue(late_result.wait(1))
                    self.assertEqual(len(hand_commands), 1)
                if fault in ("camera", "inference"):
                    self.assertGreater(result["stop_after_last_action_ms"], 225)
                    self.assertLess(result["stop_after_last_action_ms"], 275)
                    self.assertEqual(len(hand_commands), 1)
                    self.assertEqual(result["stop_reason"], f"{'observation' if fault == 'camera' else fault}_timeout")
                else:
                    self.assertIn(result["stop_reason"], ("stale_observation", "action_deadline", "inference_timeout"))
                    self.assertLess(result["steps"], 8)
                print(json.dumps({"scenario": f"{fault} watchdog", **result}))

    def test_invalid_chunk_rejected_before_publication(self):
        for fault in ("shape", "empty", "nan", "arm_limit", "hand_limit"):
            with self.subTest(fault=fault):
                chunk = self._fixture_chunk(0, 2)
                if fault == "shape":
                    chunk = chunk[:, :-1]
                elif fault == "empty":
                    chunk = chunk[:0]
                elif fault == "nan":
                    chunk[1, 0] = np.nan
                elif fault == "arm_limit":
                    chunk[1, 0] = 9.0
                else:
                    chunk[1, -1] = 1.01
                with patch.object(FakePublisher, "Write", autospec=True, side_effect=FakePublisher.Write) as write:
                    with self.assertRaises(ValueError):
                        self._run_sim(lambda *_: chunk)
                    self.assertFalse(any(call.args[0].topic == "rt/inspire/cmd" for call in write.call_args_list))
                print(json.dumps({"scenario": fault, "rejected": True, "hand_commands": 0}))


if __name__ == "__main__":
    unittest.main()
