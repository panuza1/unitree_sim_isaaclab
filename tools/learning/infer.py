"""Guarded autonomous policy inference entry point for G1_23 + Inspire RH56 DFX.

Runs on GB10 only. Defaults to read-only dry-run (no DDS command publication).
Armed controller execution reuses the pinned feat/unified-teleop@f604be1
G1_23_ArmController and Inspire_Controller_DFX (motion limits, watchdogs,
arm-stop-blocks-DFX coupling, and hold-current-position safe stop).

Real hardware autonomous execution remains disabled until hardware validation
and explicit operator approval.
"""
import argparse
import json
from multiprocessing import Value
import os
from pathlib import Path
import sys
from threading import Lock
import time

import cv2
import numpy as np

from .data import NAMES, VISION
from .guard import ActionGate

ARM_IDS = (15, 16, 17, 18, 19, 22, 23, 24, 25, 26)
HAND_IDS = tuple(range(6, 12)) + tuple(range(6))

# Keep real hardware autonomous execution disabled until hardware validation
# and explicit operator approval. Simulation/mock validation uses --sim.
REAL_AUTONOMOUS_EXECUTION_ENABLED = False


def _import_controllers():
    """Import G1_23_ArmController and Inspire_Controller_DFX from frozen xr_teleoperate."""
    root = Path(__file__).resolve().parents[2]
    xr_dir = Path(os.environ.get("XR_TELEOP_DIR", root.parent / "xr_teleoperate"))
    for candidate in (root / "runtime/learning-xr-overlay", xr_dir):
        if candidate.is_dir() and str(candidate) not in sys.path:
            sys.path.insert(0, str(candidate))
    from teleop.robot_control.robot_arm import (
        G1_23_ARM_POSITION_LIMITS,
        G1_23_ArmController,
    )
    from teleop.robot_control.robot_hand_inspire import Inspire_Controller_DFX

    return G1_23_ArmController, G1_23_ARM_POSITION_LIMITS, Inspire_Controller_DFX


class RobotControllerBridge:
    """Connect validated 22-channel policy actions to G1_23_ArmController + Inspire_Controller_DFX."""

    def __init__(
        self,
        *,
        arm_topic="rt/arm_sdk",
        simulation_mode=True,
        watchdog_timeout=0.25,
        arm_cls=None,
        hand_cls=None,
        arm_limits=None,
        hand_fps=100.0,
    ):
        if arm_cls is None or hand_cls is None or arm_limits is None:
            default_arm_cls, default_limits, default_hand_cls = _import_controllers()
            arm_cls = arm_cls or default_arm_cls
            hand_cls = hand_cls or default_hand_cls
            arm_limits = default_limits if arm_limits is None else arm_limits

        self.arm_limits = np.asarray(arm_limits, dtype=np.float64)
        self.stopped = False
        self.hold_confirmed = False
        self.arm_ctrl = None
        self.hand_ctrl = None
        self._glove_authorized = Value("b", False, lock=True)

        try:
            self.arm_ctrl = arm_cls(
                motion_mode=(arm_topic == "rt/arm_sdk"),
                simulation_mode=simulation_mode,
                lowcmd_topic=arm_topic,
                watchdog_timeout=watchdog_timeout,
            )
            self.hand_ctrl = hand_cls(
                left_hand_array=None,
                right_hand_array=None,
                fps=hand_fps,
                simulation_mode=simulation_mode,
                glove_input=True,
                glove_authorized_in=self._glove_authorized,
                arm_stop_event=self.arm_ctrl._stop_event,
            )
            # Wait briefly for Inspire_Controller_DFX worker to initialize hand_msg.
            deadline = time.monotonic() + 1.0
            while getattr(self.hand_ctrl, "hand_msg", None) is None and time.monotonic() < deadline:
                if self.hand_ctrl._stop_event.is_set() or self.arm_ctrl._stop_event.is_set():
                    break
                time.sleep(0.005)
            if getattr(self.hand_ctrl, "hand_msg", None) is None:
                raise RuntimeError("Inspire_Controller_DFX did not initialize hand_msg before arming")
        except BaseException:
            self.safe_stop()
            raise

    def send(self, named_action):
        """Send a validated 22-channel named action through both controllers."""
        if self.stopped or self.arm_ctrl is None or self.hand_ctrl is None:
            raise RuntimeError("Controller bridge is stopped")
        if (
            self.arm_ctrl._stop_event.is_set()
            or getattr(self.arm_ctrl, "watchdog_fault", False)
            or self.hand_ctrl._stop_event.is_set()
        ):
            self.safe_stop()
            raise RuntimeError("Arm or hand controller watchdog stopped publication")

        arm_q = np.asarray([float(named_action[name]) for name in NAMES[:10]], dtype=np.float64)
        left_q = np.asarray([float(named_action[name]) for name in NAMES[10:16]], dtype=np.float64)
        right_q = np.asarray([float(named_action[name]) for name in NAMES[16:22]], dtype=np.float64)

        if (
            not np.isfinite(arm_q).all()
            or np.any(arm_q < self.arm_limits[:, 0])
            or np.any(arm_q > self.arm_limits[:, 1])
        ):
            self.safe_stop()
            raise ValueError("Arm target violates G1_23_ARM_POSITION_LIMITS")
        if (
            not np.isfinite(left_q).all()
            or not np.isfinite(right_q).all()
            or np.any((left_q < 0.0) | (left_q > 1.0))
            or np.any((right_q < 0.0) | (right_q > 1.0))
        ):
            self.safe_stop()
            raise ValueError("Hand target outside normalized [0, 1] DFX range")

        self.arm_ctrl.ctrl_dual_arm(arm_q, np.zeros(10, dtype=np.float64))
        if self.hand_ctrl.ctrl_dual_hand(left_q, right_q) is False:
            self.safe_stop()
            raise RuntimeError("Inspire DFX command publication failed")

    def safe_stop(self):
        """Hold measured arm pose briefly (never home implicitly), then stop both controllers."""
        if self.stopped:
            return
        self.stopped = True
        with self._glove_authorized.get_lock():
            self._glove_authorized.value = False

        if self.arm_ctrl is not None:
            try:
                if not self.arm_ctrl._stop_event.is_set() and self.arm_ctrl.hold_current_position():
                    self.hold_confirmed = True
                    time.sleep(max(0.02, 3.0 * getattr(self.arm_ctrl, "control_dt", 0.01)))
            except Exception:
                pass
            try:
                self.arm_ctrl.stop()
            except Exception:
                pass

        if self.hand_ctrl is not None:
            try:
                self.hand_ctrl.stop()
            except Exception:
                pass


def load_policy(kind, checkpoint, task):
    if kind == "act":
        import torch
        from lerobot.policies.act.modeling_act import ACTPolicy
        from lerobot.policies.factory import make_pre_post_processors

        policy = ACTPolicy.from_pretrained(str(checkpoint), local_files_only=True).cuda()
        policy.eval()
        policy.reset()
        pre, post = make_pre_post_processors(
            policy.config, pretrained_path=checkpoint,
            preprocessor_overrides={"device_processor": {"device": "cuda"}},
        )

        def predict(rgb_hwc, state_22):
            img = torch.from_numpy(np.ascontiguousarray(rgb_hwc)).permute(2, 0, 1).float() / 255.0
            st = torch.from_numpy(np.asarray(state_22, dtype=np.float32))
            with torch.inference_mode():
                out = post(policy.select_action(pre({VISION: img, "observation.state": st})))
            return out.cpu().numpy()[0]

        return predict

    from gr00t.data.embodiment_tags import EmbodimentTag
    from gr00t.policy.gr00t_policy import Gr00tPolicy
    from .g123_modality import CONFIG, GROUPS, LANGUAGE

    if not task:
        raise ValueError("GR00T inference requires --task")
    policy = Gr00tPolicy(
        embodiment_tag=EmbodimentTag.NEW_EMBODIMENT,
        model_path=str(checkpoint),
        device="cuda:0",
    )
    modalities = policy.get_modality_config()
    for key in CONFIG:
        if modalities[key].modality_keys != CONFIG[key].modality_keys:
            raise ValueError(f"Checkpoint {key} keys do not match G1_23 DFX")

    def predict(rgb_hwc, state_22):
        s = np.asarray(state_22, dtype=np.float32)
        obs = {
            "video": {"head": np.asarray(rgb_hwc, dtype=np.uint8)[None, None]},
            "state": {k: s[a:b][None, None] for k, (a, b) in GROUPS.items()},
            "language": {LANGUAGE: [[task]]},
        }
        output, _ = policy.get_action(obs)
        return np.concatenate([np.asarray(output[k])[0, 0] for k in GROUPS])

    return predict


def run_dataset_dry_run(kind, predict, dataset, split, max_steps, timeout_s):
    """Run guarded closed-loop dry-run over a saved dataset split (no DDS)."""
    sent, stops, latencies = [], [], []
    if kind == "act":
        from lerobot.datasets.lerobot_dataset import LeRobotDataset
        from .data import REPO

        ds = LeRobotDataset(f"{REPO}-{split}", root=dataset / split, video_backend="pyav")
        w_item = ds[0]
        w_rgb = np.clip(w_item[VISION].numpy().transpose(1, 2, 0) * 255.0, 0, 255).astype(np.uint8)
        predict(w_rgb, w_item["observation.state"].numpy())
        gate = ActionGate(sent.append, lambda: stops.append(time.monotonic()), timeout_s=timeout_s)
        total = min(len(ds), max_steps) if max_steps else len(ds)
        for idx in range(total):
            item = ds[idx]
            obs_at = time.monotonic()
            img_chw = item[VISION].numpy()
            rgb = np.clip(img_chw.transpose(1, 2, 0) * 255.0, 0, 255).astype(np.uint8)
            state = item["observation.state"].numpy()
            t0 = time.perf_counter()
            action = predict(rgb, state)
            latencies.append((time.perf_counter() - t0) * 1000.0)
            gate.submit(action, obs_at)
    else:
        from gr00t.data.dataset.lerobot_episode_loader import LeRobotEpisodeLoader
        from .g123_modality import CONFIG, GROUPS

        loader = LeRobotEpisodeLoader(dataset / split, CONFIG, video_backend="opencv")
        frames = loader[0]
        w_row = frames.iloc[0]
        w_state = np.concatenate([np.asarray(w_row[f"state.{k}"], dtype=np.float32) for k in GROUPS])
        predict(np.asarray(w_row["video.head"], dtype=np.uint8), w_state)
        gate = ActionGate(sent.append, lambda: stops.append(time.monotonic()), timeout_s=timeout_s)
        total = min(len(frames), max_steps) if max_steps else len(frames)
        for _, row in frames.head(total).iterrows():
            obs_at = time.monotonic()
            rgb = np.asarray(row["video.head"], dtype=np.uint8)
            state = np.concatenate([np.asarray(row[f"state.{k}"], dtype=np.float32) for k in GROUPS])
            t0 = time.perf_counter()
            action = predict(rgb, state)
            latencies.append((time.perf_counter() - t0) * 1000.0)
            gate.submit(action, obs_at)
    return {
        "mode": "dataset_dry_run",
        "policy": kind,
        "steps": len(sent),
        "stops": len(stops),
        "latency_ms": latencies,
        "last_action_keys": list(sent[-1].keys()) if sent else [],
    }


def run_live(predict, args):
    """Subscribe to DDS + ZMQ head camera and run guarded inference via RobotControllerBridge."""
    import zmq
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import MotorStates_
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

    fixture = args.fixture_camera_port is not None
    if fixture and (args.interface != "lo" or args.camera != "127.0.0.1"):
        raise ValueError("Loopback fixture mode requires --interface lo --camera 127.0.0.1")
    if fixture:
        zmq_port = args.fixture_camera_port
    else:
        from teleimager.image_client import ImageConfigClient

        cfg_client = ImageConfigClient(args.camera)
        try:
            head = cfg_client.get_cam_config()["head_camera"]
        finally:
            cfg_client.close()
        if not head["enable_zmq"]:
            raise ValueError("Head camera must provide TeleImager ZMQ JPEG stream")
        zmq_port = head["zmq_port"]

    ChannelFactoryInitialize(173 if fixture else (1 if args.sim else 0), args.interface)
    latest, lock = {}, Lock()

    def on_arm(msg):
        if len(msg.motor_state) > max(ARM_IDS):
            with lock:
                latest["arm"] = (time.monotonic(), [float(msg.motor_state[i].q) for i in ARM_IDS])

    def on_hand(msg):
        if len(msg.states) > max(HAND_IDS):
            with lock:
                latest["hand"] = (time.monotonic(), [float(msg.states[i].q) for i in HAND_IDS])

    arm_sub = ChannelSubscriber("rt/lowstate", LowState_)
    hand_sub = ChannelSubscriber("rt/inspire/state", MotorStates_)
    arm_sub.Init(on_arm, 1)
    hand_sub.Init(on_hand, 1)

    bridge = None
    if args.operator_armed:
        bridge = RobotControllerBridge(
            arm_topic=args.arm_topic,
            simulation_mode=args.sim,
            watchdog_timeout=args.timeout,
        )

    ctx = zmq.Context()
    cam = ctx.socket(zmq.SUB)
    cam.setsockopt(zmq.SUBSCRIBE, b"")
    cam.setsockopt(zmq.CONFLATE, 1)
    cam.connect(f"tcp://{args.camera}:{zmq_port}")

    sent, stops, latencies = [], [], []

    def send_action(named):
        if bridge is not None:
            bridge.send(named)
        sent.append(named)

    def on_stop():
        stops.append(time.monotonic())
        if bridge is not None:
            bridge.safe_stop()

    # Warm up policy CUDA kernels before starting the real-time ActionGate watchdog.
    predict(np.zeros((96, 128, 3), dtype=np.uint8), np.array([0.0] * 10 + [0.7] * 12, dtype=np.float32))
    gate = ActionGate(send_action, on_stop, timeout_s=args.timeout)
    period = 1.0 / args.fps
    try:
        while args.max_steps is None or len(sent) < args.max_steps:
            if not cam.poll(int(args.timeout * 1000)):
                if not gate.check():
                    break
                continue
            payload = cam.recv()
            now = time.monotonic()
            with lock:
                arm = latest.get("arm")
                hand = latest.get("hand")
            if arm is None or hand is None:
                continue
            obs_at = min(now, arm[0], hand[0])
            if now - obs_at >= args.timeout:
                gate.trip()
                break
            bgr = cv2.imdecode(np.frombuffer(payload, np.uint8), cv2.IMREAD_COLOR)
            if bgr is None:
                continue
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            t0 = time.perf_counter()
            action = predict(rgb, arm[1] + hand[1])
            latencies.append((time.perf_counter() - t0) * 1000.0)
            gate.submit(action, obs_at)
            rem = period - (time.perf_counter() - t0)
            if rem > 0:
                time.sleep(rem)
    finally:
        if bridge is not None:
            bridge.safe_stop()
        cam.close(linger=0)
        ctx.term()
        arm_sub.Close()
        hand_sub.Close()

    return {
        "mode": ("sim_armed" if args.sim else "live_armed") if args.operator_armed else "live_dry_run",
        "steps": len(sent),
        "stops": len(stops),
        "hold_confirmed": bridge.hold_confirmed if bridge is not None else False,
        "latency_ms": latencies,
    }


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--policy", required=True, choices=("act", "gr00t"))
    p.add_argument("--checkpoint", required=True, type=Path)
    p.add_argument("--task", default="")
    p.add_argument("--dataset", type=Path, help="Run offline guarded dry-run on a LeRobot dataset root")
    p.add_argument("--split", default="test", choices=("train", "validation", "test"))
    p.add_argument("--interface", help="GB10 DDS network interface (live/sim mode)")
    p.add_argument("--camera", help="TeleImager host IP (live/sim mode)")
    p.add_argument("--arm-topic", default="rt/arm_sdk", choices=("rt/arm_sdk", "rt/lowcmd"))
    p.add_argument("--fps", type=int, default=10)
    p.add_argument("--timeout", type=float, default=0.25)
    p.add_argument("--max-steps", type=int)
    p.add_argument("--fixture-camera-port", type=int, help="Loopback-only ZMQ camera port")
    p.add_argument("--sim", action="store_true", help="Simulation mode (required for armed controller tests)")
    p.add_argument("--operator-armed", action="store_true",
                   help="Arm RobotControllerBridge (requires --sim while real hardware execution is disabled)")
    args = p.parse_args()
    if not 1 <= args.fps <= 30:
        p.error("--fps must be between 1 and 30")
    if args.dataset is None and (not args.interface or not args.camera):
        p.error("Provide --dataset for offline dry-run, or --interface and --camera for live/sim mode")
    if args.dataset is not None and args.operator_armed:
        p.error("--operator-armed cannot be used with --dataset")
    if args.operator_armed and not args.sim and not REAL_AUTONOMOUS_EXECUTION_ENABLED:
        p.error(
            "Real hardware autonomous execution is disabled until hardware validation "
            "and explicit operator approval. Use dry-run (omit --operator-armed) or --sim."
        )
    predict = load_policy(args.policy, args.checkpoint, args.task)
    if args.dataset is not None:
        result = run_dataset_dry_run(args.policy, predict, args.dataset, args.split, args.max_steps, args.timeout)
    else:
        result = run_live(predict, args)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
