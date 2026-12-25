"""Guarded autonomous policy inference entry point for G1_23 + Inspire RH56 DFX.

Runs on GB10 only. Defaults to read-only dry-run (no DDS command publication).
Live DDS publishing requires explicit --operator-armed, --interface, and --camera.
"""
import argparse
import json
from pathlib import Path
from threading import Lock
import time

import cv2
import numpy as np

from .data import NAMES, VISION
from .guard import ActionGate

ARM_IDS = (15, 16, 17, 18, 19, 22, 23, 24, 25, 26)
HAND_IDS = tuple(range(6, 12)) + tuple(range(6))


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
        # Warm up CUDA kernels before starting the real-time ActionGate watchdog.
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
    """Subscribe to live (or loopback) DDS + ZMQ head camera and run guarded inference."""
    import zmq
    from unitree_sdk2py.core.channel import (
        ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber,
    )
    from unitree_sdk2py.idl.default import (
        unitree_go_msg_dds__MotorCmd_, unitree_hg_msg_dds__LowCmd_,
    )
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import MotorCmds_, MotorStates_
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
    from unitree_sdk2py.utils.crc import CRC

    fixture = args.fixture_camera_port is not None
    if fixture and (args.interface != "lo" or args.camera != "127.0.0.1" or args.operator_armed):
        raise ValueError("Loopback fixture mode requires --interface lo --camera 127.0.0.1 and dry-run only")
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

    ChannelFactoryInitialize(173 if fixture else 0, args.interface)
    latest, lock = {}, Lock()

    def on_arm(msg):
        if len(msg.motor_state) > max(ARM_IDS):
            with lock:
                latest["arm"] = (time.monotonic(), [float(msg.motor_state[i].q) for i in ARM_IDS])
                latest["mode_machine"] = getattr(msg, "mode_machine", 0)

    def on_hand(msg):
        if len(msg.states) > max(HAND_IDS):
            with lock:
                latest["hand"] = (time.monotonic(), [float(msg.states[i].q) for i in HAND_IDS])

    arm_sub = ChannelSubscriber("rt/lowstate", LowState_)
    hand_sub = ChannelSubscriber("rt/inspire/state", MotorStates_)
    arm_sub.Init(on_arm, 1)
    hand_sub.Init(on_hand, 1)

    arm_pub = hand_pub = None
    if args.operator_armed:
        arm_pub = ChannelPublisher(args.arm_topic, LowCmd_)
        hand_pub = ChannelPublisher("rt/inspire/cmd", MotorCmds_)
        arm_pub.Init()
        hand_pub.Init()

    ctx = zmq.Context()
    cam = ctx.socket(zmq.SUB)
    cam.setsockopt(zmq.SUBSCRIBE, b"")
    cam.setsockopt(zmq.CONFLATE, 1)
    cam.connect(f"tcp://{args.camera}:{zmq_port}")

    crc = CRC()
    sent, stops, latencies = [], [], []

    def send_action(named):
        sent.append(named)
        if not args.operator_armed:
            return
        arm_msg = unitree_hg_msg_dds__LowCmd_()
        arm_msg.mode_pr = 0
        with lock:
            arm_msg.mode_machine = latest.get("mode_machine", 0)
        for joint_id, name in zip(ARM_IDS, NAMES[:10]):
            arm_msg.motor_cmd[joint_id].q = float(named[name])
        arm_msg.crc = crc.Crc(arm_msg)
        hand_msg = MotorCmds_()
        hand_msg.cmds = [unitree_go_msg_dds__MotorCmd_() for _ in range(12)]
        for idx, name in zip(HAND_IDS, NAMES[10:]):
            hand_msg.cmds[idx].q = float(named[name])
        if arm_pub.Write(arm_msg) is False or hand_pub.Write(hand_msg) is False:
            raise RuntimeError("DDS command write failed")

    # Warm up policy CUDA kernels before starting the real-time ActionGate watchdog.
    predict(np.zeros((96, 128, 3), dtype=np.uint8), np.array([0.0] * 10 + [0.7] * 12, dtype=np.float32))
    gate = ActionGate(send_action, lambda: stops.append(time.monotonic()), timeout_s=args.timeout)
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
        cam.close(linger=0)
        ctx.term()
        arm_sub.Close()
        hand_sub.Close()
        if arm_pub is not None:
            arm_pub.Close()
        if hand_pub is not None:
            hand_pub.Close()

    return {
        "mode": "live_armed" if args.operator_armed else "live_dry_run",
        "steps": len(sent),
        "stops": len(stops),
        "latency_ms": latencies,
    }


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--policy", required=True, choices=("act", "gr00t"))
    p.add_argument("--checkpoint", required=True, type=Path)
    p.add_argument("--task", default="")
    p.add_argument("--dataset", type=Path, help="Run offline guarded dry-run on a LeRobot dataset root")
    p.add_argument("--split", default="test", choices=("train", "validation", "test"))
    p.add_argument("--interface", help="GB10 DDS network interface (live mode)")
    p.add_argument("--camera", help="TeleImager host IP (live mode)")
    p.add_argument("--arm-topic", default="rt/arm_sdk", choices=("rt/arm_sdk", "rt/lowcmd"))
    p.add_argument("--fps", type=int, default=10)
    p.add_argument("--timeout", type=float, default=0.25)
    p.add_argument("--max-steps", type=int)
    p.add_argument("--fixture-camera-port", type=int, help="Loopback-only ZMQ camera port")
    p.add_argument("--operator-armed", action="store_true",
                   help="Explicitly arm live DDS publication (default is read-only dry-run)")
    args = p.parse_args()
    if not 1 <= args.fps <= 30:
        p.error("--fps must be between 1 and 30")
    if args.dataset is None and (not args.interface or not args.camera):
        p.error("Provide --dataset for offline dry-run, or --interface and --camera for live mode")
    if args.dataset is not None and args.operator_armed:
        p.error("--operator-armed cannot be used with --dataset")
    if args.operator_armed:
        p.error(
            "Live --operator-armed hardware publishing is gated until kp/kd/mode, "
            "velocity limiting, non-arm joint lock, and hold-on-stop are integrated "
            "with G1_23_ArmController and Inspire_Controller_DFX."
        )
    predict = load_policy(args.policy, args.checkpoint, args.task)
    if args.dataset is not None:
        result = run_dataset_dry_run(args.policy, predict, args.dataset, args.split, args.max_steps, args.timeout)
    else:
        result = run_live(predict, args)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
