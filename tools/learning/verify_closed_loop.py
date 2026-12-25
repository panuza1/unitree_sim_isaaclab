"""Verify ACT checkpoint save/reload and closed-loop ActionGate + DFX mapping.

No training or weight updates are performed. Outputs go to a new directory.
"""
import argparse
import json
from pathlib import Path
from time import perf_counter
import numpy as np
import torch
from lerobot.datasets.lerobot_dataset import LeRobotDataset
from lerobot.policies.act.configuration_act import ACTConfig
from lerobot.policies.act.modeling_act import ACTPolicy
from lerobot.policies.factory import make_policy, make_pre_post_processors

from tools.dfx_drive_mapping import DfxDriveMapping
from .data import NAMES, REPO, VISION
from .guard import LIMITS, ActionGate

MANIFEST = Path(__file__).resolve().parents[2] / (
    "assets/robots/g1-23-inspire-dfx/independent-drives/full.mounts.json"
)


def map_named_to_joints(named_action, drive):
    """Map validated 22-channel named action into 34 arm+master+follower rad targets."""
    if list(named_action.keys()) != NAMES:
        raise ValueError("Named action keys do not match canonical 22-channel order")
    raw = {name: float(named_action[name]) for name in NAMES}
    joint_names = list(NAMES[:10])
    for side in ("left", "right"):
        joint_names.extend(drive.hands[side]["channels"])
        joint_names.extend(drive.hands[side]["followers"].keys())
    targets = np.zeros(len(joint_names), dtype=np.float64)
    index = {name: i for i, name in enumerate(joint_names)}
    for name in NAMES[:10]:
        targets[index[name]] = raw[name]
    for side, start in (("left", 10), ("right", 16)):
        for ch_idx, ch_name in enumerate(drive.hands[side]["channels"]):
            norm = raw[NAMES[start + ch_idx]]
            lim = drive.hands[side]["source_limits"][ch_name]
            targets[index[ch_name]] = lim["lower"] + (1.0 - norm) * (lim["upper"] - lim["lower"])
    drive_runtime = DfxDriveMapping(MANIFEST, joint_names)
    targets = drive_runtime.apply_followers(targets)
    if not np.isfinite(targets).all():
        raise ValueError("Nonfinite mapped joint target")
    for side in ("left", "right"):
        for jname, lim in drive.hands[side]["source_limits"].items():
            val = targets[index[jname]]
            if not lim["lower"] - 1e-6 <= val <= lim["upper"] + 1e-6:
                raise ValueError(f"Mapped {jname}={val} outside [{lim['lower']}, {lim['upper']}]")
    return dict(zip(joint_names, targets.tolist()))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("dataset", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--steps", type=int, default=8)
    args = p.parse_args()
    if args.steps < 1:
        p.error("--steps must be positive")
    if args.output.exists():
        p.error("Choose a new output directory")
    provenance = json.loads((args.dataset / "splits.json").read_text())
    if provenance.get("fixture") is not True:
        p.error("This no-training verification requires fixture provenance")
    args.output.mkdir(parents=True)
    ckpt_dir = args.output / "act_checkpoint"

    ds_train = LeRobotDataset(
        f"{REPO}-train", root=args.dataset / "train", video_backend="pyav",
        delta_timestamps={"action": [i / 30 for i in range(8)]},
    )
    ds_test = LeRobotDataset(f"{REPO}-test", root=args.dataset / "test", video_backend="pyav")

    torch.manual_seed(42)
    cfg = ACTConfig(device="cuda", chunk_size=8, n_action_steps=1, pretrained_backbone_weights=None)
    policy = make_policy(cfg, ds_meta=ds_train.meta)
    pre, post = make_pre_post_processors(cfg, dataset_stats=ds_train.meta.stats)
    policy.eval()

    sample = ds_test[0]
    with torch.inference_mode():
        policy.reset()
        ref_action = post(policy.select_action(pre({k: sample[k] for k in (VISION, "observation.state")}))).cpu().numpy()[0]

    # Save checkpoint + processors (no training / no weight updates)
    policy.save_pretrained(ckpt_dir)
    pre.save_pretrained(ckpt_dir)
    post.save_pretrained(ckpt_dir)

    # Reload via the same API used by tools/learning/act.py --checkpoint
    reloaded = ACTPolicy.from_pretrained(str(ckpt_dir), local_files_only=True).cuda()
    reloaded.eval()
    re_pre, re_post = make_pre_post_processors(
        reloaded.config, pretrained_path=ckpt_dir,
        preprocessor_overrides={"device_processor": {"device": "cuda"}},
    )
    with torch.inference_mode():
        reloaded.reset()
        rel_action = re_post(
            reloaded.select_action(re_pre({k: sample[k] for k in (VISION, "observation.state")}))
        ).cpu().numpy()[0]
    reload_max_abs_diff = float(np.max(np.abs(ref_action - rel_action)))
    if reload_max_abs_diff > 1e-6:
        raise RuntimeError(f"ACT checkpoint reload mismatch: {reload_max_abs_diff}")

    # Load DFX manifest using existing DfxDriveMapping helper
    manifest_raw = json.loads(MANIFEST.read_text())
    all_names = list(NAMES[:10])
    for side in ("left", "right"):
        all_names.extend(manifest_raw["hands"][side]["channels"])
        all_names.extend(manifest_raw["hands"][side]["followers"].keys())
    drive = DfxDriveMapping(MANIFEST, all_names)

    # Closed-loop obs -> policy -> ActionGate -> 34-joint G1_23+DFX mapping -> feedback
    now = [1.0]
    stops = []
    mapped_log = []
    gate = ActionGate(
        send=lambda named: mapped_log.append(map_named_to_joints(named, drive)),
        stop=lambda: stops.append(now[0]),
        timeout_s=0.25,
        clock=lambda: now[0],
    )
    state = sample["observation.state"].clone()
    latencies_ms = []
    reloaded.reset()
    with torch.inference_mode():
        for step in range(args.steps):
            frame = ds_test[min(step, len(ds_test) - 1)][VISION]
            obs_time = now[0]
            t0 = perf_counter()
            out = re_post(reloaded.select_action(re_pre({VISION: frame, "observation.state": state})))
            action = out.cpu().numpy()[0]
            latencies_ms.append((perf_counter() - t0) * 1000.0)
            gate.submit(action, obs_time)
            # First-order feedback simulating actuator step toward commanded 22-ch target
            state = torch.tensor(0.5 * state.numpy() + 0.5 * action, dtype=torch.float32)
            now[0] += 1.0 / 30.0

    if stops or len(mapped_log) != args.steps or len(mapped_log[0]) != 34:
        raise RuntimeError(f"Closed-loop step check failed: stops={stops}, sent={len(mapped_log)}")

    # Safety fault matrix against fresh ActionGate instances
    valid = [0.0] * 10 + [0.7] * 12
    faults = {
        "stale_obs": (valid, -0.30),
        "short_vector": (valid[:-1], 0.0),
        "nan_channel": ([float("nan"), *valid[1:]], 0.0),
        "arm_over_limit": ([float(LIMITS[1, 0]) + 0.05, *valid[1:]], 0.0),
        "dfx_below_zero": ([*valid[:-1], -0.01], 0.0),
        "dfx_above_one": ([*valid[:-1], 1.01], 0.0),
    }
    fault_results = {}
    for label, (bad_action, dt_obs) in faults.items():
        t_fault = [10.0]
        sent_f, stop_f = [], []
        fg = ActionGate(sent_f.append, lambda: stop_f.append(True), clock=lambda: t_fault[0])
        rejected = False
        try:
            fg.submit(bad_action, t_fault[0] + dt_obs)
        except ValueError:
            rejected = True
        fault_results[label] = rejected and not fg.active and len(stop_f) == 1 and len(sent_f) == 0
        if not fault_results[label]:
            raise RuntimeError(f"Safety fault check failed for {label}")

    # Watchdog timeout latch test
    t_wd = [20.0]
    wd_stops = []
    wg = ActionGate(lambda _: None, lambda: wd_stops.append(True), timeout_s=0.25, clock=lambda: t_wd[0])
    t_wd[0] += 0.26
    wd_tripped = (not wg.check()) and len(wd_stops) == 1
    if not wd_tripped:
        raise RuntimeError("Watchdog timeout did not trip")

    summary = {
        "fixture": True,
        "training_performed": False,
        "checkpoint_dir": str(ckpt_dir),
        "reload_max_abs_diff": reload_max_abs_diff,
        "closed_loop_steps": len(mapped_log),
        "mapped_joint_count": len(mapped_log[0]),
        "stops_during_normal_loop": len(stops),
        "latency_ms": latencies_ms,
        "fault_checks": fault_results,
        "watchdog_timeout_tripped": wd_tripped,
    }
    (args.output / "summary.json").write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
