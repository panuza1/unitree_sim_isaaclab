"""Native ACT offline inference and held-out one-step evaluation."""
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

from .data import REPO, VISION
from .guard import validate_action


def main():
    p = argparse.ArgumentParser()
    p.add_argument("dataset", type=Path)
    p.add_argument("--split", default="test", choices=["train", "validation", "test"])
    mode = p.add_mutually_exclusive_group(required=True)
    mode.add_argument("--checkpoint", type=Path)
    mode.add_argument("--fixture-smoke", action="store_true")
    p.add_argument("--frames", type=int, default=4)
    p.add_argument("--actions", type=Path, help="Save accepted action samples for offline replay")
    args = p.parse_args()
    provenance = json.loads((args.dataset/"splits.json").read_text())
    if args.fixture_smoke and provenance["fixture"] is not True:
        p.error("Fixture smoke requires fixture provenance")
    if args.frames < 1:
        p.error("--frames must be positive")
    ds = LeRobotDataset(f"{REPO}-{args.split}", root=args.dataset/args.split, video_backend="pyav")
    if args.fixture_smoke:
        torch.manual_seed(42)
        cfg = ACTConfig(device="cuda", chunk_size=8, n_action_steps=1,
                        pretrained_backbone_weights=None)
        policy = make_policy(cfg, ds_meta=ds.meta)
        train = LeRobotDataset(f"{REPO}-train", root=args.dataset/"train", video_backend="pyav",
                               delta_timestamps={"action": [i/ds.fps for i in range(8)]})
        pre, post = make_pre_post_processors(cfg, dataset_stats=train.meta.stats)
        with torch.no_grad():
            policy.eval()
            loss, _ = policy(pre(next(iter(torch.utils.data.DataLoader(train, batch_size=2)))))
            if not torch.isfinite(loss):
                raise ValueError("Nonfinite ACT loss")
        print("Fixture training batch forward loss", float(loss))
    else:
        policy = ACTPolicy.from_pretrained(str(args.checkpoint), local_files_only=True).cuda()
        pre, post = make_pre_post_processors(policy.config, pretrained_path=args.checkpoint,
            preprocessor_overrides={"device_processor": {"device": "cuda"}})
    policy.eval()
    errors = []
    rejected = 0
    latency = []
    accepted = []
    with torch.inference_mode():
        for index in range(min(args.frames, len(ds))):
            item = ds[index]
            policy.reset()
            start = perf_counter()
            out = post(policy.select_action(pre({k:item[k] for k in (VISION,"observation.state")})))
            action = out.cpu().numpy()[0]
            latency.append((perf_counter()-start)*1000)
            try:
                validate_action(action)
                accepted.append(action.tolist())
            except ValueError:
                rejected += 1
            if action.shape != (22,) or not np.isfinite(action).all():
                raise ValueError("Policy did not produce 22 finite channels")
            errors.append(abs(action-item["action"].numpy()))
    if args.actions:
        with args.actions.open("x") as file:
            json.dump({"fixture":provenance["fixture"], "actions":accepted},file)
    errors = np.asarray(errors)
    print(json.dumps(dict(frames=len(errors), fixture=provenance["fixture"], rejected=rejected,
                          arm_mae_rad=float(errors[:,:10].mean()), hand_mae_normalized=float(errors[:,10:].mean()),
                          latency_ms=latency)))


if __name__ == "__main__":
    main()
