"""Native N1.6 loader and offline policy inference for the custom embodiment."""
import argparse
import json
from pathlib import Path
from time import perf_counter

import numpy as np
from gr00t.data.dataset.lerobot_episode_loader import LeRobotEpisodeLoader
from gr00t.data.embodiment_tags import EmbodimentTag
from .g123_modality import CONFIG, GROUPS, LANGUAGE


def main():
    p = argparse.ArgumentParser()
    p.add_argument("dataset", type=Path)
    p.add_argument("--split", default="test", choices=["train","validation","test"])
    p.add_argument("--checkpoint", type=Path)
    p.add_argument("--frames", type=int, default=4)
    p.add_argument("--loader-smoke", action="store_true")
    p.add_argument("--fixture-batch", action="store_true", help="Run one native training-batch forward without gradients")
    args = p.parse_args()
    if args.frames < 1 or (args.checkpoint is None) == (not args.loader_smoke):
        p.error("Choose --checkpoint or --loader-smoke, with at least one frame")
    loader = LeRobotEpisodeLoader(args.dataset/args.split, CONFIG, video_backend="opencv")
    frames = loader[0]
    for key, (start,end) in GROUPS.items():
        for group in ("state","action"):
            value = np.stack(frames[f"{group}.{key}"])
            if value.shape != (len(frames),end-start) or not np.isfinite(value).all():
                raise ValueError(f"Unexpected {group}.{key} shape or nonfinite values")
    image = np.asarray(frames.iloc[0]["video.head"])
    task = frames.iloc[0][f"language.{LANGUAGE}"]
    print(f"Native GR00T loader: {len(loader)} episodes, first {len(frames)} frames, RGB {image.shape}, 22 state and action channels; task={task!r}")
    if args.loader_smoke:
        return
    from gr00t.policy.gr00t_policy import Gr00tPolicy
    from .guard import validate_action
    policy = Gr00tPolicy(embodiment_tag=EmbodimentTag.NEW_EMBODIMENT,
                         model_path=str(args.checkpoint), device="cuda:0")
    modalities = policy.get_modality_config()
    for key in CONFIG:
        if modalities[key].modality_keys != CONFIG[key].modality_keys:
            raise ValueError(f"Checkpoint {key} keys do not match G1_23 DFX")
    if args.fixture_batch:
        import torch
        from gr00t.data.dataset.sharded_single_step_dataset import extract_step_data
        from gr00t.data.types import MessageType
        if json.loads((args.dataset/"splits.json").read_text())["fixture"] is not True:
            p.error("--fixture-batch requires labeled fixture data")
        training = LeRobotEpisodeLoader(args.dataset/"train", CONFIG, video_backend="opencv")
        step = extract_step_data(training[0], 0, CONFIG, EmbodimentTag.NEW_EMBODIMENT, False)
        sample = policy.processor([{"type":MessageType.EPISODE_STEP.value,"content":step}])
        batch = policy.collate_fn([sample])
        with torch.inference_mode():
            output = policy.model(**batch)
        if not torch.isfinite(output["loss"]):
            raise ValueError("Nonfinite GR00T fixture batch loss")
        print("Fixture training batch forward loss", float(output["loss"]), flush=True)
    errors, latency, rejected = [], [], 0
    for _, row in frames.head(args.frames).iterrows():
        observation = {"video":{"head":np.asarray(row["video.head"])[None,None]},
                       "state":{key: np.asarray(row[f"state.{key}"],dtype=np.float32)[None,None] for key in GROUPS},
                       "language":{LANGUAGE:[[row[f"language.{LANGUAGE}"]]]}}
        start_time = perf_counter()
        output, _ = policy.get_action(observation)
        latency.append((perf_counter()-start_time)*1000)
        channels = []
        for key,(start,end) in GROUPS.items():
            chunk = np.asarray(output[key])
            if chunk.ndim != 3 or chunk.shape[0] != 1 or chunk.shape[1] < 1 or chunk.shape[2] != end-start:
                raise ValueError(f"Unexpected {key} output {chunk.shape}")
            if not np.isfinite(chunk).all():
                raise ValueError(f"Nonfinite {key} output")
            channels.append(chunk[0,0])
        action = np.concatenate(channels)
        try:
            validate_action(action)
        except ValueError:
            rejected += 1
        errors.append(abs(action-np.concatenate([row[f"action.{key}"] for key in GROUPS])))
    errors = np.asarray(errors)
    print(json.dumps(dict(frames=len(errors),rejected=rejected,
                          arm_mae_rad=float(errors[:,:10].mean()), hand_mae_normalized=float(errors[:,10:].mean()),
                          latency_ms=latency)))


if __name__ == "__main__":
    main()
