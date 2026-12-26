"""Check the labeled stress fixture through the native policy input and output paths."""
import argparse
import json
from pathlib import Path
from time import perf_counter

import numpy as np
import torch

from .data import NAMES, REPO, ROBOT, VISION
from .guard import validate_action


def memory():
    return {name: round(value / 2**20, 2) for name, value in {
        "peak_allocated_mib": torch.cuda.max_memory_allocated(),
        "peak_reserved_mib": torch.cuda.max_memory_reserved(),
    }.items()}


def benchmark(infer, observations):
    latency, rejected = [], 0
    torch.cuda.reset_peak_memory_stats()
    for index, observation in enumerate(observations):
        torch.cuda.synchronize()
        start = perf_counter()
        chunk = np.asarray(infer(observation))
        torch.cuda.synchronize()
        latency.append((perf_counter() - start) * 1000)
        assert chunk.ndim == 2 and chunk.shape[-1] == len(NAMES)
        assert np.isfinite(chunk).all()
        if index >= 3:
            try:
                validate_action(chunk[0])
            except ValueError:
                rejected += 1
    warm = latency[3:]
    return {"first_ms": latency[0], "warm_samples": len(warm),
            "warm_median_ms": float(np.median(warm)),
            "warm_p95_ms": float(np.percentile(warm, 95)), "latency_ms": latency,
            "chunk_shape": list(chunk.shape), "warm_first_action_rejections": rejected,
            **memory()}


def act(root, profile):
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from lerobot.policies.act.configuration_act import ACTConfig
    from lerobot.policies.factory import make_policy, make_pre_post_processors

    cfg = ACTConfig(device="cuda", **profile["policy"], pretrained_backbone_weights=None)
    datasets = {
        split: LeRobotDataset(f"{REPO}-{split}", root=root / split, video_backend="pyav",
                             delta_timestamps={"action": [i / 30 for i in range(cfg.chunk_size)]})
        for split in ("train", "validation", "test")
    }
    for dataset in datasets.values():
        assert dataset.fps == 30 and dataset.meta.robot_type == ROBOT
        assert list(dataset.features[VISION]["shape"]) == [96, 128, 3]
        for name in ("observation.state", "action"):
            assert dataset.features[name]["names"] == NAMES
            assert dataset.features[name]["dtype"] == "float32"
    train = datasets["train"]
    for key, shape in (("observation.state", (22,)), ("action", (22,)), (VISION, (3, 1, 1))):
        for statistic in ("mean", "std"):
            value = np.asarray(train.meta.stats[key][statistic])
            assert value.shape == shape and np.isfinite(value).all()
            if statistic == "std":
                assert (value >= 0).all()
    policy = make_policy(cfg, ds_meta=train.meta)
    pre, post = make_pre_post_processors(cfg, dataset_stats=train.meta.stats)
    batch_size = profile["batch_size"]
    raw = next(iter(torch.utils.data.DataLoader(train, batch_size=batch_size,
                                               num_workers=profile["num_workers"])))
    batch = pre(raw)
    assert list(batch[VISION].shape) == [batch_size, 3, 96, 128]
    assert list(batch["action"].shape) == [batch_size, cfg.chunk_size, len(NAMES)]
    assert all(torch.isfinite(batch[key]).all() for key in (VISION, "observation.state", "action"))
    state_stats = train.meta.stats["observation.state"]
    expected_state = (raw["observation.state"].numpy() - state_stats["mean"]) / (state_stats["std"] + 1e-8)
    np.testing.assert_allclose(batch["observation.state"].cpu().numpy(), expected_state, atol=1e-5)
    restored = post(batch["action"]).cpu().numpy()
    np.testing.assert_allclose(restored, raw["action"].numpy(), atol=1e-6, rtol=0)
    validation = datasets["validation"]
    last = validation[len(validation) - 1]
    assert not last["pad.time.action"][0] and last["pad.time.action"][1:].all()
    torch.cuda.reset_peak_memory_stats()
    policy.train()
    loss, losses = policy(batch)
    assert torch.isfinite(loss) and np.isfinite(losses["kld_loss"])
    policy.eval()
    validate_raw = next(iter(torch.utils.data.DataLoader(validation, batch_size=batch_size)))
    validation_loss, _ = policy(pre(validate_raw))
    assert torch.isfinite(validation_loss)
    forward = {"action_shape": list(batch["action"].shape), "loss": float(loss),
               "validation_loss": float(validation_loss), **losses, **memory()}
    observations = [{key: item[key] for key in (VISION, "observation.state")}
                    for item in (datasets["test"][i * 17] for i in range(23))]
    inference = benchmark(lambda obs: post(policy.predict_action_chunk(pre(obs))).cpu().numpy()[0],
                          observations)
    return {"split_frames": {key: len(value) for key, value in datasets.items()},
            "action_roundtrip_max_error": float(np.max(np.abs(restored - raw["action"].numpy()))),
            "episode_end_padding_verified": True, "forward": forward, "inference": inference}


def gr00t(root, source, checkpoint, profile):
    import pandas as pd
    import pyarrow.parquet as pq
    from gr00t.data.dataset.sharded_single_step_dataset import ShardedSingleStepDataset
    from gr00t.data.embodiment_tags import EmbodimentTag
    from gr00t.policy.gr00t_policy import Gr00tPolicy
    from .g123_modality import CONFIG, GROUPS, LANGUAGE

    tag = EmbodimentTag.NEW_EMBODIMENT
    policy = Gr00tPolicy(embodiment_tag=tag, model_path=str(checkpoint), device="cuda:0")
    assert policy.get_modality_config() == CONFIG
    shard = ShardedSingleStepDataset(root / "train", tag, CONFIG, video_backend="opencv",
                                     shard_size=64, episode_sampling_rate=0.02)
    shard.set_processor(policy.processor)
    policy.processor.train()
    samples = shard.get_shard(0)
    print(f"GR00T processed {len(samples)} native shard samples", flush=True)
    batch_size = profile["global_batch_size"]
    batch = next(iter(torch.utils.data.DataLoader(samples, batch_size=batch_size,
                                                 collate_fn=policy.collate_fn)))
    batch_inputs = batch["inputs"]
    action = batch_inputs["action"]
    mask = batch_inputs["action_mask"].bool()
    assert action.shape[0] == batch_size and mask.sum().item() == batch_size * 16 * len(NAMES)
    assert mask[:, :16, :22].all() and torch.isfinite(action).all()
    assert torch.isfinite(batch_inputs["state"]).all()
    torch.cuda.reset_peak_memory_stats()
    policy.model.train()
    output = policy.model(**batch)
    assert torch.isfinite(output["loss"])
    policy.model.eval()
    forward = {"action_shape": list(action.shape), "active_action_shape": [batch_size, 16, 22],
               "loss": float(output["loss"]), "native_shard_samples": len(samples), **memory()}
    policy.processor.eval()

    split_frames = {}
    for split in ("train", "validation", "test"):
        source_data = pd.concat([pq.read_table(path).to_pandas()
                                 for path in sorted((source / split / "data").rglob("*.parquet"))])
        source_data = source_data.sort_values("index")
        converted = pd.concat([pq.read_table(path).to_pandas()
                               for path in sorted((root / split / "data").rglob("*.parquet"))])
        converted = converted.sort_values("index")
        for key in ("episode_index", "frame_index", "task_index", "index"):
            np.testing.assert_array_equal(source_data[key], converted[key])
        for key in ("observation.state", "action"):
            np.testing.assert_array_equal(np.stack(source_data[key]), np.stack(converted[key]))
        split_frames[split] = len(converted)
    train_episode = shard.episode_loader[0]
    first_parquet = next((root / "train" / "data").rglob("episode_000000.parquet"))
    first_episode = pq.read_table(first_parquet, columns=["action", "observation.state"]).to_pandas()
    expected = {key: np.stack(train_episode[f"action.{key}"].iloc[:16]) for key in GROUPS}
    expected_state = {key: np.stack(train_episode[f"state.{key}"].iloc[:1]) for key in GROUPS}
    for key, (start, end) in GROUPS.items():
        np.testing.assert_array_equal(expected[key], np.stack(first_episode["action"].iloc[:16])[:, start:end])
        np.testing.assert_array_equal(expected_state[key],
                                      np.stack(first_episode["observation.state"].iloc[:1])[:, start:end])
    processor = policy.processor.state_action_processor
    states = processor.apply_state(expected_state, tag.value)
    actions = processor.apply_action(expected, tag.value, state=expected_state)
    assert all(np.isfinite(value).all() for value in (*states.values(), *actions.values()))
    restored_states = processor.unapply_state(states, tag.value)
    for key in GROUPS:
        np.testing.assert_allclose(restored_states[key], expected_state[key], atol=1e-5, rtol=0)
    decoded = policy.processor.decode_action(np.concatenate(list(actions.values()), axis=-1)[None], tag)
    for key in GROUPS:
        np.testing.assert_allclose(decoded[key][0], expected[key], atol=1e-5, rtol=0)
    from gr00t.data.dataset.lerobot_episode_loader import LeRobotEpisodeLoader
    validation = LeRobotEpisodeLoader(root / "validation", CONFIG, video_backend="opencv")
    validation_episode = validation[0]
    validation_samples = [shard.get_datapoint(validation_episode, 0)]
    validation_output = policy.model(**policy.collate_fn(validation_samples))
    assert torch.isfinite(validation_output["loss"])
    print("GR00T forward and normalization checks passed", flush=True)
    forward["validation_loss"] = float(validation_output["loss"])
    test = LeRobotEpisodeLoader(root / "test", CONFIG, video_backend="opencv")
    frames = test[0]
    observations = []
    for i in range(23):
        row = frames.iloc[i * 17]
        observations.append({"video": {"head": np.asarray(row["video.head"])[None, None]},
                             "state": {key: np.asarray(row[f"state.{key}"], dtype=np.float32)[None, None]
                                       for key in GROUPS},
                             "language": {LANGUAGE: [[row[f"language.{LANGUAGE}"]]]}})

    def infer(obs):
        output, _ = policy.get_action(obs)
        return np.concatenate([output[key][0] for key in GROUPS], axis=-1)

    return {"split_frames": split_frames, "v2_channel_values_and_indices_match_v3": True,
            "action_roundtrip_max_error": float(max(np.max(np.abs(decoded[k][0] - expected[k]))
                                                    for k in GROUPS)),
            "forward": forward, "inference": benchmark(infer, observations)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", choices=("act", "gr00t"))
    parser.add_argument("dataset", type=Path)
    parser.add_argument("profiles", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--converted", type=Path)
    parser.add_argument("--checkpoint", type=Path)
    args = parser.parse_args()
    manifest = json.loads((args.dataset / "splits.json").read_text())
    if manifest.get("fixture") is not True:
        parser.error("Readiness checks require labeled fixture data")
    if args.model == "gr00t" and (not args.converted or not args.checkpoint
                                  or not (args.checkpoint / "FIXTURE_ONLY").is_file()):
        parser.error("GR00T requires the converted fixture and fixture processor checkpoint")
    profile = json.loads(args.profiles.read_text())[args.model]
    torch.manual_seed(42)
    with torch.inference_mode():
        if args.model == "act":
            metrics = act(args.dataset, profile)
        else:
            assert json.loads((args.converted / "splits.json").read_text()) == manifest
            metrics = gr00t(args.converted, args.dataset, args.checkpoint, profile)
    metrics.update(device=torch.cuda.get_device_name(), torch_version=torch.__version__,
                   cuda_version=torch.version.cuda, fixture=True)
    with args.output.open("x") as file:
        json.dump(metrics, file, indent=2)
        file.write("\n")


if __name__ == "__main__":
    main()
