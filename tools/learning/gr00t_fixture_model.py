"""Attach fixture-only processor metadata to frozen official N1.6 base weights."""
import argparse
import json
from pathlib import Path

from gr00t.data.dataset.lerobot_episode_loader import LeRobotEpisodeLoader
from gr00t.data.utils import to_json_serializable
from .g123_modality import CONFIG


def main():
    p = argparse.ArgumentParser()
    p.add_argument("dataset", type=Path)
    p.add_argument("official_base", type=Path)
    p.add_argument("output", type=Path)
    args = p.parse_args()
    if json.loads((args.dataset/"splits.json").read_text())["fixture"] is not True:
        p.error("This processor may only be generated from labeled fixtures")
    train = LeRobotEpisodeLoader(args.dataset/"train", CONFIG, video_backend="opencv")
    args.output.mkdir(parents=True, exist_ok=False)
    for source in args.official_base.iterdir():
        if source.name not in ("processor_config.json","statistics.json"):
            (args.output/source.name).symlink_to(source.resolve())
    config = json.loads((args.official_base/"processor_config.json").read_text())
    serialized = to_json_serializable({"new_embodiment":CONFIG})
    for dest, source in zip(serialized["new_embodiment"]["action"]["action_configs"], CONFIG["action"].action_configs):
        for key in ("rep","type","format"):
            dest[key] = getattr(source,key).name
    config["processor_kwargs"]["modality_configs"] = serialized
    (args.output/"processor_config.json").write_text(json.dumps(config,indent=2))
    (args.output/"statistics.json").write_text(json.dumps(
        {"new_embodiment":train.get_dataset_statistics()},indent=2))
    (args.output/"FIXTURE_ONLY").write_text("Frozen base model with synthetic statistics. No training or deployment.\n")


if __name__ == "__main__":
    main()
