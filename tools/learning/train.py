"""Launch native ACT or GR00T training after dataset validation and approval."""
import argparse
import json
from pathlib import Path
import runpy
import sys


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("model", choices=("act","gr00t"))
    parser.add_argument("dataset", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--base-model", type=Path)
    parser.add_argument("--steps", required=True, type=int)
    parser.add_argument("--approved", action="store_true", help="Assert separate operator training approval")
    args = parser.parse_args()
    if not args.approved or args.steps < 1:
        parser.error("Positive step count and separate training approval required")
    metadata = json.loads((args.dataset/"splits.json").read_text())
    if metadata.get("fixture") is not False:
        parser.error("Training requires verified real demonstrations")
    if args.output.exists():
        parser.error("Choose a new output directory")
    from .data import episodes
    raw = {path.parent.name: value for path,value,_ in episodes(Path(metadata["raw"]),False)}
    if not all(raw[name]["success"] for name in metadata["splits"]["train"]):
        parser.error("All training episodes must be labeled successful")
    train = (args.dataset/"train").resolve()
    if args.model == "act":
        from .data import validate
        validate(Path(metadata["raw"]),args.dataset,False)
        sys.argv = ["lerobot-train","--policy.type=act","--policy.device=cuda",
                    "--policy.push_to_hub=false","--dataset.repo_id=local/g1_23_dfx-train",
                    f"--dataset.root={train}","--dataset.video_backend=pyav",
                    "--batch_size=8","--num_workers=2", f"--output_dir={args.output}",
                    f"--steps={args.steps}"]
        runpy.run_module("lerobot.scripts.lerobot_train",run_name="__main__")
    else:
        if args.base_model is None or not args.base_model.is_dir():
            parser.error("--base-model must point to the local N1.6 base checkpoint")
        from gr00t.configs import base_config
        from gr00t.data.dataset.lerobot_episode_loader import LeRobotEpisodeLoader
        from .g123_modality import CONFIG
        loader = LeRobotEpisodeLoader(train,CONFIG,video_backend="opencv")
        for index in range(len(loader)):
            if len(loader[index]) < 16:
                parser.error("GR00T requires at least 16 frames per training episode")
        get_config = base_config.get_default_config
        def config_with_opencv():
            config = get_config()
            config.data.video_backend = "opencv"
            return config
        base_config.get_default_config = config_with_opencv
        sys.argv = ["launch_finetune","--base-model-path",str(args.base_model.resolve()),
            "--dataset-path",str(train),"--embodiment-tag","NEW_EMBODIMENT",
            "--modality-config-path",str(Path(__file__).with_name("g123_modality.py").resolve()),
            "--output-dir",str(args.output.resolve()),"--max-steps",str(args.steps),
            "--num-gpus","1","--global-batch-size","4"]
        runpy.run_module("gr00t.experiment.launch_finetune",run_name="__main__")


if __name__ == "__main__":
    main()
