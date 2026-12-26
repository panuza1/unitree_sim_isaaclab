"""Validate XR episodes, export with LeRobot and replay the saved data offline."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

GROUPS = ("left_arm", "right_arm", "left_ee", "right_ee")
ARM = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll")
HAND = ("pinky", "ring", "middle", "index", "thumb_bend", "thumb_rotation")
NAMES = [f"{side}_{joint}_joint" for side in ("left", "right") for joint in ARM]
NAMES += [f"{side}_dfx_{axis}" for side in ("left", "right") for axis in HAND]
VISION = "observation.images.head"
ROBOT = "g1_23_inspire_rh56_dfx"
REPO = "local/g1_23_dfx"


def vector(block):
    parts = [np.asarray(block[group]["qpos"], dtype=np.float32) for group in GROUPS]
    if [part.shape for part in parts] != [(5,), (5,), (6,), (6,)]:
        raise ValueError("Expected left/right 5-arm and left/right 6-hand channels")
    value = np.concatenate(parts)
    if not np.isfinite(value).all() or np.any((value[10:] < 0) | (value[10:] > 1)):
        raise ValueError("Nonfinite value or DFX channel outside normalized range")
    return value


def episodes(root, fixture):
    for path in sorted(root.glob("episode_*/data.json")):
        episode = json.loads(path.read_text())
        info = episode["info"]
        if info.get("fixture") is not fixture or info.get("robot_type") != ROBOT:
            raise ValueError(f"Unexpected or unlabeled embodiment/provenance in {path}")
        if info.get("joint_order") != NAMES or info.get("action_semantics") != "published_absolute":
            raise ValueError(f"Unverified joint order or action semantics in {path}")
        outcome = episode.get("success")
        if type(outcome) is not bool:
            raise ValueError(f"Explicit boolean episode outcome required in {path}")
        task = episode["text"]["goal"].strip()
        fps = info["image"]["fps"]
        if not isinstance(fps, (int, float)) or not np.isfinite(fps) or fps <= 0 or int(fps) != fps:
            raise ValueError("Expected a positive integral frame rate")
        frames = episode["data"]
        if not task or len(frames) < 2:
            raise ValueError(f"Missing task or insufficient frames in {path}")
        previous = previous_camera = 0
        for i, frame in enumerate(frames):
            ts = frame["monotonic_ns"]
            capture = frame["camera_receive_ns"]
            stamps = [capture, frame["arm_state_ns"], frame["arm_command_ns"],
                      frame["hand_state_ns"], frame["hand_command_ns"]]
            if (frame["idx"] != i or capture <= previous_camera or
                (previous and not 0 < ts - previous <= 1.5e9 / fps) or
                any(type(stamp) is not int or not 0 <= ts-stamp <= 1.5e9/fps for stamp in stamps)):
                raise ValueError(f"Missing, repeated, stale, or unsynchronized frame {path}:{i}")
            previous, previous_camera = ts, capture
            image = read_image(path.parent, frame)
            if image.ndim != 3 or image.shape[2] != 3:
                raise ValueError("Expected three-channel head frame")
            vector(frame["states"])
            vector(frame["actions"])
        yield path, episode, int(fps)


def read_image(parent, frame):
    path = (parent / frame["colors"]["color_0"]).resolve()
    if not path.is_relative_to(parent.resolve()):
        raise ValueError("Camera image outside episode")
    bgr = cv2.imread(str(path))
    if bgr is None:
        raise ValueError(f"Missing/invalid camera frame {path}")
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


def fixture(root):
    root.mkdir(parents=True, exist_ok=False)
    for ep in range(5):
        directory = root / f"episode_{ep:04d}"
        directory.mkdir()
        data = []
        for i in range(32):
            path = f"{i:06d}.jpg"
            image = np.full((96, 128, 3), 30 + ep * 20, np.uint8)
            cv2.circle(image, (20+i*2, 45), 8, (0, 20, 255), -1)
            if not cv2.imwrite(str(directory / path), image):
                raise OSError("Fixture image write failed")
            ts = 1_000_000_000 + round(i*1e9/30)
            values = [0.02 * np.sin(i / 8)] * 10 + [0.75-i/100] * 12
            def groups(values):
                return {group: {"qpos": values[start:end]}
                        for group, start, end in zip(GROUPS, (0, 5, 10, 16), (5, 10, 16, 22))}
            data.append(dict(idx=i, monotonic_ns=ts, camera_receive_ns=ts-5_000_000,
                             arm_state_ns=ts-4_000_000, hand_state_ns=ts-4_000_000,
                             arm_command_ns=ts-2_000_000, hand_command_ns=ts-2_000_000,
                             colors={"color_0": path}, states=groups(values), actions=groups(values)))
        (directory/"data.json").write_text(json.dumps(dict(
            info=dict(fixture=True, robot_type=ROBOT, joint_order=NAMES,
                      action_semantics="published_absolute", image={"fps": 30}),
            text={"goal": "FIXTURE ONLY: pick up the bottle and place it in the box"},
            success=ep != 4, data=data)))


def stage_complete(raw, output):
    """Stage explicitly labeled episodes after an interrupted recording, preserving originals."""
    directories = sorted(path for path in raw.glob("episode_*") if path.is_dir())
    if not directories:
        raise ValueError("No episode directories found")
    selected, excluded = [], []
    for directory in directories:
        path = directory / "data.json"
        if not path.is_file():
            excluded.append({"episode": directory.name, "reason": "missing_json"})
            continue
        try:
            episode = json.loads(path.read_text())
        except json.JSONDecodeError:
            excluded.append({"episode": path.parent.name, "reason": "malformed_json"})
            continue
        if type(episode.get("success")) is not bool:
            excluded.append({"episode": path.parent.name, "reason": "unlabeled_outcome"})
        else:
            selected.append(path.parent)
    output.mkdir(parents=True, exist_ok=False)
    for directory in selected:
        (output / directory.name).symlink_to(directory.resolve(), target_is_directory=True)
    manifest = {"raw": str(raw.resolve()), "included": [p.name for p in selected],
                "excluded": excluded}
    (output / "recovery.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(json.dumps(manifest, indent=2))


def export(raw, output, is_fixture):
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from lerobot.configs.video import RGBEncoderConfig
    entries = list(episodes(raw, is_fixture))
    if len(entries) < 3:
        raise ValueError("At least three episodes required for disjoint splits")
    shape = read_image(entries[0][0].parent, entries[0][1]["data"][0]).shape
    fps = entries[0][2]
    if is_fixture:
        groups = {"train": entries[:-2], "validation": entries[-2:-1], "test": entries[-1:]}
    else:
        successes = [entry for entry in entries if entry[1]["success"]]
        failures = [entry for entry in entries if not entry[1]["success"]]
        if len(successes) < 3:
            raise ValueError("At least three successful episodes are required for real-data splits")
        groups = {"train": successes[:-2], "validation": successes[-2:-1],
                  "test": successes[-1:] + failures}
    output.mkdir(parents=True, exist_ok=False)
    for split, items in groups.items():
        features = {key: {"dtype":"float32", "shape":(22,), "names":NAMES}
                    for key in ("observation.state", "action")}
        features[VISION] = {"dtype":"video", "shape":shape, "names":["height","width","channels"]}
        features["episode_success"] = {"dtype":"bool", "shape":(1,), "names":None}
        dataset = LeRobotDataset.create(f"{REPO}-{split}", fps, features, root=output/split,
                                       robot_type=ROBOT, video_backend="pyav",
                                       rgb_encoder=RGBEncoderConfig(vcodec="h264"))
        for path, episode, rate in items:
            if rate != fps:
                raise ValueError("All episodes must have the same rate")
            for frame in episode["data"]:
                image = read_image(path.parent, frame)
                if image.shape != shape:
                    raise ValueError("Camera resolution changed")
                dataset.add_frame({VISION:image, "observation.state": vector(frame["states"]),
                                   "action":vector(frame["actions"]), "task":episode["text"]["goal"],
                                   "episode_success": np.array([episode["success"]], dtype=bool)})
            dataset.save_episode()
        dataset.finalize()
    (output/"splits.json").write_text(json.dumps({"fixture":is_fixture, "raw":str(raw.resolve()),
        "splits":{key:[str(path.parent.name) for path, _, _ in items] for key, items in groups.items()}}, indent=2))


def validate(raw, output, is_fixture):
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    metadata = json.loads((output/"splits.json").read_text())
    assert metadata["fixture"] is is_fixture
    source = {path.parent.name: ep for path, ep, _ in episodes(raw, is_fixture)}
    identities = sum(metadata["splits"].values(), [])
    if len(identities) != len(set(identities)) or set(identities) != set(source):
        raise ValueError("Split leakage or missing episodes")
    for split, ids in metadata["splits"].items():
        dataset = LeRobotDataset(f"{REPO}-{split}", root=output/split, video_backend="pyav")
        cursor = 0
        for eid, identity in enumerate(ids):
            ep = source[identity]
            for fid, raw_frame in enumerate(ep["data"]):
                frame = dataset[cursor]
                if int(frame["episode_index"]) != eid or int(frame["frame_index"]) != fid:
                    raise ValueError("Replay frame identity mismatch")
                if abs(float(frame["timestamp"])-fid/dataset.fps) > 1e-4:
                    raise ValueError("LeRobot frame timestamp mismatch")
                if frame["task"] != ep["text"]["goal"] or bool(frame["episode_success"]) != ep["success"]:
                    raise ValueError("Task or outcome mismatch")
                for name, group in (("observation.state","states"),("action","actions")):
                    np.testing.assert_array_equal(frame[name].numpy(), vector(raw_frame[group]))
                if frame[VISION].shape[0] != 3 or not frame[VISION].isfinite().all():
                    raise ValueError("Decoded RGB frame invalid")
                cursor += 1
        if cursor != len(dataset):
            raise ValueError("Unexpected extra frames")
        print(f"{split}: {len(ids)} episodes, {cursor} decoded and replay-checked frames")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("command", choices=("fixture", "stage-complete", "export", "validate"))
    parser.add_argument("raw", type=Path)
    parser.add_argument("output", type=Path, nargs="?")
    parser.add_argument("--fixture", action="store_true")
    args = parser.parse_args()
    if args.command == "fixture":
        fixture(args.raw)
    else:
        if args.output is None:
            parser.error("output required")
        if args.command == "stage-complete":
            stage_complete(args.raw, args.output)
        else:
            (export if args.command == "export" else validate)(args.raw, args.output, args.fixture)


if __name__ == "__main__":
    main()
