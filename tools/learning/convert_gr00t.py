"""Use upstream N1.6 v3→v2 conversion with a PyAV segment reader on GB10."""
import argparse
import importlib.util
import json
from pathlib import Path

import av

ROOT = Path(__file__).resolve().parents[2]
GROUPS = {"left_arm": (0,5), "right_arm": (5,10), "left_hand": (10,16), "right_hand": (16,22)}


def segment(source, target, *, start, end):
    target.parent.mkdir(parents=True, exist_ok=True)
    with av.open(str(source)) as src, av.open(str(target), "w") as dst:
        stream = src.streams.video[0]
        fps = stream.average_rate
        if not fps:
            raise ValueError(f"No frame rate in {source}")
        count = round((end-start)*float(fps))
        video = dst.add_stream("libx264", rate=fps)
        video.width, video.height = stream.width, stream.height
        video.pix_fmt = "yuv420p"
        actual = 0
        for frame in src.decode(video=0):
            if frame.time is None:
                raise ValueError("Video frame has no timestamp")
            if frame.time < start-0.5/float(fps):
                continue
            if actual == count:
                break
            frame.pts = actual
            from fractions import Fraction
            frame.time_base = Fraction(1, 1)/fps
            for packet in video.encode(frame):
                dst.mux(packet)
            actual += 1
        if actual != count:
            raise ValueError(f"Video segment has {actual} frames, expected {count}")
        for packet in video.encode():
            dst.mux(packet)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    spec = importlib.util.spec_from_file_location("native_converter",
        ROOT/"archive/source-Isaac-GR00T/scripts/lerobot_conversion/convert_v3_to_v2.py")
    converter = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(converter)
    args.output.mkdir(parents=True, exist_ok=False)
    provenance = json.loads((args.source/"splits.json").read_text())
    for split in provenance["splits"]:
        source, dest = args.source/split, args.output/split
        dest.mkdir()
        converter.validate_local_dataset_version(source)
        episodes = converter.load_episode_records(source)
        info = converter.load_info(source)
        keys = ["observation.images.head"]
        chunks = info["chunks_size"]
        converter.convert_info(source, dest, episodes, keys)
        converter.copy_global_stats(source, dest)
        converter.convert_tasks(source, dest)
        converter.convert_data(source, dest, episodes, chunks)
        converter._extract_video_segment = segment
        converter.convert_videos(source, dest, episodes, keys, chunks)
        converter.convert_episodes_metadata(dest, episodes)
        layout = {key: {"start":start, "end":end} for key,(start,end) in GROUPS.items()}
        (dest/"meta/modality.json").write_text(json.dumps({
            "state": layout, "action": layout, "video": {"head":{"original_key": keys[0]}},
            "annotation":{"human.task_description":{"original_key":"task_index"}},
        },indent=2))
    (args.output/"splits.json").write_text(json.dumps(provenance,indent=2))


if __name__ == "__main__":
    main()
