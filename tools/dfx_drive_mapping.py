"""Expand six ordered DFX master targets into independent USD drive targets."""
import json


class DfxDriveMapping:
    def __init__(self, manifest, joint_names):
        metadata = json.loads(manifest.read_text())
        if metadata["drive_representation"] != "independent_revolute_drives":
            raise ValueError("DFX drive manifest has an unsupported representation")
        index = {name: i for i, name in enumerate(joint_names)}
        if len(index) != len(joint_names):
            raise ValueError("Duplicate runtime joint names")
        self.mounts = metadata["mounts"]
        self.hands = metadata["hands"]
        self.channels = {}
        self.followers = {}
        self.source_limits = {}
        for side, hand in self.hands.items():
            self.channels[side] = tuple(index[name] for name in hand["channels"])
            self.source_limits.update({index[name]: limits for name, limits in hand["source_limits"].items()})
            for name, relation in hand["followers"].items():
                self.followers[index[name]] = (
                    index[relation["leader"]], relation["multiplier"], relation["offset_rad"]
                )

    def apply_followers(self, targets):
        for index, (leader, ratio, offset) in self.followers.items():
            targets[..., index] = ratio * targets[..., leader] + offset
        return targets
