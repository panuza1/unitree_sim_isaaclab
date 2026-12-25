"""Map a validated offline action into the existing IsaacLab DFX articulation."""
import json
from pathlib import Path

from .data import NAMES
from .guard import validate_action


def fixture_target(path, robot, drive, home):
    record = json.loads(Path(path).read_text())
    if record["fixture"] is not True or not record["actions"]:
        raise ValueError("This open-loop simulator check requires accepted fixture actions")
    action = validate_action(record["actions"][0])
    target = home.clone()
    for name, value in zip(NAMES[:10], action[:10]):
        target[:,robot.data.joint_names.index(name)] = float(value)
    for side, start in (("left",10),("right",16)):
        for index, value in zip(drive.channels[side],action[start:start+6]):
            limit = drive.source_limits[index]
            target[:,index] = limit["lower"] + (1-float(value))*(limit["upper"]-limit["lower"])
    return drive.apply_followers(target)
