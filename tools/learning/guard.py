"""Validate the named action contract before handing targets to a simulator sink."""
import json
from pathlib import Path
import time
from xml.etree import ElementTree

import numpy as np
from .data import NAMES

URDF = Path(__file__).resolve().parents[2]/"assets/robots/g1-23-inspire-dfx/independent-drives/full.urdf"


def bounds():
    joints = {item.attrib["name"]: item.find("limit") for item in ElementTree.parse(URDF).findall("joint")}
    return np.array([[float(joints[name].attrib[key]) for name in NAMES[:10]] + [value]*12
                     for key, value in (("lower",0.), ("upper",1.))])


LIMITS = bounds()


def validate_action(action):
    action = np.asarray(action)
    if action.shape != (22,) or not np.isfinite(action).all():
        raise ValueError("Expected 22 finite named channels")
    if np.any(action < LIMITS[0]) or np.any(action > LIMITS[1]):
        raise ValueError("Action exceeds arm or normalized DFX limits")
    return action


class ActionGate:
    """Fail closed on stale observations, out-of-range targets, or loss of updates.

    The caller polls check() in its own execution loop and owns the stop callback.
    """
    def __init__(self, send, stop, timeout_s=0.25, clock=time.monotonic):
        if not 0 < timeout_s <= 1:
            raise ValueError("Invalid watchdog interval")
        self.send, self.stop, self.clock = send, stop, clock
        self.timeout = timeout_s
        self.last = clock()
        self.active = True

    def trip(self):
        if self.active:
            self.active = False
            self.stop()

    def check(self):
        if self.clock() - self.last >= self.timeout:
            self.trip()
        return self.active

    def submit(self, action, observed_at):
        now = self.clock()
        if not self.check() or not 0 <= now - observed_at < self.timeout:
            self.trip()
            raise ValueError("Stale observation or stopped action sink")
        try:
            value = validate_action(action)
            self.send(dict(zip(NAMES, value.tolist())))
        except Exception:
            self.trip()
            raise
        self.last = now
