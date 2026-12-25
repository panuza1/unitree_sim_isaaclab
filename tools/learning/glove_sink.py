"""Jetson W4 proposal receiver. Dry run is the default, with no DDS initialization."""
import argparse
import json
import selectors
import sys
import time
from threading import Lock

from .data import HAND


def target(packet, side, now, previous):
    stamp = packet["time_ns"]
    named = packet["targets"]
    if (packet["side"] != side or type(stamp) is not int or stamp <= previous
        or not 0 <= now-stamp < 250_000_000 or set(named) != set(HAND)
        or any(type(value) is not int or not 0 <= value <= 1000 for value in named.values())):
        raise ValueError("Stale or invalid glove proposal")
    return stamp, [named[name]/1000 for name in HAND]


def hardware_sink(interface, side):
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import MotorCmds_, MotorStates_
    from unitree_sdk2py.idl.default import unitree_go_msg_dds__MotorCmd_

    ChannelFactoryInitialize(0, interface)
    samples = {}
    lock = Lock()
    def state(msg):
        with lock:
            samples["state"] = (time.monotonic(), [float(joint.q) for joint in msg.states])
    subscriber = ChannelSubscriber("rt/inspire/state",MotorStates_)
    subscriber.Init(state,1)
    publisher = ChannelPublisher("rt/inspire/cmd",MotorCmds_)
    publisher.Init()
    offset = 6 if side == "left" else 0
    initial = None
    def send(requested):
        nonlocal initial
        with lock:
            stamp, measured = samples.get("state",(0,[]))
        if time.monotonic()-stamp >= .25 or len(measured)!=12 or not all(0<=v<=1 for v in measured):
            raise ValueError("Missing or invalid DFX feedback")
        if initial is None:
            initial = measured[:]
        # Start at measured angles and retain the inactive hand's initial pose.
        for i, value in enumerate(requested, offset):
            initial[i] = min(max(value, initial[i]-.04), initial[i]+.04)
        message = MotorCmds_()
        message.cmds = [unitree_go_msg_dds__MotorCmd_() for _ in initial]
        for joint, value in zip(message.cmds, initial):
            joint.q = value
        if publisher.Write(message) is False:
            raise RuntimeError("DFX write failed")
    def close():
        publisher.Close()
        subscriber.Close()
    return send, close


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--side", choices=("left","right"), required=True)
    p.add_argument("--interface")
    p.add_argument("--operator-armed", action="store_true")
    args = p.parse_args()
    if args.operator_armed and not args.interface:
        p.error("--operator-armed requires explicit DDS interface")
    selector = selectors.DefaultSelector()
    selector.register(sys.stdin, selectors.EVENT_READ)
    send = lambda values: print(json.dumps(dict(zip(HAND,values))),flush=True)
    close = lambda: None
    previous = 0
    last_write = 0.0
    try:
        # Give the SSH producer time to load the calibration and acquire its first frame.
        while selector.select(15 if previous == 0 else .25):
            line = sys.stdin.readline(4096)
            if not line:
                return
            stamp, values = target(json.loads(line),args.side,time.time_ns(),previous)
            if args.operator_armed and previous == 0:
                send, close = hardware_sink(args.interface,args.side)
                # The operator arms with the glove stationary at the measured hand pose.
                # Wait for an initial state packet before accepting the next proposal.
                time.sleep(.1)
                continue_arm = time.time_ns()-stamp < 250_000_000
                if not continue_arm:
                    raise ValueError("Glove sample expired while connecting DDS")
            previous = stamp
            now = time.monotonic()
            if now-last_write >= .095:
                send(values)
                last_write = now
    finally:
        selector.close()
        close()


if __name__ == "__main__":
    main()
