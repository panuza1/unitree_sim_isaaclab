"""Run the existing Windows W4 preview and forward its named proposals over SSH."""
import argparse
import json
import subprocess
import sys


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--jetson", required=True)
    p.add_argument("--side", choices=("left","right"), required=True)
    p.add_argument("remote_command", help="Preconfigured Jetson command reading JSON lines from stdin")
    args, w4_args = p.parse_known_args()
    # Run from the VRTRIX checkout, or put it on PYTHONPATH.
    from app.w4_common import run
    from teleop.controller import TeleopController
    original = TeleopController.tick
    ssh = ["ssh", "-T", "-o", "BatchMode=yes", "-o", "PreferredAuthentications=publickey",
           "-o", "StrictHostKeyChecking=yes", args.jetson, args.remote_command]
    with subprocess.Popen(ssh,
                          stdin=subprocess.PIPE, text=True) as remote:
        last_stamp = 0
        def publish_preview(self, state, now, wall_time):
            nonlocal last_stamp
            snapshot = original(self, state, now, wall_time)
            if remote.poll() is not None:
                raise RuntimeError("Jetson receiver closed")
            if snapshot and state is not None and not snapshot.stale and snapshot.targets:
                stamp = round(state.timestamp * 1e9)
                if stamp <= last_stamp:
                    return snapshot
                target = {axis.name:value for axis,value in snapshot.targets.items()}
                newest = dict(side=args.side, time_ns=stamp, targets=target)
                remote.stdin.write(json.dumps(newest,allow_nan=False)+"\n")
                remote.stdin.flush()
                last_stamp = stamp
            return snapshot
        TeleopController.tick = publish_preview
        try:
            return run(read_only=True,argv=["--hand",args.side,*w4_args])
        finally:
            TeleopController.tick = original
            remote.stdin.close()


if __name__ == "__main__":
    sys.exit(main())
