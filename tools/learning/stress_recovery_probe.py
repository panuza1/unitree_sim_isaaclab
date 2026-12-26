"""Check interrupted recorder preservation and safe restart in a temporary directory."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import time

from .data import episodes
from .record import Recorder


CHILD = '''
import os
import sys
import time
import numpy as np
from tools.learning.record import Recorder, grouped

writer = Recorder(sys.argv[1], rerun_log=False)
assert writer.create_episode()
sample = grouped([0.1] * 10, [0.7] * 12)
now = time.monotonic_ns()
stamps = {name: now for name in ("arm_state", "arm_command", "hand_state", "hand_command")}
writer.add_sample(np.zeros((96, 128, 3), dtype=np.uint8), sample, sample, stamps, now)
writer.item_data_queue.join()
open(os.path.join(sys.argv[1], "ready"), "w").close()
time.sleep(60)
'''


def main():
    with tempfile.TemporaryDirectory() as directory:
        root = Path(directory)
        child = subprocess.Popen([sys.executable, '-c', CHILD, directory])
        try:
            deadline = time.monotonic() + 20
            while not (root / 'ready').exists() and child.poll() is None and time.monotonic() < deadline:
                time.sleep(.05)
            if not (root / 'ready').exists():
                raise RuntimeError('Recorder child failed to become ready')
        finally:
            child.kill()
            child.wait()
        old = next(root.glob('episode_*/data.json'))
        original = old.read_bytes()
        try:
            json.loads(original)
            malformed = False
        except json.JSONDecodeError:
            malformed = True
        writer = Recorder(directory, rerun_log=False)
        try:
            assert writer.create_episode()
            new = Path(writer.json_path)
            writer.finish(False)
        finally:
            writer.close()
        result = {
            'signal': 'SIGKILL',
            'interrupted_json_malformed': malformed,
            'interrupted_preserved': old.read_bytes() == original,
            'restart_created_distinct_episode': new != old,
            'new_episode_finalized': json.loads(new.read_text())['success'] is False,
        }
        try:
            list(episodes(root, True))
            result['export_rejects_incomplete'] = False
        except (json.JSONDecodeError, ValueError):
            result['export_rejects_incomplete'] = True
        if not all(value for key, value in result.items() if key != 'signal'):
            raise AssertionError(result)
        print(json.dumps(result))


if __name__ == '__main__':
    main()
