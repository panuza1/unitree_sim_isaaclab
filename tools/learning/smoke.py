"""Test recorder lifecycle, sample timing, policy action guard, and glove mapping."""
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from .data import NAMES, ROBOT, episodes, fixture, stage_complete
from .glove_sink import target
from .guard import ActionGate
from .record import Recorder, grouped


class PipelineSmoke(unittest.TestCase):
    def test_episode_writer_round_trip(self):
        with tempfile.TemporaryDirectory() as directory:
            recorder = Recorder(directory, task_goal="FIXTURE ONLY", rerun_log=False,
                                image_size=[128,96], frequency=30)
            recorder.info.update(robot_type=ROBOT, fixture=True, joint_order=NAMES,
                                 action_semantics="published_absolute")
            try:
                self.assertTrue(recorder.create_episode())
                for idx in range(3):
                    timestamp = 1_000_000_000 + round(idx*1e9/30)
                    sample = grouped([0.1]*10, [0.7]*12)
                    stamps = {key: timestamp-5_000_000 for key in
                              ("arm_state","arm_command","hand_state","hand_command")}
                    recorder.add_sample(np.zeros((96,128,3),np.uint8),sample,sample,stamps,timestamp)
                recorder.finish(True)
            finally:
                recorder.close()
            root = Path(directory)
            path, episode, _ = next(episodes(root,True))
            self.assertTrue(episode["success"])
            self.assertEqual(len(episode["data"]),3)
            (path.parent/episode["data"][1]["colors"]["color_0"]).unlink()
            with self.assertRaisesRegex(ValueError,"Missing/invalid"):
                list(episodes(root,True))

    def test_stage_preserves_incomplete_and_keeps_complete_episodes(self):
        with tempfile.TemporaryDirectory() as directory:
            raw, staged = Path(directory) / "raw", Path(directory) / "staged"
            fixture(raw)
            incomplete = raw / "episode_0000" / "data.json"
            incomplete.write_text('{"data": [')
            unlabeled = raw / "episode_0001" / "data.json"
            value = json.loads(unlabeled.read_text())
            value["success"] = None
            unlabeled.write_text(json.dumps(value))
            original = incomplete.read_bytes()
            stage_complete(raw, staged)
            manifest = json.loads((staged / "recovery.json").read_text())
            self.assertEqual([x["reason"] for x in manifest["excluded"]],
                             ["malformed_json", "unlabeled_outcome"])
            self.assertEqual(len(list(episodes(staged, True))), 3)
            self.assertEqual(incomplete.read_bytes(), original)
            with self.assertRaises(FileExistsError):
                stage_complete(raw, staged)

    def test_watchdog_and_invalid_actions(self):
        now = [1.0]
        messages, stops = [], []
        gate = ActionGate(messages.append,lambda: stops.append(True),clock=lambda: now[0])
        action = [0.0]*10+[0.7]*12
        gate.submit(action,1.0)
        self.assertEqual(list(messages[0]),NAMES)
        now[0] += .251
        self.assertFalse(gate.check())
        with self.assertRaises(ValueError):
            gate.submit(action,now[0])
        self.assertEqual(len(stops),1)
        for bad in (action[:-1], [np.nan,*action[1:]], [9,*action[1:]], [*action[:-1],1.01]):
            gate = ActionGate(messages.append,lambda: None,clock=lambda: now[0])
            with self.assertRaises(ValueError):
                gate.submit(bad,now[0])
            self.assertFalse(gate.active)
        self.assertEqual(len(messages),1)

    def test_close_finalizes_unlabeled_episode(self):
        with tempfile.TemporaryDirectory() as directory:
            recorder = Recorder(directory, rerun_log=False)
            self.assertTrue(recorder.create_episode())
            recorder.close()
            episode = json.loads(Path(recorder.json_path).read_text())
            self.assertIsNone(episode["success"])
            self.assertEqual(episode["data"], [])
            self.assertFalse(recorder.worker_thread.is_alive())

    def test_glove_order_and_stale(self):
        from .data import HAND
        packet = dict(side="left",time_ns=1_000_000_000,
                      targets={name: idx*100 for idx,name in enumerate(reversed(HAND))})
        stamp, values = target(packet,"left",1_010_000_000,0)
        self.assertEqual(values,[.5,.4,.3,.2,.1,0.])
        for previous, now in ((stamp,1_010_000_000),(0,1_251_000_000)):
            with self.assertRaises(ValueError):
                target(packet,"left",now,previous)


if __name__ == "__main__":
    unittest.main()
