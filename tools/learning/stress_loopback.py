"""Thirty-minute isolated DDS/ZMQ capture using the production recorder."""
import argparse
import json
import queue
import sys
from pathlib import Path
from threading import Event, Thread
import time

import cv2
import numpy as np
import zmq
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher
from unitree_sdk2py.idl.default import (unitree_hg_msg_dds__LowCmd_, unitree_hg_msg_dds__LowState_,
    unitree_go_msg_dds__MotorCmd_, unitree_go_msg_dds__MotorState_)
from unitree_sdk2py.idl.unitree_go.msg.dds_ import MotorCmds_, MotorStates_

from . import record


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--duration', type=float, default=1800)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    stop = Event()
    context = zmq.Context()
    publisher = context.socket(zmq.PUB)
    port = publisher.bind_to_random_port('tcp://127.0.0.1')
    ChannelFactoryInitialize(173, 'lo')
    arm_state, arm_action = unitree_hg_msg_dds__LowState_(), unitree_hg_msg_dds__LowCmd_()
    hand_state, hand_action = MotorStates_(), MotorCmds_()
    hand_state.states = [unitree_go_msg_dds__MotorState_() for _ in range(12)]
    hand_action.cmds = [unitree_go_msg_dds__MotorCmd_() for _ in range(12)]
    messages = (arm_state, arm_action, hand_state, hand_action)
    channels = []
    for topic, message in zip(('rt/lowstate', 'rt/arm_sdk', 'rt/inspire/state', 'rt/inspire/cmd'), messages):
        channel = ChannelPublisher(topic, type(message))
        channel.Init()
        channels.append(channel)
    keys = queue.SimpleQueue()
    class Keyboard:
        def readline(self):
            return keys.get() + '\n'

    def controls():
        if stop.wait(2):
            return
        started = time.monotonic()
        episode = 0
        while not stop.is_set():
            keys.put('s')
            remaining = args.duration - (time.monotonic() - started)
            if remaining <= 0 or stop.wait(min(55, remaining)):
                break
            if time.monotonic() - started >= args.duration:
                break
            keys.put('f' if episode % 5 == 4 else 'e')
            episode += 1
            if stop.wait(2):
                return
        # Quitting while recording exercises the writer's incomplete-episode recovery.
        keys.put('q')

    def feed():
        deadline = time.monotonic()
        step = 0
        with (args.output / 'published.jsonl').open('w', buffering=1) as log:
            while not stop.is_set():
                for index, joint in enumerate(arm_state.motor_state):
                    joint.q = index * .001 + .01 * np.sin(step / 31)
                for index, joint in enumerate(arm_action.motor_cmd):
                    joint.q = index * .002 + .02 * np.sin(step / 29)
                for index, joint in enumerate(hand_state.states):
                    joint.q = .30 + .01 * index
                for index, joint in enumerate(hand_action.cmds):
                    joint.q = .55 + .01 * index
                for channel, message in zip(channels, messages):
                    channel.Write(message)
                # Two large binary rows encode a 24-bit sequence number robustly after JPEG.
                image = np.full((96, 128, 3), 64, np.uint8)
                for bit in range(24):
                    x, y = 4 + (bit % 12) * 10, 4 + (bit // 12) * 14
                    image[y:y+10, x:x+8] = 240 if (step >> bit) & 1 else 10
                cv2.circle(image, (20 + step % 80, 60), 7, (0, 10, 240), -1)
                ok, jpeg = cv2.imencode('.jpg', image)
                if not ok:
                    raise RuntimeError('Fixture image encoding failed')
                publisher.send(jpeg.tobytes())
                log.write(json.dumps({'seq': step, 'sent_ns': time.monotonic_ns()}) + '\n')
                step += 1
                deadline += 1 / 30
                stop.wait(max(0, deadline - time.monotonic()))

    old_stdin, old_argv = sys.stdin, sys.argv
    sys.stdin = Keyboard()
    sys.argv = ['record', '--interface', 'lo', '--camera', '127.0.0.1', '--arm-topic', 'rt/arm_sdk',
                '--output', str(args.output / 'raw'), '--task',
                'FIXTURE ONLY: pick up the bottle and place it in the box', '--fixture-camera-port', str(port)]
    threads = [Thread(target=worker, daemon=True) for worker in (feed, controls)]
    start = time.monotonic()
    for thread in threads:
        thread.start()
    try:
        record.main()
    finally:
        stop.set()
        keys.put('q')
        for thread in threads:
            thread.join()
        for channel in channels:
            channel.Close()
        publisher.close(linger=0)
        context.term()
        sys.stdin, sys.argv = old_stdin, old_argv
        (args.output / 'runtime.json').write_text(json.dumps({'wall_seconds': time.monotonic() - start}) + '\n')


if __name__ == '__main__':
    main()
