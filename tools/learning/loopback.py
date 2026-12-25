"""Drive the actual read-only recorder with isolated loopback fixture messages."""
import argparse
import queue
import sys
from threading import Event, Thread
import time

import cv2
import numpy as np
import zmq
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher
from unitree_sdk2py.idl.default import (
    unitree_hg_msg_dds__LowCmd_, unitree_hg_msg_dds__LowState_,
    unitree_go_msg_dds__MotorCmd_, unitree_go_msg_dds__MotorState_,
)
from unitree_sdk2py.idl.unitree_go.msg.dds_ import MotorCmds_, MotorStates_

from . import record


def main():
    p = argparse.ArgumentParser()
    p.add_argument("output")
    args = p.parse_args()
    stop = Event()
    context = zmq.Context()
    publisher = context.socket(zmq.PUB)
    port = publisher.bind_to_random_port("tcp://127.0.0.1")
    # Publisher and recorder share the same process and fixture-only participant.
    ChannelFactoryInitialize(173,"lo")
    arm_state, arm_action = unitree_hg_msg_dds__LowState_(), unitree_hg_msg_dds__LowCmd_()
    hand_state, hand_action = MotorStates_(),MotorCmds_()
    hand_state.states = [unitree_go_msg_dds__MotorState_() for _ in range(12)]
    hand_action.cmds = [unitree_go_msg_dds__MotorCmd_() for _ in range(12)]
    for i,joint in enumerate(hand_state.states):
        joint.q = .68 + .01*i
    for i,joint in enumerate(hand_action.cmds):
        joint.q = .70 + .01*i
    channels = []
    for topic,message in zip(("rt/lowstate","rt/arm_sdk","rt/inspire/state","rt/inspire/cmd"),
                             (arm_state,arm_action,hand_state,hand_action)):
        channel = ChannelPublisher(topic,type(message))
        channel.Init()
        channels.append((channel,message))
    keys = queue.SimpleQueue()
    class Keyboard:
        def readline(self):
            return keys.get()+"\n"

    def controls():
        if stop.wait(1):
            return
        for episode in range(5):
            keys.put("s")
            if stop.wait(1.5):
                return
            keys.put("f" if episode==4 else "e")
            if stop.wait(1.2):
                return
        keys.put("q")

    def feed():
        step = 0
        deadline = time.monotonic()
        while not stop.is_set():
            target = .01*np.sin(step/10)
            for joint in arm_action.motor_cmd:
                joint.q = target
            for joint in arm_state.motor_state:
                joint.q = target*.8
            for channel,message in channels:
                channel.Write(message)
            image = np.full((96,128,3), 64, np.uint8)
            cv2.circle(image,(20+step%80,45),7,(0,10,240),-1)
            ok,jpeg = cv2.imencode(".jpg",image)
            if not ok:
                raise RuntimeError("Fixture image encoding failed")
            publisher.send(jpeg.tobytes())
            step += 1
            deadline += 1/30
            stop.wait(max(0.,deadline-time.monotonic()))

    old_stdin, old_argv = sys.stdin,sys.argv
    sys.stdin = Keyboard()
    sys.argv = ["record","--interface","lo","--camera","127.0.0.1","--arm-topic","rt/arm_sdk",
                "--output",args.output,"--task","FIXTURE ONLY: pick up the bottle and place it in the box",
                "--fixture-camera-port",str(port)]
    threads = [Thread(target=worker,daemon=True) for worker in (feed,controls)]
    started = time.perf_counter()
    for thread in threads:
        thread.start()
    try:
        record.main()
        print(f"Loopback runtime {time.perf_counter()-started:.2f} s on GB10")
    finally:
        stop.set()
        keys.put("q")
        for thread in threads:
            thread.join()
        for channel,_ in channels:
            channel.Close()
        publisher.close(linger=0)
        context.term()
        sys.stdin,sys.argv = old_stdin,old_argv


if __name__ == "__main__":
    main()
