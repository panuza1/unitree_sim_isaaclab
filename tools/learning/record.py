"""Read-only GB10 recorder. Reuses XR EpisodeWriter and TeleImager configuration."""
import argparse
import queue
from threading import Lock, Thread
import time

import cv2
import numpy as np
import zmq
from teleimager.image_client import ImageConfigClient
from teleop.utils.episode_writer import EpisodeWriter
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_go.msg.dds_ import MotorCmds_, MotorStates_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_

from .data import GROUPS, NAMES, ROBOT, vector

ARM_IDS = (15,16,17,18,19,22,23,24,25,26)
HAND_IDS = tuple(range(6,12)) + tuple(range(6))


class Recorder(EpisodeWriter):
    success = None

    def add_sample(self, frame, state, action, ts, now):
        self.item_id += 1
        self.item_data_queue.put(dict(idx=self.item_id, colors={"color_0":frame},
            states=state, actions=action, monotonic_ns=now, camera_receive_ns=now,
            **{f"{key}_ns":stamp for key, stamp in ts.items()}))

    def finish(self, success):
        self.success = success
        self.save_episode()

    def _save_episode(self):
        with open(self.json_path, "a", encoding="utf-8") as file:
            value = "null" if self.success is None else str(self.success).lower()
            file.write(f'\n], "success": {value}\n}}')
        with self._save_lock:
            self.need_save = False
            self.is_available = True


def grouped(arm, hand):
    return {group: {"qpos": values} for group, values in
            zip(GROUPS, (arm[:5],arm[5:],hand[:6],hand[6:]))}


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--interface", required=True)
    p.add_argument("--camera", required=True)
    p.add_argument("--arm-topic", required=True, choices=["rt/lowcmd","rt/arm_sdk"])
    p.add_argument("--output", required=True)
    p.add_argument("--fps", type=int, default=30)
    p.add_argument("--task", required=True)
    p.add_argument("--fixture-camera-port", type=int, help="Enable labeled loopback-only fixture capture")
    args = p.parse_args()
    if not 1 <= args.fps <= 60 or not args.task.strip():
        p.error("Expected 1–60 FPS and a task instruction")
    fixture = args.fixture_camera_port is not None
    if fixture:
        if args.interface != "lo" or args.camera != "127.0.0.1" or not args.task.startswith("FIXTURE ONLY"):
            p.error("Fixture requires loopback and explicit fixture task labeling")
        head = dict(enable_zmq=True, zmq_port=args.fixture_camera_port, image_shape=[96,128,3])
    else:
        config = ImageConfigClient(args.camera)
        try:
            head = config.get_cam_config()["head_camera"]
        finally:
            config.close()
    ChannelFactoryInitialize(173 if fixture else 0, args.interface)
    if not head["enable_zmq"]:
        raise ValueError("Head camera must supply the TeleImager ZMQ JPEG feed")

    data = {}
    lock = Lock()
    subscribers = []
    def subscribe(key, topic, message_type, field, indices):
        def update(message):
            stamp = time.monotonic_ns()
            motors = getattr(message, field)
            if len(motors) <= max(indices):
                return
            with lock:
                data[key] = (stamp, [float(motors[index].q) for index in indices])
        channel = ChannelSubscriber(topic, message_type)
        channel.Init(update, 1)
        subscribers.append(channel)
    context = zmq.Context()
    camera = context.socket(zmq.SUB)
    camera.setsockopt(zmq.SUBSCRIBE,b"")
    camera.setsockopt(zmq.CONFLATE,1)
    camera.connect(f"tcp://{args.camera}:{head['zmq_port']}")
    writer = None
    commands = queue.SimpleQueue()
    def keyboard():
        try:
            while True:
                command = input().strip().lower()
                commands.put(command)
                if command == "q":
                    break
        except EOFError:
            commands.put("q")

    try:
        subscribe("arm_state","rt/lowstate",LowState_,"motor_state",ARM_IDS)
        subscribe("arm_command",args.arm_topic,LowCmd_,"motor_cmd",ARM_IDS)
        subscribe("hand_state","rt/inspire/state",MotorStates_,"states",HAND_IDS)
        subscribe("hand_command","rt/inspire/cmd",MotorCmds_,"cmds",HAND_IDS)
        writer = Recorder(args.output, task_goal=args.task, frequency=args.fps,
                          image_size=list(reversed(head["image_shape"][:2])), rerun_log=False)
        writer.success = None
        writer.info.update(robot_type=ROBOT, fixture=fixture, joint_order=NAMES,
                           action_semantics="published_absolute", clock="gb10_receive_monotonic_ns",
                           camera_config=head, arm_topic=args.arm_topic)
        Thread(target=keyboard, daemon=True).start()
        print("Enter s to start, e to save success, f to save failure, or q to quit.",flush=True)
        running = False
        max_age = 1.5e9 / args.fps
        while True:
            if not commands.empty():
                command = commands.get()
                if command == "q":
                    break
                if command == "s" and not running and writer.create_episode():
                    running, writer.success = True, None
                if command in ("e","f") and running:
                    writer.finish(command == "e")
                    running = False
            if not camera.poll(30):
                continue
            payload = camera.recv()
            with lock:
                now = time.monotonic_ns()
                snapshot = data.copy()
            if not running or len(snapshot) != 4 or any(now-t > max_age for t, _ in snapshot.values()):
                continue
            if writer.item_data_queue.qsize() >= args.fps:
                writer.finish(None)
                running = False
                print("Episode invalidated due to recorder backlog", flush=True)
                continue
            stamps = {key:stamp for key,(stamp,_) in snapshot.items()}
            state = grouped(snapshot["arm_state"][1], snapshot["hand_state"][1])
            action = grouped(snapshot["arm_command"][1], snapshot["hand_command"][1])
            vector(state)
            vector(action)
            bgr = cv2.imdecode(np.frombuffer(payload, np.uint8), cv2.IMREAD_COLOR)
            if bgr is not None:
                writer.add_sample(bgr, state, action, stamps, now)
    finally:
        camera.close(linger=0)
        context.term()
        for subscriber in subscribers:
            subscriber.Close()
        if writer is not None:
            writer.close()


if __name__ == "__main__":
    main()
