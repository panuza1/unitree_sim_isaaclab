#!/usr/bin/env python3
"""Finite G129 + Inspire task smoke using the IsaacLab 3.0 AppLauncher API."""
import argparse
import os
from pathlib import Path
import sys
import types

project = Path(__file__).resolve().parents[1]
os.environ.setdefault("PROJECT_ROOT", str(project))
sys.path.insert(0, str(project))

parser = argparse.ArgumentParser()
parser.add_argument("--task", default="Isaac-PickPlace-Cylinder-G129-Inspire-Joint")
parser.add_argument("--steps", type=int, default=120)
args = parser.parse_args()
if args.steps < 1:
    parser.error("--steps must be positive")

from isaaclab.app import AppLauncher

app = AppLauncher(headless=True, enable_cameras=True, device="cuda:0").app
env = None
try:
    import gymnasium as gym
    import torch

    # The preserved task package imports its DDS registry even in offline mode.
    # Provide an inert registry here so this smoke test cannot initialize DDS
    # or publish to a simulator/robot network.
    class OfflineDDSRegistry:
        @staticmethod
        def get_object(_name):
            return None

        @staticmethod
        def unregister_object(_name):
            return None

    dds_module = types.ModuleType("dds.dds_master")
    dds_module.dds_manager = OfflineDDSRegistry()
    sys.modules["dds.dds_master"] = dds_module

    import tasks  # noqa: F401; registers the preserved Unitree task package
    # The 0.54 observation helper caches tensors with the joint tensor's device
    # object. IsaacLab 3 uses a wrapper there, so provide an equivalent simple
    # state observation for this isolated compatibility smoke.
    def compatible_joint_observation(env):
        robot = env.scene["robot"].data
        ids = torch.tensor(
            [0, 3, 6, 9, 13, 17, 1, 4, 7, 10, 14, 18, 2, 5, 8, 11, 15, 19, 21, 23, 25, 27, 12, 16, 20, 22, 24, 26, 28],
            dtype=torch.long,
            device=torch.device(str(robot.joint_pos.device)),
        )
        return torch.cat(
            (robot.joint_pos[:, ids], robot.joint_vel[:, ids], robot.applied_torque[:, ids]), dim=1
        )

    from isaaclab.sim import SimulationCfg
    from isaaclab_physx.physics import PhysxCfg
    from isaaclab_tasks.utils.parse_cfg import parse_env_cfg

    # Unitree's preserved IsaacLab 0.54 task config writes legacy `sim.physx`
    # settings. IsaacLab 3 moved those same settings to `sim.physics`.
    def legacy_physx_config(sim_cfg):
        if sim_cfg.physics is None:
            sim_cfg.physics = PhysxCfg()
        return sim_cfg.physics

    SimulationCfg.physx = property(legacy_physx_config)

    cfg = parse_env_cfg(args.task, device="cuda:0", num_envs=1)
    cfg.observations.policy.robot_joint_state.func = compatible_joint_observation

    def compatible_inspire_observation(env):
        from tasks.common_observations.inspire_state import resolve_inspire_joint_indices

        robot = env.scene["robot"].data
        ids = torch.tensor(
            resolve_inspire_joint_indices(robot.joint_names),
            dtype=torch.long,
            device=torch.device(str(robot.joint_pos.device)),
        )
        return torch.cat(
            (robot.joint_pos[:, ids], robot.joint_vel[:, ids], robot.applied_torque[:, ids]), dim=1
        )

    cfg.observations.policy.robot_inspire_state.func = compatible_inspire_observation
    print("MARKER before_gym_make", flush=True)
    env = gym.make(args.task, cfg=cfg).unwrapped
    env.reset()
    print(f"TASK_READY {args.task} actions={env.action_manager.total_action_dim}", flush=True)
    action = torch.zeros((env.num_envs, env.action_manager.total_action_dim), device=env.device)
    with torch.inference_mode():
        for i in range(args.steps):
            env.step(action)
    robot = env.scene["robot"]
    if not bool(torch.isfinite(robot.data.joint_pos).all()):
        raise RuntimeError("non-finite G129 joint state")
    print(
        f"G129_INSPIRE_SMOKE_PASS steps={args.steps} joints={len(robot.data.joint_names)} "
        f"action_dim={env.action_manager.total_action_dim} device={env.device}",
        flush=True,
    )
finally:
    if env is not None:
        env.close()
    app.close()
