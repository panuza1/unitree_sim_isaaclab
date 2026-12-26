"""One seed-0 simulation replay with a temporary left DFX effort limit."""
import runpy
import sys
import types
from pathlib import Path

root = Path(__file__).resolve().parent
prior = root.parent / "step3e-side-power"


def run(ctx):
    robot, names, drive = ctx["robot"], ctx["names"], ctx["drive"]
    wp, torch = ctx["wp"], ctx["torch"]
    joints = sorted([*drive.channels["left"], *[i for i in drive.followers if names[i].startswith("L_")]])
    if len(joints) != 12 or joints != [i for i, name in enumerate(names) if name.startswith("L_")]:
        raise RuntimeError("Unexpected left DFX mapping")

    def read():
        return wp.to_torch(robot.root_view.get_dof_max_forces()).cpu().clone()

    original = read()
    expected = original.clone()
    expected[0, joints] = 2.0

    def verify(phase, target):
        actual = read()
        cached = robot.data.joint_effort_limits.torch.cpu()
        if not torch.equal(actual, target) or not torch.equal(cached, target):
            raise RuntimeError(f"Effort limit readback mismatch during {phase}")
        ctx["record"](type="effort_check", phase=phase, limits_Nm=dict(zip(names, actual[0].tolist())))

    verify("baseline", original)
    if not torch.all(original[0, joints] == 1.0):
        raise RuntimeError("Unexpected baseline limit")
    try:
        robot.write_joint_effort_limit_to_sim_index(limits=2.0, joint_ids=joints)
        verify("test", expected)
        runpy.run_path(str(prior / "grasp.py"))["run"](ctx)
    finally:
        robot.write_joint_effort_limit_to_sim_index(limits=1.0, joint_ids=joints)
        verify("restored", original)


if __name__ == "__main__":
    hook = types.ModuleType("grasp")
    hook.run = run
    sys.modules["grasp"] = hook
    runpy.run_path(str(prior / "replay.py"), run_name="__main__")
