"""Run existing grasp gates and audit the contact sensor without changing physics."""
import json
import runpy
import sys
import types
from pathlib import Path

prior = Path(__file__).resolve().parent.parent / "step3e-side-power"


def run(ctx):
    args, robot, wp = ctx["args"], ctx["robot"], ctx["wp"]
    indices = [i for i, n in enumerate(ctx["names"]) if n.startswith("L_")]
    effort = wp.to_torch(robot.root_view.get_dof_max_forces())
    assert len(indices) == 12 and bool((effort[0, indices] == 1).all())
    ctx["record"](type="geometry_effort_readback", value_Nm=1, joint_count=len(indices))
    sensor = ctx["contact_sensor"]
    view = sensor.contact_view

    def array(value):
        return value if isinstance(value, ctx["torch"].Tensor) else wp.to_torch(value)

    with args.csv.with_name("contact-audit.jsonl").open("w") as audit:
        class ContactView:
            def get_contact_data(self, dt):
                data = view.get_contact_data(dt)
                matrix = array(view.get_contact_force_matrix(dt))[0]
                audit.write(json.dumps({
                    "matrix_N": matrix.tolist(),
                    "filter_paths": [str(p) for p in sensor.cfg.filter_prim_paths_expr],
                    "bottle_net_normal_N": array(view.get_net_contact_forces(dt))[0].tolist(),
                    "reported_points": int(array(data[4]).sum()),
                }) + "\n")
                return data

            def get_friction_data(self, dt):
                return view.get_friction_data(dt)

        class Sensor:
            contact_view = ContactView()
        # The staging helpers retain their original sensor via their own closure.
        ctx["contact_sensor"] = Sensor()
        runpy.run_path(str(prior / "grasp.py"))["run"](ctx)


if __name__ == "__main__":
    hook = types.ModuleType("grasp")
    hook.run = run
    sys.modules["grasp"] = hook
    runpy.run_path(str(prior / "replay.py"), run_name="__main__")
