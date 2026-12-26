"""Check the simulator's contact-force scale against the bottle's static weight."""
import json
import runpy
import statistics
import sys
import types
from pathlib import Path


def run(ctx):
    sim, obj, robot = (ctx[name] for name in ("sim", "obj", "robot"))
    args, dt, torch, wp = (ctx[name] for name in ("args", "dt", "torch", "wp"))
    nominal = ctx["nominal"]

    def tensor(array):
        return array if isinstance(array, torch.Tensor) else wp.to_torch(array)

    view = sim.physics_sim_view
    bottle = view.create_rigid_body_view("/World/Object")
    net_view = view.create_rigid_contact_view("/World/Object")
    colliders = json.loads((Path(__file__).resolve().parent.parent /
                            "step1c/colliders.json").read_text())
    partners = [item["path"] for item in colliders["table"]]
    table_view = view.create_rigid_contact_view("/World/Object", partners, max_contact_data_count=32)
    mass = float(tensor(bottle.get_masses()).reshape(-1)[0])
    weight = mass * abs(args.physics_gravity)
    samples = []
    for step in range(40):
        robot.set_joint_position_target(nominal)
        ctx["set_feedforward"]()
        robot.write_data_to_sim()
        obj.write_data_to_sim()
        sim.step(render=False)
        robot.update(dt)
        obj.update(dt)
        net_z = float(tensor(net_view.get_net_contact_forces(dt=dt))[0, 2])
        filtered_z = float(tensor(table_view.get_contact_force_matrix(dt=dt))[0, :, 2].sum())
        force, _, normal, _, count, start = map(tensor, table_view.get_contact_data(dt=dt))
        patch_z = sum(float(force[k].reshape(-1)[0] * normal[k, 2])
                      for length, offset in zip(count[0].tolist(), start[0].tolist())
                      for k in range(offset, offset + length))
        samples.append({"step": step, "bottle_net_z_N": net_z,
                        "table_filtered_z_N": filtered_z, "table_patch_z_N": patch_z,
                        "robot_contact_N": ctx["robot_contact_sample"]()[0]})
    means = {name: statistics.mean(row[name] for row in samples)
             for name in ("bottle_net_z_N", "table_filtered_z_N", "table_patch_z_N", "robot_contact_N")}
    summary = {"weight_N": weight, "dt_s": dt, "means": means,
               "table_filter_paths": partners, "samples": samples}
    args.csv.write_text(json.dumps(summary, indent=2) + "\n")
    ctx["record"](type="force_units_audit", weight_N=weight, dt_s=dt, means=means)


if __name__ == "__main__":
    root = Path(__file__).resolve().parent
    fixture = types.ModuleType("grasp")
    fixture.run = run
    sys.modules["grasp"] = fixture
    runpy.run_path(str(root.parent / "step3e-side-power/replay.py"), run_name="__main__")
