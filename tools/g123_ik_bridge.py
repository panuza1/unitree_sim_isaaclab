"""Local JSON-line transport for upstream G1_23 Pinocchio FK and CasADi IK."""
import json
import select
import subprocess
from pathlib import Path

WORKER = Path(__file__).resolve()
TV_PYTHON = Path.home() / "miniconda3/envs/tv/bin/python"


class G123IkBridge:
    def __init__(self, record):
        self.record = record
        self.sequence = 0

    def __enter__(self):
        self.child = subprocess.Popen(
            [str(TV_PYTHON), "-u", str(WORKER)], stdin=subprocess.PIPE,
            stdout=subprocess.PIPE, text=True, bufsize=1,
        )
        try:
            self.names = self.call("names")["names"]
        except BaseException:
            self.__exit__(None, None, None)
            raise
        return self

    def __exit__(self, *_):
        self.child.stdin.close()
        try:
            self.child.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.child.kill()
            self.child.wait()

    def call(self, operation, **fields):
        self.sequence += 1
        request = {"id": self.sequence, "operation": operation, **fields}
        self.child.stdin.write(json.dumps(request, allow_nan=False) + "\n")
        self.child.stdin.flush()
        if not select.select([self.child.stdout], [], [], 30)[0]:
            raise RuntimeError(f"IK subprocess timed out on {operation}")
        reply = json.loads(self.child.stdout.readline())
        self.record(type="ik_ipc", request=request, reply=reply)
        if reply.get("id") != self.sequence or "error" in reply:
            raise RuntimeError(f"Invalid or stale IK reply: {reply}")
        return reply


def serve():
    import contextlib
    import sys
    import numpy as np

    with contextlib.redirect_stdout(sys.stderr):
        from init_existing_g123_ik import ik, pinocchio

    model = ik.reduced_robot.model
    # Upstream appends its two palm frames after RobotWrapper creates Data.
    ik.reduced_robot.data = model.createData()
    frame_ids = {"left": ik.L_hand_id, "right": ik.R_hand_id}
    names = list(model.names)[1:]
    assert len(names) == model.nq == 10
    indices = {name: model.joints[model.getJointId(name)].idx_q for name in names}

    def named(vector):
        return {name: float(vector[i]) for name, i in indices.items()}

    def forward(q):
        pinocchio.framesForwardKinematics(model, ik.reduced_robot.data, q)
        return {side: ik.reduced_robot.data.oMf[index].homogeneous.tolist()
                for side, index in frame_ids.items()}

    for line in sys.stdin:
        request = json.loads(line)
        reply = {"id": request["id"]}
        try:
            op = request["operation"]
            if op == "names":
                reply["names"] = names
            else:
                state = request["joints_rad"]
                if set(state) != set(names):
                    raise ValueError("Joint names differ from upstream model")
                q = np.zeros(10)
                for name, index in indices.items():
                    q[index] = state[name]
                if not np.isfinite(q).all():
                    raise ValueError("Non-finite joint state")
                if op == "fk":
                    reply.update(joints_rad=named(q), palms=forward(q))
                elif op == "reset_filter":
                    # Simulation waypoint solves need a fresh seed; stale
                    # teleoperation smoothing history can blend unrelated poses.
                    ik.smooth_filter._data_queue.clear()
                    ik.smooth_filter._filtered_data = q.copy()
                    ik.init_data = q.copy()
                    reply.update(joints_rad=named(q), palms=forward(q))
                elif op == "solve":
                    targets = [np.asarray(request["palms"][side], dtype=float) for side in frame_ids]
                    if any(t.shape != (4, 4) or not np.isfinite(t).all() for t in targets):
                        raise ValueError("Invalid palm target")
                    with contextlib.redirect_stdout(sys.stderr):
                        solution, _ = ik.solve_ik(*targets, current_lr_arm_motor_q=q)
                    if not ik.opti.stats().get("success") or not np.isfinite(solution).all():
                        raise RuntimeError("Upstream solver failed")
                    reply.update(joints_rad=named(solution), palms=forward(solution))
                elif op == "gravity":
                    # Reuse the upstream G1_23 reduced model's inverse dynamics.
                    # At zero velocity and acceleration, RNEA returns g(q).
                    zero = np.zeros(model.nv)
                    gravity = pinocchio.rnea(model, ik.reduced_robot.data, q, zero, zero)
                    if not np.isfinite(gravity).all():
                        raise ValueError("Non-finite Pinocchio gravity feedforward")
                    reply.update(joints_rad=named(q), gravity_effort_nm=named(gravity))
                else:
                    raise ValueError(f"Unknown operation {op}")
        except Exception as exc:
            reply["error"] = str(exc)
        print(json.dumps(reply, allow_nan=False), flush=True)


if __name__ == "__main__":
    serve()
