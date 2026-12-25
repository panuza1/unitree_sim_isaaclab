# Codex execution instructions · Humanoid Master Plan v3.0

## Start here

Project root is `~/Documents/jeng/humanoid-vla/`. Use [MASTER_PLAN.md](MASTER_PLAN.md) for objectives, constraints and phase gates. Use [TASKS.md](TASKS.md) as the authoritative task status and next-task register. Use this file for execution rules. Keep run artifacts as the record of what was measured. [progress.md](progress.md) is the dated work log and [HANDOFF.md](HANDOFF.md) points to the current task and work in flight. [README.md](README.md) remains the project entry point. Resolve historical discrepancies using the task register and linked evidence. Current instructions and explicit approvals from the user govern scope.

Simulation execution is authorized through Phase 5 subject to its gates. P1, P2 and P3.01 have passed. See the current P3.02 checkpoint in [TASKS.md](TASKS.md) and [HANDOFF.md](HANDOFF.md).

## Execute one bounded task

1. Read the active task, dependencies and exact gates. Confirm the task is within the latest authorization. Check current Git status and artifacts touched by the task so user changes and previous runs are preserved.
2. Reuse the closest existing path. Use the pinned 6.1 runtime interpreter from `runtime/IsaacLab-v3.0.0-EA/.venv/bin/python` for project scripts, from the working directory required by the tool. If using a package runner, prevent environment synchronization. Keep the 5.1 environment, upstream checkouts and reference assets intact. Use the existing `tv` interpreter for upstream G1_23 IK once its gate opens.
3. For simulation use the offline actuator path. Keep DDS, SDK actuation and real robot interfaces outside the simulation process. Pin the baseline seed, backend, asset and physics settings. State the hypothesis and expected observation before changing one variable on a copy. Capture first failure as well as final outcome. Make the smallest project-side fix supported by evidence.
4. Verify each acceptance predicate and record the denominator for trial metrics. A successful process exit counts only for the criteria it measured. Use measured joint and object state for motion gates. Keep pass, partial, fail and unfinished results distinguishable. Exercise fallbacks only at the conditions in the task register, with separate labels and evidence.
5. Save artifacts under `results/v3/<task-id>/<run-id>/`. Include the exact working directory, invocation and relevant non-secret environment settings. Record revisions, asset/config hashes, physics backend, dt, solver settings, flags, device, seed, exit status and metrics. For a fault, record the first affected sample and preceding trace. For accepted motion, save video tied to the same run. Update `TASKS.md` with status, evidence and next task. Add a concise entry to `progress.md` and refresh the active pointer in `HANDOFF.md`. Follow the scope of the user's approval before starting the next task.

Apply KISS and No Overengineering through a minimal adapter and one testable scenario. Apply Goal-Oriented and Execution First by choosing an experiment that decides the next change. Apply Reuse Before Rebuild by starting with the existing asset generator, smoke runner, scene, IK, recorder and replay tooling. Apply Practical Engineering and Completion First by closing one measurable gate at a time. Skip repeated audits and generic parameter sweeps. Keep historical commands available as references. Use bounded debugging limits in [TASKS.md](TASKS.md), then report the remaining blocker and the evidence needed to resolve it.

## Decisions and approvals

- Review simulator or embodiment changes before promoting them. G1_29 can reproduce a reference behavior or exercise a separable component if the primary embodiment stalls. A G1_29 run cannot close a G1_23 acceptance gate.
- MuJoCo is a fallback only when a specific Isaac limitation has been demonstrated, the question it can answer is stated, and the comparison is approved. Retain Isaac and PhysX evidence separately. Preserve gate ownership unless the user explicitly changes the plan.
- Training, live robot access and live commands each require separate authorization. Keep GR00T action mapping deferred until P6.01. An approved simulated mount is usable only within its documented simulation assumptions. Hardware transforms require their own authority and verification.
- If a gate or threshold needs revision, record the justification and secure approval before running trials scored under the new definition. Retain evidence scored under the original definition.

## Resume after context compaction or a new session

1. Recover the latest user approval and steering. Read [MASTER_PLAN.md](MASTER_PLAN.md), the active task in [TASKS.md](TASKS.md), then the latest relevant entries of [HANDOFF.md](HANDOFF.md) and [progress.md](progress.md).
2. Recover active processes from the operation identifiers in the handoff or terminal session state. Check their output, artifacts and completion status before relaunching. Inspect the workspace diff for in-progress edits and read the previous run's config and results. Continue from the last evidenced step.
3. If the task register and handoff disagree, use the task register for execution order and saved results for experimental facts. Missing evidence leaves a gate open. Reconstruct the pointer from the newest saved run instead of repeating a completed baseline.
4. At a stopping point, leave the task ID, authorization scope, last command and result, any active process and its log path, changed files and asset paths, remaining gate, and the exact next executable step. Preserve a single next-task pointer in `TASKS.md`.

Current checkpoint. P3.02 is blocked at the measured precontact clearance gate. Both cylinder-parked ramps intersect the original cylinder placement in the measured-trajectory check. Recover the latest bounds and fallback from [TASKS.md](TASKS.md) and the [recorded runs](results/v3/P3.02/measured-trajectory/status.json).
