# Handoff

## Verified vision pre-grasp and policy execution integration · 2026-12-27

The `server` baseline integrates vision pre-grasp `e76e1f3` and simulated policy execution `ca5d0e3`. The eight-placement RGB-D grid reproduced the original results, with 4.70 mm maximum localization error, 13.21 mm maximum reach error, and 0 N reported robot contact. The CPU suite passed 18 tests across policy execution, recording, and DFX mapping. Both branches remain within their verified scope. Vision is gated at pre-grasp, and policy motion uses deterministic actions in in-process simulated controllers. The DFX baseline tag `dfx-simulation-baseline-1040682` still resolves to `1040682`. Training, locomotion, physical execution, and the pending grasp/lift gate are outside this integration.

### Reproduce from the GB10 project root

```bash
export CUDA_VISIBLE_DEVICES=""  # CPU regression only
bash tools/learning/xr-python.sh -m unittest \
  tools.learning.test_infer_integration tools.learning.smoke -v
bash tools/learning/xr-python.sh -m unittest discover -s test -p test_inspire_mapping.py -v
unset CUDA_VISIBLE_DEVICES

run_root=$(mktemp -d "$PWD/results/v3/vision-pregrasp/integration.XXXXXX")
G123_SHARED_ROOT="$PWD" bash scripts/run_g123_vision_pregrasp.sh \
  results/v3/vision-pregrasp/grid-config.json "$run_root/run"
rg '^VISION_RESULT pass=8/8$' "$run_root/run/run.log"
runtime/learning/bin/python tools/g123_vision_report.py "$run_root/run" "$run_root/report"

asset="$PWD/assets/robots/g1-23-inspire-dfx/independent-drives"
OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 \
LD_PRELOAD=/lib/aarch64-linux-gnu/libgomp.so.1 PYTHONPATH="$PWD" \
flock /tmp/jeng-gb10-gpu.lock runtime/IsaacLab-v3.0.0-EA/.venv/bin/python \
  tools/g123_p301_pregrasp.py --usd "$asset/full.usd/full/full.usda" \
  --drive-manifest "$asset/full.mounts.json" \
  --trace "$run_root/legacy.jsonl" --video "$run_root/legacy.avi" > "$run_root/legacy.log" 2>&1
rg '^P301_PASS ' "$run_root/legacy.log"
```

The vision launcher acquires `/tmp/jeng-gb10-gpu.lock` before starting Isaac Sim and its detector. The legacy run and both offline native adapter probes use the same lock. [Combined verification](results/v3/vision-pregrasp/integration-verification.json) · [Vision fixture and original evidence](results/v3/vision-pregrasp/progress.md) · [Policy report and native probe commands](results/learning/policy-execution-sim/report.md).

## Phase 2/3 software readiness — all software blockers resolved (2026-12-25)

**Teleoperation & learning software baseline is verified on both Jetson and GB10** (zero hardware motion, zero model training):
- **Selected teleoperation baseline** is `panuza1/xr_teleoperate` `feat/unified-teleop` at `f604be1fb1f679d757377b85b7fea3e96f75b91b` on Jetson and GB10. Prior GB10 `main@681de6f` changes remain documented in the archived handoff.
- **Jetson Pinocchio/CasADi resolved:** `PYTHONNOUSERSITE=1` bypasses `~/.local` `pinocchio 4.1.0` shadowing and loads Conda `tv`'s `pinocchio 3.1.0` + `casadi 3.6.7` cleanly (added to `tools/learning/xr-python.sh`). Zero installs; Jetson `/` remains at `950M` free (`99%` used) — keep all datasets/caches strictly on GB10. Ignore `eno1`.
- **Pinned baseline checks** passed 29 affected Jetson controller tests and eight GB10 recorder and bridge regression tests. GB10 also captured five labeled episodes and validated all 225 decoded frames over loopback DDS and ZMQ. A separate loopback bridge run verified command mapping, measured hold, and teardown.
- **Previous baseline regression tests (`9f1fcef`):**
  - Jetson: 32/32 tests in `0.447 s` + `JETSON_G123_IK_INIT_PASS pinocchio=3.1.0` ([unified-teleop-jetson-tests.log](results/learning/unified-teleop-jetson-tests.log)).
  - GB10: 32/32 tests in `1.529 s` + `G123_IK_INIT_PASS pinocchio=3.1.0` + `tools.learning.smoke` 4/4 ([unified-teleop-gb10-tests.log](results/learning/unified-teleop-gb10-tests.log)).
- **Phase 5 autonomous inference integration (`tools/learning/infer.py` + `tools/learning/test_infer_integration.py`):** Connected via `RobotControllerBridge` to frozen `G1_23_ArmController` and `Inspire_Controller_DFX` (reusing `G1_23_ARM_POSITION_LIMITS`, `kp`/`kd`/`mode`/`CRC`, velocity clipping, `watchdog_timeout`, `arm_stop_event` DFX interlock, and `hold_current_position()` safe stop). Verified via 4/4 mock tests (`0.093 s`), loopback CycloneDDS (`PHASE5_LOOPBACK_DDS_PASS arm_cmds=67 hand_cmds=1 hold_confirmed=True`), ACT dry-run (`3.87–4.80 ms`), and GR00T N1.6 dry-run (`103.92–107.10 ms`). **Real hardware autonomous execution remains disabled** (`REAL_AUTONOMOUS_EXECUTION_ENABLED = False`; `--operator-armed` requires `--sim`) until hardware validation and explicit operator approval.
- [MASTER_PLAN.md](MASTER_PLAN.md) synced from `panuza1/obsidian@8131b24`; [README.md](README.md) updated with Mermaid diagram and exact parameterized commands.

**Only genuine hardware-dependent blockers remain:**
1. Physical G1_23 bench connectivity: robot DDS interface, `rt/lowstate`, `rt/inspire/state` / `DFX_inspire_service`, TeleImager camera mount/FPS, Quest 3 tracking, Windows VRTRIX W4 calibration, supported stance and physical E-stop.
2. Explicit operator approvals before: live supervised stationary teleoperation → recording & validating 5 real episodes on GB10 → scaling to 30–50 episodes → ACT / GR00T N1.6 training.

See [README.md](README.md) and [doc/G1_LEARNING.md](doc/G1_LEARNING.md) for all commands.


## Active handoff — real demonstration collection

Use the updated plan at `panuza1/obsidian@7db3892` and the [G1_23 learning runbook](doc/G1_LEARNING.md). The original simulator plan below is historical. The current hardware gate is a supervised Quest + glove bench session. Confirm Jetson source paths and interfaces, verify read-only arm and DFX feedback and camera cadence, then verify the supported stance, tracking stops, hand direction and physical stop before acquiring the first five demonstrations.

Reproduce the GB10 software pass in new output directories:

```bash
bash tools/learning/xr-python.sh -m tools.learning.loopback results/learning/new-raw
bash tools/learning/python.sh -m tools.learning.data export results/learning/new-raw results/learning/new-lerobot --fixture
bash tools/learning/python.sh -m tools.learning.data validate results/learning/new-raw results/learning/new-lerobot --fixture
bash tools/learning/python.sh -m tools.learning.act results/learning/new-lerobot --fixture-smoke --actions results/learning/new-actions.json
bash tools/learning/sim.sh results/learning/new-actions.json results/learning/new-sim.jsonl
```

The runbook includes pinned sources, the GR00T conversion and frozen model smoke, native visualization, teleoperation and recording launch commands, ACT/GR00T training commands and checkpoint inference/evaluation. The last loopback run decoded all 225 frames and both policies ran finite 22-channel inference without updating weights. PhysX passed the arm and hand tracking gate on the loopback ACT sample. Training and hardware autonomous motion remain gated on operator approval. Keep the Windows glove SDK on Windows and the Orin for teleoperation only.


Step 3B established opposing thumb/index/ring contact with the screened DFX configuration, then failed physical lift. Approach error was 3.40 mm with zero contact and 0.028 mm bottle motion. At settled close the thumb, ring and index carried 2.234 N, 0.103 N and 0.049 N respectively. Opposition was lost by 0.190 s into the lift. The bottle remained on the table while peak hold slip reached 43.15 mm. Step 4 remains gated. [Report](results/v3/P3.02/step3b-geometry/report.md).


Step 3 did not pass. The passing Step 2B route and a 4 mm final advance replayed contact-free. Existing DFX closure reached its joint targets but reported 0 N finger/bottle contact. Measured-pose collision reconstruction gives 4.84 mm minimum thumb-to-bottle gap. Lift and hold were gated at closure. Step 4 has not started. [Report](results/v3/P3.02/step3-grasp/report.md).


Step 2B passed the seed 0 precontact gate with waist yaw. Offline pre-grasp/approach IK residuals were 0.61/0.79 mm. IsaacLab settled to 3.52/3.40 mm with 0.00723 rad maximum joint error, zero reported contact, 0.0233 mm peak bottle displacement, and 9.60 mm final palm clearance at 21.07° facing error. P3.02 still requires grasp and lift. Step 3 has not started. [Report](results/v3/P3.02/step2b-waist/report.md).


Step 2 fixed-waist IK stopped at the offline gate. The baseline and both bottle-facing objective variants passed zero of 16 corridors. The best relaxed corridor had pregrasp/approach E1 of 6.57/6.50 mm, 7.10 mm worst E1, 79.87° approach facing error and 100.49 mm palm gap. Branch B recommends waist yaw in Step 2B. No simulation trajectory was issued. [Report](results/v3/P3.02/step2-fixed-waist/report.md).


Step 1C failed the wrist-clear and grasp-feasible gate. The adjusted waypoint had 73.08 mm IK residual and hit the wrist-body contact guard at 0.120 s (45.41 N). No settled result or closing was reached. Branch B is the recommendation for the tested waypoint. Step 2 remains pending. [Gate report](results/v3/P3.02/step1c/report.md).


Step 1B complete with a guard-limited B run. Original pregrasp target E1/E2/E3 is 7.515/5.303/0.004 mm, total 12.146 mm. Bottle-away approach settles to 8.742 mm. Bottle-present approach stopped at 0.200 s on 22.799 N wrist contact, before the original evaluation time or five-second hold. Case 3 is provisional; the historical evaluation tick is unavailable. No Step 2 was started. [Report](results/v3/P3.02/contact-vs-transient/report.md).

Step 1 static hold diagnostic completed. Approach without bottle at 5 s: E1/E2/E3 9.077/5.666/0.002 mm, desired-to-USD 8.740 mm, max arm joint error 0.00857 rad. The 46.47 mm historical error was not reproduced under this setup. Pregrasp used saved measured joints. Step 2 was not started. [Report](results/v3/P3.02/static-hold-audit/report.md).

## Current pointer — P3.02 measured precontact clearance failed

Both cylinder-parked direct interpolations ran to completion using the existing G1_23 + DFX controls. Against the actual modeled cylinder at its original pose, the 0.35 s and 0.70 s ramps showed 6.56 mm and 3.36 mm maximum overlap respectively. The original ramp reproduced step 82 as the first collision sample. At 0.70 s the first overlap was step 153 in the hold. Peak palm tracking error fell from 71.48 mm to 29.85 mm. Both runs met the endpoint tracking and joint limit gates with the cylinder parked. The cylinder-present retry, final contact, grasp and later phases remain gated. The approved 5 N and 5 mm contact guards still apply.

The next candidate for review is one slower-ramp test with 10 mm additional retreat in world +Y. Translating just the recorded wrist and hand offline gives 6.04 mm cylinder clearance. That estimate needs an existing-IK solution and a newly measured full-path check for cylinder, table and self clearance. G1_29 remains the reference and an embodiment fallback subject to review. [Run status](results/v3/P3.02/measured-trajectory/status.json) · [Reproduction](results/v3/P3.02/measured-trajectory/reproduce.command) · [Measured trace](results/v3/P3.02/measured-trajectory/slower.jsonl).

## Previous diagnostic — P3.02 PhysX precontact replay failed

P2.05 and P3.01 remain PASS. The user approved one final approach and close diagnostic with DFX hand/cylinder contact only. The approved pre-close abort limits are 5 N and 5 mm. The preceding no-contact and joint limit gates still apply.

Resolving the composite USD to an absolute path restored scene loading and registered 48 body reporters. Seed 0 reproduced the saved full joint and object start states exactly. During the open-hand precontact hold the first reported contact at step 82 was 2.14 N on the left middle intermediate. Wrist force was 0 N and object movement was 0.029 mm. The left middle proximal exceeded its lower limit by 3.01 mrad, above the 1 mrad tolerance. The runner aborted without entering the final approach or close. The abort event controls the verdict because Kit returned process code 0.

The corrected 350 mm cylinder preflight gives 3.47 mm clearance at the commanded path. The recorded arm joints imply 26.14 mm FK tracking error one tick before first reported contact and 24.85 mm at abort. Both the source and convex-hull geometry overlap the cylinder at the recorded abort state. The previous retreat was specified in pelvis +Y. A palm-aligned final approach still needs verification. [Status](results/v3/P3.02/direct-interpolation/status.json) · [Run command](results/v3/P3.02/direct-interpolation/approved_precontact.command) · [Analysis command](results/v3/P3.02/direct-interpolation/approved_precontact_analysis.command) · [Video](results/v3/P3.02/direct-interpolation/approved_precontact.avi).

The earlier table overlap was a proxy discrepancy. The authored collider is `/Root/PackingTable_2/SM_CratePacking_Table_A1/SM_HeavyDutyPackingTable_C02_01`, `physics:approximation=boundingCube`. Using its bounds and the actual IsaacLab spawn translation gives 8.14 mm minimum path clearance at left_hip_roll. The accepted P3.01 PhysX contact view reported 0 N at reset/pregrasp. This resolves the table-box false positive for this tested scene/path. Reproduce the corrected pose and check with [corrected.command](results/v3/P3.02/direct-interpolation/corrected.command); see [geometry report](results/v3/P3.02/direct-interpolation/geometry-correction.json), [corrected collision report](results/v3/P3.02/direct-interpolation/corrected_collision_actual_table.json), and [captured pregrasp video](results/v3/P3.02/direct-interpolation/capture.avi). The table correction does not pass the object gate.

A planning-only URDF/XRDF was derived from `assets/robots/g1-23-inspire-dfx/independent-drives/full.urdf`. It maps the exact five left-arm joint names, holds the other 42 movable joints at neutral/open values, represents all 57 source collision shapes with covering spheres on 51 links, and keeps 111 adjacency-based self-collision exclusions. Finger links remain represented for self-collision and are excluded from world obstacles only to permit the intended terminal grasp contact. The world uses the measured tabletop AABB and a conservative OBB around the measured cylinder in pelvis coordinates. The goal is the accepted existing-IK static grasp configuration and passes the URDF limits. The submitted start vector was copied from attempt41 target values, not measured q (maximum difference 5.89 mrad). The other 42 movable joints were set to zero/open without checking against IsaacLab nominal articulation state; the URDF 21 fixed joints remain fixed.

cuMotion returned `path_found=false` in 1.39 ms with both table and object obstacles. One targeted correction replaced its unsupported cylinder world API with a conservative OBB. The corrected plan also returned no path. No path could be replayed in IsaacLab, and no contact or grasp attempt was made. Since the start and locked-state assumptions were not exact-verified, this is not an exact-state feasibility verdict. The available output also cannot distinguish endpoint collision, over-conservative sphere/self-collision rejection, or a planner limit. Stop here under the approved one-correction bound. [Assessment](results/v3/P3.02/cumotion-adapter/assessment.md) · [Model report](results/v3/P3.02/cumotion-adapter/model/model_report.json) · [Planner result](results/v3/P3.02/cumotion-adapter/plan.json) · [Command](results/v3/P3.02/cumotion-adapter/plan.command) · [Log](results/v3/P3.02/cumotion-adapter/plan.log).

P3.03, Phase 4 and Phase 5 remain gated on P3.02. Do not repeat Cartesian grids or change accepted controller, feedforward, DFX drives or task thresholds. Resume from the failed precontact gate. A future bounded recovery needs to validate the measured approach corridor with the existing controller before contact, closure or lift.

## Historical P2.04 evidence

The isolated upstream tv worker passed the exact named-joint round trip, XYZW rotation fixtures and all six FK pose comparisons. Recreated the worker’s Pinocchio Data for the model with upstream-added palm frames. Maximum palm error was 0.000309 mm and reported rotation error was 0°. [Evidence](results/v3/P2.04/frames/metrics.json). P2.05 passed; current pointer is P3.02 above.

## Historical mounted contact acceptance

The known sphere-block collision produced 0.27468 N at step 12 from the IsaacLab tensor sensor while the event callback returned zero. The original DFX placement produced net sphere forces but zero target force; live queries found the palm over the follower and measured finger drift. The follower collision shape is an enabled convex hull with no matching authored pair/group filter. A lateral sphere sweep certified a path to the intended link. The targeted check reported 19 samples from step 51, peak normal impulse 0.0021162 N·s, and 2,000 finite steps within the position and velocity limits. The tested drive configuration was unchanged. [Control](results/v3/P2.03/contact-control/full.jsonl) · [Original fixture](results/v3/P2.03/contact-legacy/full.jsonl) · [Aimed report](results/v3/P2.03/contact-aimed/full.jsonl) · [Close-up](results/v3/P2.03/contact-aimed/hand.avi). P2.04 passed; current pointer is P3.02 above.

## Historical stop before mounted contact acceptance

P2.02 passed. The P2.03 numeric no-contact gate also passed, but the requested supplemental mounted contact check failed to observe contact. The last command was `DFX_EVIDENCE_DIR="$PWD/results/v3/P2.03/contact" bash results/v3/P2.02/qualification/run.sh full --contact-probe`. The runner returned failure even though Kit returned 0, because there was no positive follower contact impulse. No process remains active. P2.04 was not started. On resumption, measure the sphere trajectory and verify the PhysX reporter against a known contact before changing fixture geometry. Preserve the existing dynamics settings. [Motion metrics](results/v3/P2.03/cycles/metrics.json) · [Contact metrics](results/v3/P2.03/contact/metrics.json).

## Historical P2.02 evidence

Approved independent-drive fallback generated in `assets/robots/g1-23-inspire-dfx/independent-drives/`. Each hand exports six ordered masters, six movable followers and URDF-derived ratio, offset and source limits. Both isolated hands, the one-hand assembly and the full 47-joint assembly passed 2,000 steps at the accepted PhysX settings. Full maximum overshoot was 0.000317808 rad and the closest neutral collider AABB separation was at least 0.0794 m. The simulated wrist-to-palm transform is +0.20 m along wrist X, identity rotation. [Run metrics](results/v3/P2.02/qualification/metrics.json) · [Mount evidence](results/v3/P2.02/qualification/mount_clearance.json). The active task is P2.03. The ten-cycle full-composite test is using the same drive manifest and writes to `results/v3/P2.03/cycles/`.

## Historical P2.01 evidence

P2.01 causal isolation passed. The simulator applies the Newton follower constraint sufficiently to change the trajectory and trigger instability in this fixture. Explicit native PhysX representation reproduced the failure. The evidence supports reviewing the G1_29-style independent drives and URDF target expansion for P2.02. Await fallback approval before generating or qualifying mounted assets. The last probe was `bash results/v3/P2.01/coupling/run.sh mapped --coupling-probe mapped --probe-settle 2000 --steps 2400` from the project root. It completed with all 12 joints finite and one close/open cycle. All runs are complete. See the [coupling experiment](results/v3/P2.01/coupling/hypotheses.md) and [metrics](results/v3/P2.01/coupling/metrics.json).

## Active v3 task and recovery pointer

P2.01 is blocked at the prescribed limit. All runs have finished. The last command was `bash results/v3/P2.01/physx/run.sh effort50 --effort-limit 50` from project root. Its trace reports root velocity non-finite at step 35. Kit returned process code 0 despite the logged exception, so the saved trace determines the verdict. The instrumented harness is `tools/g123_dfx_sim_smoke.py`. No generator correction qualified. Await review before a new bounded experiment on effective PhysX follower coupling. P2.02 and later tasks remain blocked. [P2.01 evidence](results/v3/P2.01/physx/hypotheses.md)

## Current G1_23 + DFX blocker status (2026-12-24)

Task A is still **blocked**. The `g1_29dof_with_inspire_rev_1_0.usd` baseline ran 2,000 steps under PhysX with the same smoke script/settings and stayed finite (max joint speed `6e-6 rad/s`). G1_23 body-only also passed 2,000 steps (max `0.000123 rad/s`). A fixed-base DFX left hand failed independently, so G1_23 rubber-hand geometry and wrist mounting are not required for the failure. For the updated composite, the first position limit violation is `L_pinky_proximal_joint` at step 19 (`2.165823 rad`, upper `1.7`). Joint positions/velocities explode first (step 40: `2.392e6`/`1.544e8`; step 41: `4.617e9`/`4.904e11`; step 42: `1.150e18`/`3.423e19`); first non-finite joint and root tensors are at step 43. Full log: [g123_mount_ik_020m_2000.log](results/g1_23_integration/g123_mount_ik_020m_2000.log).

The isolate order run has body-only PASS, hand-only FAIL, G1_23 + one hand FAIL. Gravity-off and smaller `dt=0.001` fail; self-collision was already disabled; a 0.02 rad margin and 1 Nm effort cap also fail. Fixed mimic joints pass 2,000 steps but remove required finger articulation. USD inspection found one articulation root, 47 revolute joints, no non-positive composite masses/inertias, and four Newton mimic custom-attribute sets (thumb intermediate/distal factors 1.6/2.4 per hand). This does not prove PhysX enforcement or validate all mimic signs/limits. USD angular drive attrs are stiffness `1.745329` and damping `0.017453` per degree with `1 N` max force; smoke tests override them with IsaacLab actuator settings `80 N·m/rad`, `4 N·m·s/rad`. The evidence points to the converted hand dynamics but does not prove the specific unsupported relation or a production-safe fix. Do not count the fixed-mimic diagnostic as a solution.

The generation script now uses the existing G1_23 IK/TCP transform from each `wrist_roll_joint` to the hand base: `[0.20, 0, 0] m`, identity rotation. This avoids copying the G1_29 wrist pitch/yaw mount. It is explicitly marked `hardware_mount_verified=false` because it is the upstream IK frame convention, not a measured mechanical flange transform. Generated URDF, metadata and converted USD are under `assets/robots/g1-23-inspire-dfx/isolation/`. This transform update did not clear the dynamics failure.

Task B import check passed in the already-existing `/home/admin/miniconda3/envs/tv` environment: Pinocchio 3.1.0, `pinocchio.casadi` import PASS. `G1_23_ArmIK` initialized in a separate process (10 DoF, frames 67/68). `env_isaaclab` and `unt_sim` have Pinocchio 2.7.0 without the binding; other checked environments do not have Pinocchio. No environment was created or changed. Because Task A failed, no IsaacLab IPC, tracking, or grasp was started. Position accuracy, joint-limit compliance during target motion, explicit XYZW conversions, and Inspire palm-frame agreement remain unvalidated.

Reproduce Task B checks:

```bash
cd /home/admin/Documents/jeng/humanoid-vla
bash tools/check_pinocchio_casadi_envs.sh
PYTHONPATH=/home/admin/Documents/jeng/xr_teleoperate \
  /home/admin/miniconda3/envs/tv/bin/python tools/init_existing_g123_ik.py
```

Continue by resolving the actual DFX mimic/dynamics conversion while retaining six moving command masters. Then require 2,000 finite steps with bounded velocity and 10 correct hand open/close cycles. Only after that gate, implement the local named-joint IPC to existing IK, verify XYZW conversion and palm frame, and run reachable no-contact targets for both 5-DoF arms. Do not start grasping or send hardware commands. Keep G1_29 USD/runtime unchanged.

## G1_23 + Inspire DFX next work (2026-12-24)

User priority is G1_23 with RH56 DFX hands. Active `xr_teleoperate` provides `assets/g1/g1_body23.urdf` and `G1_23_ArmIK`; the model has five arm joints per side and a 0.20 m wrist-roll-to-EE offset. Its DDS arm controller must not be used in simulation. I extracted the G1_29 Inspire USD wrist-roll-to-palm transforms and exact DFX channel order and generated a combined G1_23 + DFX URDF/USD. The composite passes two simulation steps, then becomes non-finite at step 11; a conversion with fixed joints merged still becomes non-finite at step 23. Hand motion could not be validly measured because the articulation is unstable during the preceding settle run. Do not treat hand or G1_23 physics as validated. Metrics, transforms, commands and logs are under `results/g1_23_integration/`. CasADi and Meshcat are installed in the isolated 6.1 environment, but its Pinocchio wheel lacks `pinocchio.casadi`; use the existing IsaacLab differential IK path rather than replacing Pinocchio. The source asset audit is at `results/g1_23_preflight/assets.json`.

Next acceptance path: resolve the composite articulation instability first. Then use IsaacLab differential IK on the five arm joints per side and measure per-arm target error and joint-limit margin with no contact. Validate DFX open/close motion and repeatability before enabling contact. Only after both gates pass, reuse the current tabletop/cameras and hand mapping for scripted grasp/lift/place. RGB-D localization and VLM command parsing follow; synchronized multi-camera/state/action demonstration recording starts only after scripted pick-and-place succeeds. G1_29 and both current Isaac runtimes remain preserved as fallback/reference.

Reproduce the composite build/import path from the project root:

```bash
cd /home/admin/Documents/jeng/humanoid-vla
cd runtime/IsaacLab-v3.0.0-EA
OMNI_KIT_ACCEPT_EULA=YES uv run --extra isaacsim python \
  /home/admin/Documents/jeng/humanoid-vla/tools/inspect_g129_inspire_mount.py
OMNI_KIT_ACCEPT_EULA=YES uv run --extra isaacsim python \
  /home/admin/Documents/jeng/humanoid-vla/tools/build_g1_23_inspire_dfx_urdf.py
OMNI_KIT_ACCEPT_EULA=YES LD_PRELOAD=/lib/aarch64-linux-gnu/libgomp.so.1 \
  uv run --extra isaacsim python scripts/tools/convert_urdf.py \
  /home/admin/Documents/jeng/humanoid-vla/assets/robots/g1-23-inspire-dfx/g1_23_with_inspire_dfx.urdf \
  /home/admin/Documents/jeng/humanoid-vla/assets/robots/g1-23-inspire-dfx/g1_23_with_inspire_dfx_merged.usd \
  --fix_base --merge_joints
OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 \
PYTHONPATH=/home/admin/Documents/jeng/humanoid-vla \
LD_PRELOAD=/lib/aarch64-linux-gnu/libgomp.so.1 \
  uv run --extra isaacsim python \
  /home/admin/Documents/jeng/humanoid-vla/tools/g123_dfx_sim_smoke.py --steps 120
```

Current expected result for the final command is failure: non-finite articulation state at step 23. Do not enable `--hand-smoke` until that stability gate passes.

## Latest post-OTA continuation (2026-12-24)

Host state: GB10, NVIDIA driver `580.196.07`, kernel `7.0.0-1028-nvidia`, CUDA driver API `13.0`, Ubuntu `24.04.5` ARM64. The existing `unt_sim` / Isaac Sim 5.1 / IsaacLab 0.54.4 path passed post-update GPU, import, task registration, asset, Inspire mapping, and gesture-smoke validation. Preserved GR00T N1.6 inference passed 4/4 existing training anchors with `[1, 50, 128]` output and 110.35 ms warm median.

The actual G1 + Inspire native Pink IK and Inspire hand-controller baseline was rerun after the OTA. The finite physics run completed 225 control steps and saved [225-frame video](results/post_update/phase21/scripted_pick_place.mp4), [metrics](results/post_update/phase21/results.json), [step trace](results/post_update/phase21/trace.jsonl), and [run metadata and hashes](results/post_update/phase21/run_metadata.json). Result: `PARTIAL`; max object lift `0.01025 m` (gate `>=0.06 m`), final grasp-relative hold error `0.39487 m` (gate `<=0.05 m`), no transport/place attempted, and maximum joint-limit overshoot `0.000349 rad`. This confirms the prior grasp failure on the updated driver. Phase 2.1 remains blocked; Phase 2.2 and 2.3 have not started because their preceding gate did not pass.

IsaacLab `v3.0.0-EA` is isolated at `runtime/IsaacLab-v3.0.0-EA` (commit `ae37b028ea415c91ea2bc32609efcd759ed2b974`). `uv sync --extra isaacsim --python 3.12` installed Isaac Sim 6.1.0.0, IsaacLab package 17.0.2, Python 3.12.14 and PyTorch 2.11.0+cu130; GPU visibility is true. With the user's EULA authorization, Kit AppLauncher started and closed. The preserved G129 + Inspire task completed setup/reset and 120 zero-action steps, with 53 controlled joints and finite final joint positions. The 6.1 adapter handles the old PhysX config field, old observation helper assumptions and provides an inert DDS registry. See `results/post_update/isaacsim61_g129/` for the log and metadata. This validates task/runtime operation, not manipulation. Official [6.1 ARM64 requirements](https://docs.isaacsim.omniverse.nvidia.com/6.1.0/installation/requirements.html) list DGX Spark, DGX OS 7 and driver 580.159.03. The host driver exceeds that version, but Ubuntu 24.04.5 differs from the listed DGX OS 7. Existing `unt_sim`, shared IsaacLab, model, dataset, and archived results have not been replaced.

The main project is `/home/admin/Documents/jeng/humanoid-vla`.

```bash
cd /home/admin/Documents/jeng/humanoid-vla
```

Follow the pinned Humanoid Master Plan v2.0. Consolidation is complete for the former `unitree_sim_isaaclab` project; the old folder name was moved, not duplicated or deleted. Git history, assets, local modifications, and nested `teleimager` submodule were preserved. Shared checkouts (`IsaacLab`, `xr_teleoperate`, `cyclonedds`, `unitree_sdk2_python`) and the Conda environment remain in place.

Migration also copied and then relocated `/home/admin/humanoid-vla-phase1`, `/home/admin/unitree_sim_isaaclab`, `/home/admin/Isaac-GR00T`, and `/home/admin/gr00t-mimic-setup` under `archive/`. Phase1 byte comparison found no changes across 32,518 files; checksums for model shards, inference/evaluation outputs, parquet episodes and preserved videos passed. The source phase1 project had no root Git metadata; nested upstream repos, local changes, Unitree/GR00T Git histories and submodules remain present. The 6.57 GB N1.6 base model cache is preserved under `archive/models/`. Original source directories were relocated into `archive/originals/` rather than deleted. An `xr_teleoperate` snapshot is under `archive/source-xr_teleoperate` (Git head `681de6f`), with the shared working checkout retained outside.

The installed runtime imports successfully from `/home/admin/miniconda3/envs/unt_sim/bin/python`. `scripts/validate_g1_inspire_dgx.sh` completed GPU, environment, Isaac Sim/Lab, asset, task registration, Inspire mapping and gesture checks. GUI is not verified because this session has no display. The saved post-OTA video shows a failed grasp/lift attempt; no successful contact grasp, stable lift, release, or repeatability is claimed.

The `ModuleNotFoundError` for `teleimager.image_server` is fixed in `sim_main.py`: the local preserved submodule source path is added before imports. Direct source import and `sim_main.py --help` pass. The actual `sim_main.py` entrypoint also completed 120 offline headless steps on G129 Inspire, with camera configuration enabled and no DDS/image-server loop. Command below. XR `G1_29_ArmIK` order matches the named 14 arm joints (left 7 then right 7); its DDS controller is not used. Its 5 cm wrist offset and pelvis-frame targets remain unverified against the Inspire USD.

Runtime/upgrade before the latest post-OTA continuation: existing `unt_sim` remains intact (Python 3.11.15, Isaac Sim 5.1.0.0, IsaacLab 0.54.4, PyTorch 2.9.0+cu130); the earlier host snapshot was Ubuntu 24.04.4 / driver 580.142. The current host is Ubuntu 24.04.5 / driver 580.196.07. Isaac Sim 6.1 and IsaacLab 3.0 EA package installation, Kit AppLauncher startup and the 120-step G129 task smoke are complete in the isolated `runtime/IsaacLab-v3.0.0-EA`; results are above. The shared IsaacLab checkout stays at `/home/admin/Documents/jeng/IsaacLab`.

Launch the existing G1 Inspire scene in GUI (run from a desktop session):

```bash
cd /home/admin/Documents/jeng/humanoid-vla
conda activate /home/admin/miniconda3/envs/unt_sim
./sim_main.py --device cuda --enable_cameras --task Isaac-PickPlace-Cylinder-G129-Inspire-Joint
```

Run the existing headless mapping + hand gesture validation:

```bash
cd /home/admin/Documents/jeng/humanoid-vla
PYTHON_BIN=/home/admin/miniconda3/envs/unt_sim/bin/python ./scripts/validate_g1_inspire_dgx.sh
```

The verified no-DDS finite test of the actual `sim_main.py` entrypoint is:

```bash
cd /home/admin/Documents/jeng/humanoid-vla
LD_PRELOAD=/lib/aarch64-linux-gnu/libgomp.so.1 \
  /home/admin/miniconda3/envs/unt_sim/bin/python sim_main.py \
  --offline_steps 120 --headless --enable_cameras --device cuda \
  --task Isaac-PickPlace-Cylinder-G129-Inspire-Joint
```

The same command without `--headless` is the GUI form to run from a desktop terminal; GUI could not be tested in this session because no display variables were available. Normal `sim_main.py` mode creates DDS and the teleimager server; use only where simulation DDS traffic is isolated from hardware.

For only the hand gesture test:

```bash
cd /home/admin/Documents/jeng/humanoid-vla
/home/admin/miniconda3/envs/unt_sim/bin/python tools/test_inspire_sim_gestures.py --headless --enable_cameras --device cuda
```

Select one hand gesture test with `--gesture open` or `--gesture close` (use `LD_PRELOAD=/lib/aarch64-linux-gnu/libgomp.so.1` before Python on this host). The open-only run exited 0 after the new measurable-motion check. The close-only command launched but did not emit captured result lines, so its result is inconclusive.

Native N1.6 inference was rerun against the migrated GR00T source/checkpoint/runtime and passed 4/4 offline training-set anchors. A post-OTA repeat measured a warm median of 110.35 ms. The current post-update G1 + Inspire trial video and telemetry are recorded near the top of this handoff. Phase 2.1 remains incomplete: the existing Pink IK and Inspire hand baseline missed stable lift; the XR IK frame/offset against the Inspire USD remains unverified. The next manipulation run should only resume after controller pose tracking and contact alignment are supported by measured evidence.

Reproduce the inference pass:

```bash
cd /home/admin/Documents/jeng/humanoid-vla
PYTHONPATH="$PWD/archive/source-Isaac-GR00T" \
NO_ALBUMENTATIONS_UPDATE=1 HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 \
PYTHONUNBUFFERED=1 LD_PRELOAD=/lib/aarch64-linux-gnu/libgomp.so.1 \
  archive/phase1/runtime/gr00t-cu130/bin/python \
  archive/phase1/phase2/offline_inference.py
```
