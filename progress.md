# Humanoid VLA progress

## GB10 vision pre-grasp and policy integration · 2026-12-27

Merged `e76e1f3` and `ca5d0e3` into the `server` baseline. Combined verification passed 18 CPU tests, eight of eight vision placements, three of three legacy pre-grasp seeds, and offline ACT and GR00T adapter probes. Vision localization and reach metrics matched the feature branch, with a 13.21 mm maximum reach error and 0 N reported robot contact. Detector boxes, confidence scores, and timing varied between runs. CLI checks rejected armed physical policy execution and vision combined with grasp/lift. GB10 GPU runs used the shared lock, and the frozen DFX baseline remains tagged at `1040682`. [Verification results](results/v3/vision-pregrasp/integration-verification.json) · [Reproduction](HANDOFF.md#reproduce-from-the-gb10-project-root).

## ACT and GR00T simulated policy execution · 2026-12-27

The isolated live loop passed 10 tests using the frozen controllers and deterministic action fixtures. Verified measured feedback delivery, ordered chunk dispatch, final arm publication, expiration and replan, watchdog stops, and rejection of malformed or out-of-range actions. Native checkpoint adapter checks returned finite ACT and GR00T action arrays on GB10. All motion commands used fixture targets in mock transports, and no training or physical execution occurred. [Execution report](results/learning/policy-execution-sim/report.md).

## GB10 ACT and GR00T N1.6 readiness · 2026-12-27

The validated 51,150-frame stress fixture passed native data loading, train-split normalization, action mapping, batched loss forwards, and held-out inference for ACT and frozen GR00T N1.6. ACT used batches of eight with a 100-step horizon. GR00T used batches of four with a 16-step horizon and exactly preserved the v3 state/action columns through conversion. Saved GR00T and ACT latency and CUDA allocator peaks alongside draft training profiles. The fixture is limited to pipeline validation. No training or weight updates occurred. [Readiness report](results/learning/readiness-20261227/report.md).

## GB10 software-only recording stress · 2026-12-27

A fresh 1,803.975 s loopback DDS/ZMQ run published 54,120 fixture frames and recorded 52,139 across 32 episodes. The full audit found zero missing published frames within episodes and no timing or fixture mapping violations. LeRobot export and replay passed for 51,150 frames across the 31 explicitly labeled episodes; the intentionally interrupted episode was preserved and excluded. A SIGKILL leaves incomplete JSON, so the new explicit recovery staging command preserves original files and records exclusions before normal export validation. These are local-receipt measurements, not hardware or exposure-time validation. No training or physical execution occurred. [Report](results/learning/stress-30min-20261227/report.md) · [Metrics](results/learning/stress-30min-20261227/metrics.json).

## DFX simulation baseline frozen at `1040682`

The G1_23 + Inspire DFX Isaac Sim baseline is frozen at project commit `1040682`. Its controller, source assets, drive mapping, effort limits, materials, and acceptance gates remain the reference for future qualification. The workspace's separate XR checkout was `f604be1fb1f679d757377b85b7fea3e96f75b91b` when the reference model was compared.

Open blockers are the unvalidated left-hand coupling under load, an approximately 0.192 kg authored hand against the 0.540 kg manufacturer assembly specification, unverified collision-pad geometry and mass distribution, and the mismatch between available fingertip-force ratings and the simulation fixture. The best settled upward bound was 0.902 N against a 3.924 N bottle weight. Stable lift, three-second hold, place-and-release, and vision localization remain unvalidated. A pinned Correll Lab reference provides kinematic comparison, with damaged-hand calibration and simulator differences requiring further qualification. [Reference comparison](results/v3/P3.02/step3l-reference-comparison/report.md) · [Asset review](results/v3/P3.02/step3k-asset-review/report.md)

## GB10 Step 3L · Pinned RH56DFX reference comparison

Pinned Correll Lab controller `2e08a1f594e6feaf67043e8ec341b42ad51e4d9a` and its `h1_mujoco` gitlink `fa8795a1ce1c2be418e8d87b72761c3a452efcd6`. The pinned left reference and current left hand have nearly identical proximal anchors and joint axes after palm alignment. Their coupling equations produce up to 5.99 mm fingertip differences in the sampled unloaded sweep. Non-palm masses and principal inertias are close, while the MuJoCo palm mass is inferred from geometry and does not provide a verified correction. No baseline parameters changed. [Comparison and pinned sources](results/v3/P3.02/step3l-reference-comparison/report.md)

## GB10 Step 3K · RH56 DFX asset review

The existing G1_23 hand comes from the Unitree `xr_teleoperate` hand URDF and uses independently driven follower targets. A research RH56DFX MuJoCo model offers a separately characterized comparison with explicit coupling and fitted actuator dynamics, but is documented for a right hand, uses coefficients adapted to damaged hands, and is not a qualified G1_23 PhysX drop-in. A community left/right RH56DFX description provides another kinematic reference without validated loaded dynamics. The 540 g manufacturer specification differs from the 191.797 g authored hand mass, and the published fingertip-force ratings lack a matching fixture specification. No physics parameters were changed. [Sources, comparison and next action](results/v3/P3.02/step3k-asset-review/report.md)

## GB10 Step 3J · Inspire RH56 DFX model validation

Inspire specifies six controlled axes, 12 moving joints, and 540 g for the no-wrist RH56DFX. The source, mounted, and standalone left-hand assets agree on 191.797 g. The generated assets retain the source mesh names and joint limits while replacing the authored mimic coupling with independent drive targets. A fixed-cylinder replay of the Step 3H closure at the original 1 N·m limits maintained 40/40 opposition and measured 0.476–0.487 N of settled upward bound against the 3.924 N requirement. Tracking errors and estimated drive saturation persisted with the palm and cylinder constrained. [Evidence and manufacturer comparison](results/v3/P3.02/step3j-dfx-validation/report.md)

## GB10 Step 3I · Bounded grasp-pose search

Screened 252 palm-pose requests against existing joint limits and collision constraints. Seven seed-0 Isaac Sim replays used the original 1 N·m effort limits and the original lift and hold gates. The Step 3H tighter closure remains best with 0.902 N minimum settled upward bound against 3.924 N bottle weight. The only new trial with full settled opposition reached 0.303 N. The lower-wrench configuration hit the thumb pitch guard at −0.002328 rad before settling. No trial qualified for lift. [Search, metrics, and seven verified videos](results/v3/P3.02/step3i-search/report.md)

## GB10 Step 3H · Grasp geometry and load audit

Four seed-0 Isaac Sim geometry trials ran with live 1 N·m readback on all 12 left DFX drives. The failure was insufficient sustained normal force across the bottle sides. Baseline contacts were nearly horizontal and the thumb loaded roughly 56 mm above the opposing contacts on average. The load audit reproduced the guard calculation and reconciled its force patches with the PhysX contact matrix.

Tightening the three active fingers and thumb yaw increased the settled upward bound from 0.298–1.237 N to 0.902–1.336 N at the original palm height. A 5 mm-lower palm recovered sustained opposition with those same targets and reached 0.776–1.389 N. Both remained below the 3.924 N bottle weight. The index-opposition geometry stopped at the thumb pitch limit, and the lowered palm with two fingers failed sustained opposition. The existing guards stopped all four runs before lift.

The launcher now opens the console log with noclobber and replaces the shell with the replay process. All new logs are intact, and a duplicate launch preserved the saved log. [Trial report, metrics, and videos](results/v3/P3.02/step3h-geometry/report.md)

## GB10 Step 3G · One left DFX effort sensitivity test

The original Step 3F seed-0 replay failed the 3.924 N load gate at 2 N·m. PhysX readback verified the change on all 12 left DFX joints and restoration to 1 N·m. All 47 limits matched the original values after restoration. The same approach, close, lift plan, and hold thresholds ran through the existing guarded replay. Lift and hold were never commanded.

| Measure | 1 N·m baseline | 2 N·m test |
| --- | ---: | ---: |
| Peak upward load bound | 1.596 N | 1.596 N |
| Settled upward bound | 0.298–1.237 N | 0.298–1.237 N |
| Mean settled vertical hand force on bottle | +0.062 N | +0.062 N |
| Peak summed finger normal force | 1.062 N | 1.062 N |
| Estimated saturation during closure | 9.38% | 4.48% |
| Estimated saturation at settled close | 42.29% | 21.67% |
| Settled opposing contact | 40/40 | 40/40 |
| Peak bottle drift / tilt | 1.586 mm / 0.513° | 1.586 mm / 0.513° |

Settled values cover the last 200 ms. Saturation counts joint samples at the active limit across 12 drives. IsaacLab estimates clipped effort. The ring proximal joint reached both limits on all 40 settled ticks. Across 1,360 approach and closure rows, only the clipped effort estimate differed. This trial shows no measurable gain in load capacity for this pose. The launcher was edited during execution, causing a shell error after restoration that overwrote the console log. The structured trace records the load stop and restored limits.

[Comparison and readbacks](results/v3/P3.02/step3g-effort/comparison.json) · [Video](results/v3/P3.02/step3g-effort/trial.webm) · [Trace](results/v3/P3.02/step3g-effort/trial.jsonl.gz) · [CSV](results/v3/P3.02/step3g-effort/grasp-lift.csv.gz)

## GB10 autonomous G1_23 manipulation · Step 3F

Screened 160 deeper grasp candidates across the original bottle location and one tabletop offset. In three seed-0 Isaac Sim replays, two reached sustained opposing contact and one stopped at 0.153 N palm contact before closure. The settled upward load bounds for the two completed closures were 0.298–1.237 N and 0.438–0.793 N against the 3.924 N bottle weight. The static force control measured 3.92386 N. Lift and hold remain blocked at the load gate, with place-and-release and RGB-D localization pending. [Metrics, videos, and reproduction](results/v3/P3.02/step3f-leverage/report.md)

## Teleoperation baseline sync (2026-12-25)

Jetson and GB10 now use `feat/unified-teleop@f604be1fb1f679d757377b85b7fea3e96f75b91b`. The affected checks passed on both hosts. The GB10 recorder captured five labeled episodes and validated 225 fixture frames. The bridge passed mocked watchdog and failure checks plus isolated DDS command, hold, and teardown checks. Jetson connection helpers now use SSH keys. [Runbook](doc/G1_LEARNING.md)

## Phase 2/3 software readiness — blockers resolved (2026-12-25)

- **Master Plan synced:** Updated [MASTER_PLAN.md](MASTER_PLAN.md) from `panuza1/obsidian@8131b24` (v3.0 + Mermaid architecture diagram) and recorded the verified teleop baseline.
- **Software blocker 1 resolved — Jetson Pinocchio/CasADi shadowing:** Root cause was `~/.local/lib/python3.10/site-packages/{cmeel.pth,pin-4.1.0,casadi-3.8.2}` shadowing Conda `tv`'s `pinocchio 3.1.0` and `casadi 3.6.7`. Setting `PYTHONNOUSERSITE=1` (added to `tools/learning/xr-python.sh` and Jetson launch commands) restores `from pinocchio import casadi as cpin` cleanly with zero package installs and zero disk impact (`950M` free preserved on Jetson `/`).
- **Software blocker 2 resolved — Teleoperation baseline frozen on `feat/unified-teleop@9f1fcef`:**
  - Committed and pushed the minimal 2-file opt-in `--quest-timeout` + `G1_23_ArmController(watchdog_timeout=...)` port to `panuza1/xr_teleoperate` `feat/unified-teleop` at `9f1fcef` (`9f1fcefcfa1a2745b48aa6ed24d1dc3948866e47`), synced on both GB10 and Jetson.
  - Preserved GB10's prior `main@681de6f` local diff on local branch `backup/gb10-main-681de6f@65e1b69` and in `archive/gb10-xr_teleoperate-main-681de6f.patch`.
  - Preserved VRTRIX UDP (`--glove-port`), G1_23 IK, Inspire DFX, `--authorize-hardware-movement`, `--confirm-hardware-mode`, and `--locomotion-input none`.
- **Hardware-independent regression tests (both hosts PASS):**
  - **Jetson (`PYTHONNOUSERSITE=1` in `tv`)**: 32/32 tests passed in `0.447 s` (`test_g1_23_controller_ik`, `test_real_hardware_guards`, `test_vrtrix_glove`), CLI `--help` verified, `JETSON_G123_IK_INIT_PASS pinocchio=3.1.0 nq=10 nv=10 left_frame=67 right_frame=68`, disk unchanged (`950M` free) ([unified-teleop-jetson-tests.log](results/learning/unified-teleop-jetson-tests.log)).
  - **GB10 (`tools/learning/xr-python.sh`)**: 32/32 unified-teleop tests passed in `1.529 s`, `G123_IK_INIT_PASS pinocchio=3.1.0`, and `tools.learning.smoke` 4/4 tests passed ([unified-teleop-gb10-tests.log](results/learning/unified-teleop-gb10-tests.log), [unified-teleop-gb10-ik.log](results/learning/unified-teleop-gb10-ik.log)).
- **Phase 5 software integration complete (`tools/learning/infer.py` + `tools/learning/test_infer_integration.py`):**
  - Connected `infer.py` via `RobotControllerBridge` directly to the frozen `feat/unified-teleop@9f1fcef` `G1_23_ArmController` and `Inspire_Controller_DFX` (zero edits to `xr_teleoperate`), reusing `G1_23_ARM_POSITION_LIMITS`, `kp`/`kd`/`mode`/`CRC`, velocity clipping, `watchdog_timeout`, shared `arm_stop_event` DFX interlock, and `hold_current_position()` safe stop.
  - Real hardware autonomous execution remains disabled (`REAL_AUTONOMOUS_EXECUTION_ENABLED = False`; CLI rejects `--operator-armed` without `--sim`).
  - Mock integration suite (`tools.learning.test_infer_integration`): 4/4 passed in `0.093 s` (validates limits, `kp`/`kd`/`mode`/`mode_machine`, left/right DFX wiring, fault-trips-`ActionGate` + `hold_confirmed=True`, and `arm_stop_event` blocking DFX writes) ([phase5-infer-mock.log](results/learning/phase5-infer-mock.log)).
  - Real loopback CycloneDDS (domain 173, `lo`) test of `RobotControllerBridge` + `ActionGate`: `PHASE5_LOOPBACK_DDS_PASS arm_cmds=67 hand_cmds=1 hold_confirmed=True` ([phase5-infer-loopback-dds.log](results/learning/phase5-infer-loopback-dds.log)).
  - ACT dry-run: 4 steps, 0 stops, `3.87–4.80 ms` ([infer-act-dryrun.log](results/learning/infer-act-dryrun.log)); GR00T N1.6 dry-run: 4 steps, 0 stops, `103.92–107.10 ms` ([infer-gr00t-dryrun.log](results/learning/infer-gr00t-dryrun.log)).
  - Prior ACT checkpoint save/reload (`reload_max_abs_diff=0.0`), 8-step closed-loop 34-joint DFX mapping + 6/6 fault injections ([summary.json](results/learning/prep-verify/summary.json)), loopback DDS/ZMQ, LeRobot validation, GR00T frozen smoke, and 2,000-tick PhysX replay all remain intact.
- **Remaining genuine hardware-dependent blockers only:** (1) Live G1_23 DDS interface (`eno1` ignored), `rt/lowstate`, `rt/inspire/state` / `DFX_inspire_service`, TeleImager camera mount/FPS, Quest 3 tracking, Windows VRTRIX W4 calibration, supported stance and physical E-stop; (2) explicit operator approvals before hardware motion, 5-episode validation recording, 30–50 episode collection, and ACT/GR00T training.


## Teleoperation-first Master Plan v3.0

Verified the pinned plan and moved active work to the teleoperation-first learning pipeline. The Jetson has Quest G1_23 arm and W4 glove proposal entry points. The GB10 recorder subscribes to published DDS state and targets and records camera receive times and episode outcomes with the XR writer. [Runbook](doc/G1_LEARNING.md)

| Gate | Observed result |
|---|---|
| Isolated DDS and ZMQ camera loopback | Five episodes at 30 Hz, 225 frames, four success labels and one failure label. Distinct measured and commanded samples survived capture. The bounded run took 16.42 s on GB10, with 113,812 KiB peak RSS. Maximum captured state or command age relative to image receipt was 33.88 ms. |
| LeRobot dataset and replay validation | All 225 frames decoded and matched the expected data and episode metadata. Train/validation/test contained 3/1/1 distinct episodes. Native Rerun visualization also exported an RRD from the smaller synthetic fixture. |
| ACT | Native loader batch, CUDA no-gradient forward loss 0.5481, four fixture actions accepted. Warm inference was about 4 ms. |
| GR00T N1.6 | Native v2.1 loader with 22 state/action channels and 16-step horizon. Frozen official base checkpoint and fixture-only normalization produced four finite, in-limit action samples. The native training-batch forward loss was 1.305 and warm inference median was about 100 ms in that run. |
| PhysX | Replayed the first validated ACT loopback action for 2,000 ticks. Final maximum arm error 0.00737 rad, finger error 0.01689 rad and peak joint limit overshoot 0.000277 rad. No closed-loop task outcome inferred. |
| Fault diagnostics | Four adapter tests passed, including a missing image, a stale action, bad joint values, glove ordering, and stale Quest arm target/feedback. Both native training CLIs exposed their flags. The launch adapter rejected fixture training. |

The loopback demonstrates software and local receipt synchronization only. Camera exposure timing, live transport load, Quest and glove calibration, readback, watchdog trips, and supported real robot pick/place require the supervised hardware session. Training requires validated demonstrations and separate approval. [Evidence](results/learning/) · [PhysX trace](results/learning/loopback-sim.jsonl)

An initial N1.6 model smoke invoked the historical runner with `--help`, which it interpreted as a diagnostic run and refreshed the migrated `archive/phase1/phase2/results.json`. The original pre-migration report remains under `archive/originals`, and the preserved action archive SHA-256 stayed identical. Subsequent model output was redirected to `results/learning`; the prior migrated timing JSON was not recovered.


Step 3B established opposing thumb/index/ring contact with the screened DFX configuration, then failed physical lift. Approach error was 3.40 mm with zero contact and 0.028 mm bottle motion. At settled close the thumb, ring and index carried 2.234 N, 0.103 N and 0.049 N respectively. Opposition was lost by 0.190 s into the lift. The bottle remained on the table while peak hold slip reached 43.15 mm. Step 4 remains gated. [Report](results/v3/P3.02/step3b-geometry/report.md).


Step 3 did not pass. The passing Step 2B route and a 4 mm final advance replayed contact-free. Existing DFX closure reached its joint targets but reported 0 N finger/bottle contact. Measured-pose collision reconstruction gives 4.84 mm minimum thumb-to-bottle gap. Lift and hold were gated at closure. Step 4 has not started. [Report](results/v3/P3.02/step3-grasp/report.md).


Step 2B passed the seed 0 precontact gate with waist yaw. Offline pre-grasp/approach IK residuals were 0.61/0.79 mm. IsaacLab settled to 3.52/3.40 mm with 0.00723 rad maximum joint error, zero reported contact, 0.0233 mm peak bottle displacement, and 9.60 mm final palm clearance at 21.07° facing error. P3.02 still requires grasp and lift. Step 3 has not started. [Report](results/v3/P3.02/step2b-waist/report.md).


Step 2 fixed-waist IK stopped at the offline gate. The baseline and both bottle-facing objective variants passed zero of 16 corridors. The best relaxed corridor had pregrasp/approach E1 of 6.57/6.50 mm, 7.10 mm worst E1, 79.87° approach facing error and 100.49 mm palm gap. Branch B recommends waist yaw in Step 2B. No simulation trajectory was issued. [Report](results/v3/P3.02/step2-fixed-waist/report.md).


Step 1C failed the wrist-clear and grasp-feasible gate. The adjusted waypoint had 73.08 mm IK residual and hit the wrist-body contact guard at 0.120 s (45.41 N). No settled result or closing was reached. Branch B is the recommendation for the tested waypoint. Step 2 remains pending. [Gate report](results/v3/P3.02/step1c/report.md).


## P3.02 Step 1B contact versus transient

The recovered original pregrasp target produced E1/E2/E3 7.515/5.303/0.004 mm and 12.146 mm total, correcting the Step 1A reconstructed-target interpretation. Bottle-away approach settled to 8.742 mm after five seconds. Bottle-present replay matched through step 38 and reported 22.799 N wrist contact at step 39 (0.200 s); the approved guard stopped it before evaluation or hold. Transient error and early contact both occurred, so Case 3 is provisional. The original evaluation tick is not recoverable from the trace. [Report](results/v3/P3.02/contact-vs-transient/report.md) · [Timeline](results/v3/P3.02/contact-vs-transient/timeline.csv).

## P3.02 static hold diagnostic

The bottle-parked five-second approach hold using the original attempt 5 joint target produced E1/E2/E3 of 9.077/5.666/0.002 mm at 5 s and 8.740 mm desired-to-USD error. Maximum arm joint error was 0.00857 rad. The historical 46.47 mm was not reproduced under this setup. Pregrasp used recorded measured joint positions as targets and had 17.188 mm desired-to-USD error. IsaacLab implicit-drive torques are estimates. [Report](results/v3/P3.02/static-hold-audit/report.md) · [CSV](results/v3/P3.02/static-hold-audit/hold.csv).

## P3.02 measured precontact corridor · 2026-12-24

Seed 0 replayed the existing target with the cylinder parked outside the workspace after staged pregrasp. Saved commanded and measured states for all 47 joints, the measured palm matrix, contact and limits each physics step. The analysis adds the commanded FK palm and tracking errors, and evaluates the measured rigid body poses using 38 authored collider shapes and the exact recorded pose of the 18 mm radius, 350 mm high cylinder. The 1,516-pair source mesh self check retains its earlier adjacency exclusions.

| Ramp | Checked states including start | Peak palm tracking error | First cylinder overlap | Worst overlap | Final palm position error |
| --- | ---: | ---: | ---: | ---: | ---: |
| 0.35 s | 271 | 71.48 mm | step 82 | 6.56 mm | 8.27 mm |
| 0.70 s | 341 | 29.85 mm | step 153 | 3.36 mm | 8.20 mm |

Both runs reported 0 N on robot bodies, no source mesh self collision, at least 13.60 mm table clearance and at most 0.143 mrad limit overshoot. Both predicted cylinder overlaps occurred during the precontact hold. Step 82 matches the historical cylinder-present contact. An offline 10 mm world +Y translation of the measured wrist/hand geometry gives 6.04 mm cylinder clearance on the slower trajectory. A new IK target and physical replay would be needed to validate that estimate. Neither measured path cleared the cylinder, so the cylinder-present retry and later phases remain gated. [Run status](results/v3/P3.02/measured-trajectory/status.json) · [Reproduction](results/v3/P3.02/measured-trajectory/reproduce.command) · [Slower replay video](results/v3/P3.02/measured-trajectory/slower.avi).

## P3.02 approved diagnostic stopped at precontact · 2026-12-24

The user approved the final DFX-to-cylinder contact test with 5 N and 5 mm pre-close abort guards. The no-contact prerequisite ran on seed 0 after the composite USD path was made absolute. The 47-joint and object start states exactly matched the saved candidate. At step 82 the PhysX filtered view measured 2.14 N at the left middle intermediate, with zero wrist force and 0.029 mm object movement. The left middle proximal joint exceeded its lower limit by 3.01 mrad. The state remained finite. The run stopped at that point and produced a 215-frame video. The saved trace records the failure even though Kit returned code 0.

The prior collision helper passed 0.175 m as the full cylinder height. Rechecking with 0.350 m gives 3.47 mm minimum clearance for the commanded path. FK from the run's recorded joints gives 26.14 mm palm tracking error the step before first reported contact and 24.85 mm at the abort. The middle intermediate at the abort overlaps the cylinder by 0.61 mm against the source mesh and 0.63 mm against an offline convex hull. The prior retreat was authored in pelvis +Y rather than palm-local +Y. The final approach, close, lift and later phases remain gated. [Status and evidence](results/v3/P3.02/direct-interpolation/status.json) · [Video](results/v3/P3.02/direct-interpolation/approved_precontact.avi).

## P3.02 resumed orientation, open-hand and precontact check · 2026-12-24

Reused the existing IK and collision evidence. `G1_23_ArmIK` has no runtime orientation-weight input; upstream uses a soft objective `50*position + 0.5*rotation + regularization + smoothness`. No solver, controller or threshold was changed. The accepted open state has thumb yaw 0.000096 rad, pitch 0.00995 rad, intermediate 0.03518 rad and distal 0.000121 rad. Thumb follower values differ from exact URDF ratios by about 0.019/0.024 rad, within the existing 0.05 rad follower gate. At the captured start, exact source meshes are at least 119 mm from the cylinder; at the corrected grasp goal, thumb links remain 27–68 mm away while the finger links enter the cylinder region.

USD inspection found the source STL bounds are preserved but each hand collision mesh is authored as an enabled convex hull. Measured hull/source volume ratios were 1.25–1.35 for the middle/ring/pinky/index intermediate links and 2.88–4.49 for the sampled thumb links. This can create earlier PhysX contact through filled concavities; collision remains enabled. One evidence-based 40 mm retreat along palm-local +Y yielded a 7.29 mm IK position residual and a 71-sample exact-source-mesh direct path with 3.47 mm object, 8.14 mm table and 0.366 mm self-pair clearance. The final 40 mm approach direction is palm-local -Y. [Measurements](results/v3/P3.02/direct-interpolation/resume-geometry.json) · [Path report](results/v3/P3.02/direct-interpolation/precontact40_collision.json) · [IK command/log](results/v3/P3.02/direct-interpolation/precontact40_pose.py).

An IsaacLab no-contact replay was prepared with the existing controller, gravity feedforward, DFX drives and sensors, but failed during sensor activation before scene ready (`no rigid bodies under /World/Robot`); no joint target was issued. [Log](results/v3/P3.02/direct-interpolation/precontact40_runtime.log) · [Command](results/v3/P3.02/direct-interpolation/precontact40_isaaclab.command). P3.02 remains blocked. The final 40 mm segment would intentionally touch the DFX hand and cylinder. The proposed single-seed test and contact guards are in [contact-test-proposal.md](results/v3/P3.02/direct-interpolation/contact-test-proposal.md). Approval is required before allowing the intended contact or adopting the proposed 5 N / 5 mm diagnostic abort bounds. No later phase started.

## P3.02 focused grasp-geometry correction · 2026-12-24

One correction used the achieved FK rotation of the saved reachable grasp configuration to recompute the same 180 mm palm-local TCP offset, then ran the existing upstream G1_23_ArmIK once. The open-hand state was preserved: left pinky proximal was -0.000025 rad and its follower was -0.0000003 rad. The corrected solver position residual was 12.02 mm, within the unchanged 20 mm threshold; orientation residual was 5.93 degrees. The wrist/TCP offset remains a simulation convention and is not hardware verified.

The 71-sample direct joint-space path check had no self collision across 1516 non-adjacent pairs (minimum separation 0.366 mm). Replacing the old planning proxy with the authored PackingTable collision prim (`boundingCube`, transformed by the P3.01 spawn pose) changed table clearance from a false 9.32 mm overlap to 8.14 mm separation at left_hip_roll. This is consistent with P3.01's actual PhysX contact view reporting 0 N at reset/pregrasp. The object gate still failed: the first cylinder intersection is L_middle_intermediate at alpha 0.87143, with a worst signed separation of -10.57 mm at L_ring_intermediate. Since this is before terminal grasp, it is unintended approach contact. No grasp-path actuator command, closure or lift was run. P3.02 remains BLOCKED; execution stopped before Phase 3.03 and Phase 4/5. [Report](results/v3/P3.02/direct-interpolation/geometry-correction.json) · [Corrected samples](results/v3/P3.02/direct-interpolation/corrected_collision_actual_table.json) · [Reproduction command](results/v3/P3.02/direct-interpolation/corrected.command).

## P3.02 direct interpolation preflight · 2026-12-24

Captured a fresh live 47-joint IsaacLab state after the accepted staged pregrasp using the unchanged P3.01 scene, controller, gravity feedforward, DFX drives and thresholds. The candidate goal is the saved feasible five-joint G1_23_ArmIK grasp vector; all other joint values were copied from the measured start exactly. Before sending a grasp-path command, checked 71 straight joint-space samples using the generated composite URDF collision meshes, self-collision pairs and the accepted object/table placements.

The check found no collision in 1516 non-adjacent self-collision pairs (minimum clearance 0.366 mm). The L_pinky_intermediate collision geometry first intersected the cylinder at interpolation fraction 0.942857; maximum sampled penetration was 10.215 mm. The table AABB also reports 9.324 mm overlap with left_hip_yaw_link at the initial sample, but this conflicts with the accepted P3.01 PhysX trace showing zero contact, so table clearance from this model is inconclusive. No grasp-path actuator command, hand closure, or lift was executed. P3.02 remains BLOCKED and Phases 3.03–5 were not started. [Status](results/v3/P3.02/direct-interpolation/status.json) · [Captured state and path](results/v3/P3.02/direct-interpolation/full_path.json) · [Collision samples](results/v3/P3.02/direct-interpolation/collision_preflight.json) · [Capture video](results/v3/P3.02/direct-interpolation/capture.avi) · [Command](results/v3/P3.02/direct-interpolation/capture.command).

## P3.02 remains blocked at collision-free reachable approach

P2.05 passed after a controlled gravity-off diagnostic identified gravity loading for its original target set. The accepted gravity-enabled setup uses the restored 80 N·m/rad arm stiffness, 4 N·m·s/rad damping, 25 N·m effort limits, validated DFX drives, and upstream Pinocchio RNEA feedforward on the ten named arm joints. The unchanged 20 mm gate passed all five targets and nominal ready return. [Metrics](results/v3/P2.05/gravity-pinocchio/metrics.json) · [Trace](results/v3/P2.05/gravity-pinocchio/full.jsonl) · [Video](results/v3/P2.05/gravity-pinocchio/palms.avi).

P3.01 passed three tabletop reset/pregrasp trials using the measured table collision height, validated G1_23 base pose and reachable object placement. Errors were 12.07–12.19 mm; reset and approach robot contact were zero. [Metrics](results/v3/P3.01/metrics.json) · [Trace](results/v3/P3.01/attempt10/full.jsonl) · [Video](results/v3/P3.01/attempt10/pregrasp.avi).

P3.02 remains BLOCKED before closure. The original grasp target had 6.21 mm solver residual but 46.47 mm measured palm error; left shoulder pitch and elbow errors were -63.56 and -50.16 mrad. The 25 N·m effort limit and target buffer were not implicated; gravity-off only improved the miss to 42.42 mm.

Reachability-first planning found a supported object placement at world `(0.02, 0.22, 0.969 m)` and a static side grasp pose from measured P2.05 target_3 joints. Its solver residual is 9.60 mm, orientation residual 18.45°, and minimum arm joint margin 1.401 rad. P3.01 pregrasp passed; neutral vertical clearance lift settled within 14.78 mm with zero contact, and the high oriented stage was reached without object contact. The first Cartesian descent waypoint then failed the unchanged solver gate at 32.43 mm. A 175-node deterministic reachability grid had 81 individually reachable nodes but no connected stage-to-grasp route. No final grasp command, closure, lift or hold was run. [Reachability summary](results/v3/P3.02/reachability-grid/summary.json) · [Final trace/video](results/v3/P3.02/attempt41-measured-target3-x02/) · [Metrics](results/v3/P3.02/metrics.json).

The alternate attempt18 pose still serves as a negative collision example: 11.02 mm measured tracking and 8.68 mrad joint tracking, but 9.57 N wrist contact and cylinder displacement. The P2.05 controller, gravity feedforward, DFX drives and all acceptance thresholds remain unchanged. P3.03, Phase 4, and Phase 5 are gated on P3.02/P3.03; none were run because the approach gate did not pass.

## P3.02 G1_23 cuMotion adapter result · 2026-12-24

Built a planning-only URDF/XRDF from the validated G1_23 + DFX composite. It has 68 joints (21 fixed, 47 movable); exact named five-DoF left arm mapping, with the other 42 moving joints held at the declared neutral/open state; 57 circumscribed collision spheres from the source collision geometry; and 111 near-link self-collision exclusions. Finger collision spheres remain active for self-collision and are omitted only from world obstacle checks for terminal grasp contact. The world included the measured table AABB and a conservative OBB around the tabletop cylinder in pelvis coordinates. The goal reuses the accepted existing-IK static grasp configuration and passes source arm limits. The start was mistakenly copied from attempt41 target rather than measured q (5.89 mrad max difference). The other 42 movable joints were assumed zero/open without verification against IsaacLab nominal articulation state; the URDF 21 fixed joints are preserved.

cuMotion returned `path_found=false` with the measured table/object obstacles after 1.39 ms. The one permitted targeted correction replaced the unsupported cylinder API with a conservative OBB; the planner still returned no path. No trajectory existed to replay in IsaacLab; no contact, closure, lift, or hold was attempted. This is not a valid exact-state feasibility verdict because start/fixed-state inputs were not fully verified; it also does not identify whether an endpoint collides, the conservative sphere/self-collision model rejects the route, or the planner has a limitation. P3.02 remains BLOCKED; stop under the one-correction limit. The validated controller, gravity feedforward, DFX drives and acceptance gates are unchanged. [Assessment](results/v3/P3.02/cumotion-adapter/assessment.md) · [Model report](results/v3/P3.02/cumotion-adapter/model/model_report.json) · [Planner result](results/v3/P3.02/cumotion-adapter/plan.json) · [Command](results/v3/P3.02/cumotion-adapter/plan.command) · [Log](results/v3/P3.02/cumotion-adapter/plan.log).

## P3.02 motion-planning compatibility update · 2026-12-24

Stopped Cartesian waypoint grid work as requested. Inspected the installed Isaac Sim 6.1 motion stack and ran a headless Kit compatibility probe on GB10. cuMotion 1.1.0a2 loaded from the bundled aarch64 extension; CUDA reports NVIDIA GB10; `GraphBasedMotionPlanner.plan_to_cspace_target` imports and the bundled Franka model config loads. The API is collision-aware and accepts configuration-space start/goal joint vectors. IsaacLab's cuRobo adapter is source-only in this checkout (`curobo` and `isaaclab_mimic` are absent from the active venv), so the installed cuMotion extension is the compatible existing implementation. No dependencies or runtime files were changed.

A packaged Franka C-space planning smoke returned a two-waypoint path with an empty world, validating actual planner execution but not collision avoidance. The generic planner probe does not qualify G1_23. Only Franka and UR10 robot configs ship with the extension; the project has no exact G1_23 + DFX XRDF/collision-sphere config. Archived G1 planner configs use a different G1_29 upper-body model and old cuRobo environment. No G1 trajectory or grasp was run. P3.02 remains BLOCKED. The next bounded P3.02 step is a single robot-config adapter from the accepted G1_23 + DFX URDF and measured fixed joints, with named 5-DoF endpoints from existing IK, tabletop/object obstacles, and full simulation trajectory validation. If representation fails after one targeted correction, stop for fallback review. No more Cartesian grids. [Assessment](results/v3/P3.02/motion-planner-compat/assessment.md) · [Probe result](results/v3/P3.02/motion-planner-compat/compatibility.json) · [Log](results/v3/P3.02/motion-planner-compat/probe.log).

## P2.04 named-joint and frame interface passed

The isolated upstream tv worker passed the exact named-joint round trip, XYZW rotation fixtures and all six FK pose comparisons. Recreated the worker’s Pinocchio Data for the model with upstream-added palm frames. Maximum palm error was 0.000309 mm and reported rotation error was 0°. [Evidence](results/v3/P2.04/frames/metrics.json). P2.05 is PASS; see the active P3.02 status above.

## P2.03 mounted contact accepted

The known sphere-block collision produced 0.27468 N at step 12 from the IsaacLab tensor sensor while the event callback returned zero. The original DFX placement produced net sphere forces but zero target force; live queries found the palm over the follower and measured finger drift. The follower collision shape is an enabled convex hull with no matching authored pair/group filter. A lateral sphere sweep certified a path to the intended link. The targeted check reported 19 samples from step 51, peak normal impulse 0.0021162 N·s, and 2,000 finite steps within the position and velocity limits. The tested drive configuration was unchanged. [Control](results/v3/P2.03/contact-control/full.jsonl) · [Original fixture](results/v3/P2.03/contact-legacy/full.jsonl) · [Aimed report](results/v3/P2.03/contact-aimed/full.jsonl) · [Close-up](results/v3/P2.03/contact-aimed/hand.avi). P2.04 is PASS; see the active P3.02 status above.

## P2.03 hand repeatability passed and contact probe blocked

The full composite passed all 12 independent DFX channel checks plus ten close/open cycles per hand over 10,800 finite steps. Worst master target error was 0.00648 rad, worst follower relation error 0.01381 rad, minimum measured close/open excursion 0.07577 rad and maximum limit overshoot 0.000318 rad. The 880-frame video is poorly framed for inspecting hand details. The later 2,000-step mounted probe stayed finite but reported no contact on any body, including the intended left middle follower. This run did not distinguish a trajectory miss from missing reporter data. [Motion metrics](results/v3/P2.03/cycles/metrics.json) · [Contact metrics](results/v3/P2.03/contact/metrics.json).

## P2.02 independent drive qualification

Approved independent-drive fallback generated in `assets/robots/g1-23-inspire-dfx/independent-drives/`. Each hand exports six ordered masters, six movable followers and URDF-derived ratio, offset and source limits. Both isolated hands, the one-hand assembly and the full 47-joint assembly passed 2,000 steps at the accepted PhysX settings. Full maximum overshoot was 0.000317808 rad and the closest neutral collider AABB separation was at least 0.0794 m. The simulated wrist-to-palm transform is +0.20 m along wrist X, identity rotation. [Run metrics](results/v3/P2.02/qualification/metrics.json) · [Mount evidence](results/v3/P2.02/qualification/mount_clearance.json).

## P2.01 coupling follow-up passed causal isolation

The three allowed coupling hypotheses are complete. Authored Newton mimic and explicit PhysX mimic both failed at step 34. Removing the hard constraints with all 12 joints active passed 200 steps at the same drive settings, and restoring the original reproduced the failure. The G1_29 reference has independently driven followers without hard mimic. The same representation with URDF-derived follower targets ran 2,400 finite steps and one correct isolated cycle. Peak velocity was 0.36914 rad/s, position overshoot 0.0000357 rad, and maximum moving relation error 0.03128 rad. See the [coupling experiment](results/v3/P2.01/coupling/hypotheses.md) and [metrics](results/v3/P2.01/coupling/metrics.json).

## P2.01 PhysX isolation update

P2.01 stopped at its three-hypothesis limit. The isolated left DFX hand exceeded its pinky follower limit at step 2 and had non-finite root velocity at step 45. With only the reference velocity cap, authored damping, or increased effort cap changed, it failed at steps 36, 43, and 35 respectively. The paired USD and effective runtime comparison, commands, traces, and metrics are saved. P2.02 remains gated on a demonstrated cause. [P2.01 evidence](results/v3/P2.01/physx/hypotheses.md)

## 2026-12-24 G1_23 + DFX blocker work (latest)

- **Task A does not pass.** Same-script G1_29 Inspire baseline completed 2,000 PhysX steps at `dt=0.005`, gravity `-9.81`, solver iterations `8/4`, self-collision disabled; max joint speed was `6e-6 rad/s`. G1_23 body-only passed 2,000 steps (max `0.000123 rad/s`). A fixed-base left DFX hand failed by itself, and G1_23 + left DFX failed. Therefore the old G1_23 rubber-hand geometry and wrist mount are not the initiating source of the hand NaN.
- **First failure details:** on the updated composite generated from the G1_23 IK frame, `L_pinky_proximal_joint` first exceeded its USD/Isaac limit at step 19 (`2.165823 rad`, upper limit `1.7`). Joint values then diverged before root state: at step 40 max `|q|=2.392e6`, max `|qd|=1.544e8`; step 41 max `|q|=4.617e9`, max `|qd|=4.904e11`; step 42 max `|q|=1.150e18`, max `|qd|=3.423e19`. First non-finite tensors were joint position/velocity and root position/quaternion/velocity at step 43. This is the first joint-level divergence; source log: [g123_mount_ik_020m_2000.log](results/g1_23_integration/g123_mount_ik_020m_2000.log).
- **Isolation/diagnostics:** G1_23 body only and G1_29 pass; left hand-only and G1_23 + left hand fail. Gravity off and `dt=0.001` still failed. Self-collision was already off. A 0.02 rad initial margin and 1 Nm effort limit still failed. Replacing mimic joints with fixed joints passed 2,000 steps, but removes the required finger articulation and is diagnostic only. USD inspection found one articulation root, 47 composite revolute joints, no non-positive composite mass/inertia, and four Newton mimic custom-attribute sets (thumb intermediate/distal factors 1.6/2.4 on each hand). That is not proof of PhysX mimic enforcement; joint mapping/sign/limit conversion still needs a targeted inspection. USD angular drives are stored as stiffness `1.745329` and damping `0.017453` per degree, max force `1 N`; smoke runs override this using IsaacLab `ImplicitActuatorCfg` at `80 N·m/rad` and `4 N·m·s/rad`. The source hand-only failure rules out a wrist overlap as the cause. Evidence is in `results/g1_23_integration/` including `isolate_*.log`, `diag_*.log`, and `usd_physics_inspection.json`.
- **Mount generation corrected, hardware unverified:** the prior G1_29 wrist transform was not appropriate to copy because G1_23 has no wrist pitch/yaw. `tools/build_g1_23_inspire_dfx_urdf.py` now derives both hand-base origins from the existing upstream `G1_23_ArmIK` frame: `wrist_roll_joint` plus `[0.20, 0, 0] m`, identity rotation. The new generated full URDF and its `full.mounts.json` are under `assets/robots/g1-23-inspire-dfx/isolation/`. This is the upstream IK/TCP frame convention, not an authoritative mechanical flange measurement; `hardware_mount_verified=false`. Converted USD and actual 2,000-step attempt are in `isolation/full.usd/` and the log above. The new mount does not resolve the hand instability.
- **Task B1/B2 outcome:** existing env scan found `pinocchio.casadi` absent in `env_isaaclab` and `unt_sim` (Pinocchio 2.7.0); Pinocchio is absent in `g1_sdk`, `go2_stairs`, and `unitree_rl_mjlab`. Existing `tv` already has Pinocchio 3.1.0 with `pinocchio.casadi`. No new environment was needed. B1 results: [pinocchio_casadi_envs.log](results/g1_23_integration/pinocchio_casadi_envs.log).
- Ran the existing upstream `G1_23_ArmIK` constructor in a separate `tv` process: **PASS**, 10 DoF, frames 67/68 ([log](results/g1_23_integration/existing_g123_ik_init.log)). No IsaacLab IPC or Cartesian tracking was started because Task A is still blocked. Thus 2 cm target accuracy, 5-DoF limits, quaternion conversion, and end-effector-to-Inspire alignment have not passed. No grasping or hardware commands were run.
- **Gate:** do not attempt the 10-cycle hand test or Cartesian tracking yet. The evidence identifies a DFX hand dynamics/mimic conversion failure family but does not prove a single root cause or a safe fix. Next isolate and correct the converter/PhysX mimic behavior while retaining six independent DFX master channels; then repeat 2,000-step stability and 10 open/close cycles before IPC tracking.

Reproduce the updated generated-composite stability run from `runtime/IsaacLab-v3.0.0-EA`:

```bash
cd /home/admin/Documents/jeng/humanoid-vla
python tools/build_g1_23_inspire_dfx_urdf.py --variant full
cd runtime/IsaacLab-v3.0.0-EA
OMNI_KIT_ACCEPT_EULA=YES LD_PRELOAD=/lib/aarch64-linux-gnu/libgomp.so.1 \
  uv run --extra isaacsim python scripts/tools/convert_urdf.py \
  /home/admin/Documents/jeng/humanoid-vla/assets/robots/g1-23-inspire-dfx/isolation/full.urdf \
  /home/admin/Documents/jeng/humanoid-vla/assets/robots/g1-23-inspire-dfx/isolation/full.usd \
  --fix_base --merge_joints
OMNI_KIT_ACCEPT_EULA=YES PYTHONUNBUFFERED=1 \
PYTHONPATH=/home/admin/Documents/jeng/humanoid-vla \
LD_PRELOAD=/lib/aarch64-linux-gnu/libgomp.so.1 uv run --extra isaacsim python \
  /home/admin/Documents/jeng/humanoid-vla/tools/g123_dfx_sim_smoke.py --steps 2000 \
  --usd /home/admin/Documents/jeng/humanoid-vla/assets/robots/g1-23-inspire-dfx/isolation/full.usd/full_1/full.usda \
  --label g123_mount_ik_020m
```

## 2026-12-24 G1_23 embodiment priority

- Read-only inspection of the active `xr_teleoperate` checkout found `assets/g1/g1_body23.urdf` and `G1_23_ArmIK`. The URDF has 33 links/32 joints, five arm joints per side (10 total), and wrist-roll child links named `*_wrist_roll_rubber_hand`. The existing IK defines end-effector frames 0.20 m along each wrist-roll link. Its low-level `G1_23_ArmController` is DDS-backed and is not the simulation actuator path.
- Standalone `inspire_hand_left.urdf` and `inspire_hand_right.urdf` each have 18 links, 17 joints, 12 revolute joints and six mimic joints, matching six DFX command channels per hand. The integration attempt appended them to G1_23 and generated a composite USD; simulation stability and physical G1_23 mount validity remain unverified.
- `tools/inspect_g1_23_assets.py` passed structural link/mesh checks, joint counts, Pinocchio model construction, and neutral-pose forward kinematics. Machine-readable result is [assets.json](results/g1_23_preflight/assets.json). It confirms source kinematics/components, not simulated DFX compatibility or tracking.
- The upstream `G1_23_ArmIK` module imports CasADi and Meshcat at module load; neither is installed in the preserved Python 3.11 runtime. No dependency changes were made. Use the native IsaacLab differential IK path once the correct composite USD/mount is available, or explicitly add the minimum upstream solver dependencies later if required.
- Current gate: G1_23 composite physics is unstable beyond 23 steps; Cartesian no-contact tracking has not run. Pick/place, RGB-D localization, VLM, and synchronized demonstration recording remain queued behind physics stability, hand motion and IK tracking. Keep G1_29 as the validated fallback and both Isaac runtimes unchanged.

## 2026-12-24 G1_23 + RH56 DFX integration attempt

- Extracted the existing G1_29 Inspire USD neutral-pose transform from each `wrist_roll_link` to `hand_base_link`, then reused those measured transforms in a generated G1_23 composite URDF. Left XYZ/RPY: `(0.1255006, 0.0029760, -0.0000067) m / (0.000055, -0.000060, 1.570608) rad`; right: `(0.1255006, -0.0029760, -0.0000067) m / (3.141538, -0.000067, -1.570601) rad`. See [mount_mapping.json](results/g1_23_integration/mount_mapping.json). These are verified against the G1_29 USD, not yet against the physical G1_23 wrist interface.
- Reused the DFX order in `xr_teleoperate/teleop/robot_control/hand_retargeting.py`: pinky, ring, middle, index, thumb proximal pitch, thumb proximal yaw. Each hand's mimic joint relations were retained from the upstream URDF.
- Generated [composite URDF](assets/robots/g1-23-inspire-dfx/g1_23_with_inspire_dfx.urdf) and converted it with Isaac Sim 6.1's URDF importer to [composite USD](assets/robots/g1-23-inspire-dfx/g1_23_with_inspire_dfx.usd/g1_23_with_inspire_dfx/g1_23_with_inspire_dfx.usda). Actual Kit physics load passed for two steps with 47 movable joints and finite state ([log](results/g1_23_integration/two_step_pass.log)). The original conversion became non-finite at step 11; merging fixed joints delayed this to step 23, but did not resolve it ([merged failure log](results/g1_23_integration/merged_120_step_failure.log)). A valid hand open/close measurement was blocked by this preceding instability; no successful hand motion is claimed.
- Added CasADi and Meshcat to the isolated 6.1 environment. Upstream `G1_23_ArmIK` still cannot import because the installed Pinocchio wheel has no `pinocchio.casadi` binding. Pinocchio's pip wheel omits that optional binding; the upstream project discussion recommends its Conda build for CasADi support ([Pinocchio discussion](https://github.com/stack-of-tasks/pinocchio/discussions/2708)). I did not replace IsaacLab's Pinocchio or install a second incompatible Pinocchio build. The existing native IsaacLab differential IK is the remaining reuse path.
- No-contact Cartesian tracking, valid hand motion, video, and pick/place are not passed. Do not attempt physical grasp or hardware control. Next resolve articulation instability and use the IsaacLab differential IK against the actual palm frames, restricted to G1_23's five arm joints per side. Preserve G1_29 and both environments.

## 2026-12-24 post-OTA continuation

- Host now reports NVIDIA GB10, driver `580.196.07`, kernel `7.0.0-1028-nvidia`, CUDA driver API `13.0`, Ubuntu `24.04.5` (ARM64). The preserved `unt_sim` environment was revalidated: GPU visibility, Isaac Sim 5.1, IsaacLab 0.54.4, G1 29DoF + Inspire assets, pick/place task registration, runtime hand-joint mapping and the combined Inspire gesture smoke test passed. PyTorch `2.9.0+cu130` warns that GB10 compute capability 12.1 is beyond its declared maximum 12.0; the Isaac Sim tests nevertheless completed.
- Preserved GR00T N1.6 inference was rerun offline on four existing training-set anchors: 4/4 passed, action output `[1, 50, 128]`, warm median `110.35 ms`, normalization re-encode error at most `3.83e-7`. This remains an in-sample offline check, not a manipulation or held-out evaluation.
- Reused the preserved IsaacLab native Pink IK + Inspire-hand scripted baseline in the actual G1 + Inspire physics scene after the OTA. It completed 225 control steps / 1,350 physics steps and saved [scripted_pick_place.mp4](results/post_update/phase21/scripted_pick_place.mp4), 225 frames at 20 fps, with telemetry in [results.json](results/post_update/phase21/results.json), [trace.jsonl](results/post_update/phase21/trace.jsonl) and [run_metadata.json](results/post_update/phase21/run_metadata.json) (host, command, gates and SHA256). No object pose write or attachment was used. Result is `PARTIAL`: max lift `0.01025 m` versus the `0.06 m` gate, grasp-relative hold error `0.39487 m` versus `0.05 m`, and placement was correctly skipped. Joint-limit overshoot remained below `0.001 rad`.
- Phase 2.1 acceptance therefore remains blocked. Do not start Phase 2.2/2.3 until the stable contact grasp/lift gate passes. The repeat reproduced the known wrist/hand alignment failure; it does not justify blind parameter tuning.
- Isaac Lab `v3.0.0-EA` (`ae37b028ea415c91ea2bc32609efcd759ed2b974`) and Isaac Sim `6.1.0.0` are installed in isolated checkout `runtime/IsaacLab-v3.0.0-EA`; shared IsaacLab and `unt_sim` remain unchanged. The isolated environment reports Python 3.12.14, IsaacLab package 17.0.2, PyTorch 2.11.0+cu130, CUDA 13.0 and GPU visibility. With the user's EULA authorization, Kit AppLauncher started and closed. The preserved `Isaac-PickPlace-Cylinder-G129-Inspire-Joint` task completed setup, reset and 120 zero-action steps; action dimension was 53 and all final joint positions were finite. The isolated adapter handles the old `sim.physx` config name and the preserved task's 0.54 observation/device assumptions, and substitutes an inert DDS registry. This is a runtime/task smoke, not controller or manipulation acceptance. Evidence: [runtime log](results/post_update/isaacsim61_g129/runtime.log) and [metadata](results/post_update/isaacsim61_g129/run_metadata.json). NVIDIA's [6.1 ARM64 matrix](https://docs.isaacsim.omniverse.nvidia.com/6.1.0/installation/requirements.html) lists DGX Spark, DGX OS 7 and driver 580.159.03. Driver 580.196.07 exceeds the listed version, while Ubuntu 24.04.5 differs from listed DGX OS 7; observed runtime startup is not official platform qualification.

Plan baseline: Humanoid VLM / VLA Master Plan v2.0, pinned commit `9bfeef1b4a55e54384dbc3cc98a32247baef0309`, blob `5b130d47eb80e88bd94617fc8aa8e1ae4782d9ad`.

## 2026-12-24 continuation: launch import diagnosis

Fixed `sim_main.py` to prepend the preserved submodule source directory `teleimager/src` to `sys.path`. The installed `teleimager 1.6.0` is editable but its metadata points to the old pre-move location `/home/admin/Documents/jeng/unitree_sim_isaaclab/teleimager`; no reinstall was needed. Verified direct import resolves to `/home/admin/Documents/jeng/humanoid-vla/teleimager/src/teleimager/image_server.py` and verified `sim_main.py --help` exits 0 under `unt_sim`. The full simulator loop was not launched by that help check.

XR reuse inspection: `/home/admin/Documents/jeng/xr_teleoperate/teleop/robot_control/robot_arm_ik.py::G1_29_ArmIK` returns 14 arm joints ordered left 7 then right 7, matching the named G129 arm joints. `G1_29_ArmController` is DDS-backed, so it must not be reused for this simulation-only task; IsaacLab joint position actions remain the actuator path. The XR IK solver loads `g1_body29_hand14.urdf` with hand joints locked and models each wrist target at a 5 cm local offset from the wrist yaw joint. The XR pose frame and that offset have not yet been validated against the Inspire USD. No IK motion has been sent and no arm tracking result is claimed.

## Consolidation and execution update

- Copied `/home/admin/humanoid-vla-phase1` into `archive/phase1`. Checksum dry-run showed no differences; source and copy each have 32,518 files and 12 GB. Original was relocated, intact, to `archive/originals/home-admin-humanoid-vla-phase1` after comparison.
- Copied `/home/admin/unitree_sim_isaaclab` into `archive/source-unitree_sim_isaaclab`, retaining its Git repo, `teleimager` submodule and untracked `unitree_sim_isaaclab_usds` payload. Checksum dry-run showed no differences; original was relocated intact to `archive/originals/home-admin-unitree_sim_isaaclab`. Its original Git head is `e30c25b`; archived submodule head is `b81de448`.
- Copied `/home/admin/Isaac-GR00T` (11.8 GB) into `archive/source-Isaac-GR00T`; checksum dry-run showed no differences. Git head `e29d8fc`, three local tracked modifications, three untracked setup files and five submodules are present. Original was relocated intact to `archive/originals/home-admin-Isaac-GR00T`. Copied and relocated `/home/admin/gr00t-mimic-setup` into the matching archive paths (3.64 MB).
- Preserved the 6.57 GB NVIDIA GR00T-N1.6-3B HF cache under `archive/models/huggingface-hub/`; checksum dry-run showed no differences. Preserved a snapshot of `/home/admin/Documents/jeng/xr_teleoperate` under `archive/source-xr_teleoperate` at Git head `681de6f`; its source remains a shared checkout outside the project as well.
- Fixed generated venv activation/pip command references in the migrated phase1 copy to use its new `archive/phase1` path. Python symlinks still resolve to `unt_sim` (py311) and the existing uv Python 3.12 interpreter; no package reinstall was performed. GR00T inference imports its package from `archive/source-Isaac-GR00T` via explicit `PYTHONPATH`.
- Verified SHA256 manifests for both checkpoint shards, saved action NPZ, phase2 results, two parquet episodes, two dataset MP4s and phase3 outputs. `phase2/verify_artifacts.py` passed all four saved action records. This verifies archived bytes and artifacts, not a new model run.
- `sim_main.py` now prepends local `teleimager/src`; the prior `teleimager.image_server` import failure came from stale editable-install metadata pointing to the former jeng folder. Direct import and `sim_main.py --help` passed.
- Re-ran native GR00T N1.6 inference from the migrated source, checkpoint, dataset and runtime overlay. Exit 0; 4/4 samples passed with output tensor `[1, 50, 128]`, processor normalization re-encode error below `4e-7`, and warm median 109.71 ms. `phase2/verify_artifacts.py` and `phase3/verify_evaluation.py` passed; phase2 output hashes were refreshed. This is training-set-only offline inference.
- Added `--offline_steps N` to `sim_main.py`: it makes a finite run through the actual entrypoint without starting DDS or the image server. Headless G129 Inspire scene completed 120 steps with exit code 0 on Isaac Sim 5.1. The existing no-DDS `sim_core_smoke.py` also completed 120 steps with exit code 0. Both created the task with 53 joint-position action dimensions and cameras enabled.
- At the earlier pre-OTA validation, GUI was unavailable in that command session and no video was made. The post-OTA native Pink IK run below now provides new video evidence.
- Historical pre-OTA snapshot: GB10 ARM64, Ubuntu 24.04.4, driver 580.142. NVIDIA Isaac Sim 6.1 aarch64 docs list DGX OS 7 and driver 580.159.03; Isaac Sim 5.1 docs list DGX OS 7.2.3 and driver 580.95.05. At that point no 6.1 stack was installed. The current post-OTA state and isolated 6.1 runtime results are recorded at the top of this file. Existing `unt_sim` (Python 3.11.15, Isaac Sim 5.1) remains unchanged as fallback. Official compatibility refs: [Isaac Sim 6.1 requirements](https://docs.isaacsim.omniverse.nvidia.com/6.1.0/installation/requirements.html), [Isaac Sim 5.1 requirements](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/requirements.html), [Isaac Lab 3.0 release notes](https://isaac-sim.github.io/IsaacLab/main/source/refs/release_notes.html).

Tested finite sim_main command:

```bash
LD_PRELOAD=/lib/aarch64-linux-gnu/libgomp.so.1 /home/admin/miniconda3/envs/unt_sim/bin/python sim_main.py --offline_steps 120 --headless --enable_cameras --device cuda --task Isaac-PickPlace-Cylinder-G129-Inspire-Joint
```

Phase 2.1 is still not PASS. Home/ready was only the default reset scene; G129 Inspire runtime mapping was tested in the prior validator and the 6.1 finite-step task smoke is recorded at the top. Independent hand position evidence is limited to previous hand smoke testing. No XR Cartesian solver was integrated because its pelvis frame and 5 cm wrist offset have not been checked against this Inspire USD. The post-OTA native Pink IK baseline video and metrics show arm motion but failed grasp/lift; release and repeatability remain unverified. Upstream G1_29 solver is in `/home/admin/Documents/jeng/xr_teleoperate/teleop/robot_control/robot_arm_ik.py`; its low-level arm controller is DDS-backed and must not be called from this phase.

## Workspace

- Main project moved intact from `/home/admin/Documents/jeng/unitree_sim_isaaclab` to `/home/admin/Documents/jeng/humanoid-vla` (Git history and submodule retained).
- Shared dependencies remain in their original folders: `IsaacLab`, `xr_teleoperate`, `cyclonedds`, and `unitree_sdk2_python`.
- Existing environment `/home/admin/miniconda3/envs/unt_sim` remains external and was not rebuilt.
- Runtime imports work after relocation. Project launcher paths are computed from the script location. The simulator task config still references the shared IsaacLab checkout at its existing absolute path.

## Phase 2.1 status

Not complete. Existing G1 + Inspire scene and joint/controller code are retained. The existing validation script passed GPU, environment, Isaac Sim/Lab imports, assets, task registration, and Inspire runtime joint mapping; gesture smoke test was still running at last observation. This does not validate Cartesian wrist tracking or contact grasp/lift. No new controller or grasp claim is made.

Follow-up: `tools/test_inspire_sim_gestures.py` now accepts `--gesture open|close|all` and checks for at least 0.02 rad measured motion after each command. The isolated open run exited 0. The close run launched Isaac successfully but its combined command returned 1 because the expected result lines were absent from the captured log; treat close as inconclusive, not PASS. This check only covers both hands together, not independently each hand.

The G129 task config uses `JointPositionActionCfg` for all 53 joints; the imported `pink.tasks.FrameTask` is unused. The 6.1 adapter validates the existing task and joints, while the preserved Pink IK + Inspire hand baseline remains a separate 5.1 controller trial. Its wrist error reached `0.222 m` in pregrasp and object speed peaked at `12.04 m/s` during the collision/displacement sequence; this is not valid contact-quality evidence. The baseline video and trace are saved, but no stable grasp/lift has passed. A Cartesian controller adaptation into the G129 joint-action task and independent arm target checks remain outstanding.

The GUI was unavailable in this session (`GLFW initialization failed`, no display), so GUI launch and GUI observation are unverified. Headless runtime did start the G1 Inspire pick/place scene.

## Commands

```bash
cd /home/admin/Documents/jeng/humanoid-vla
conda activate /home/admin/miniconda3/envs/unt_sim
./sim_main.py --device cuda --enable_cameras --task Isaac-PickPlace-Cylinder-G129-Inspire-Joint
PYTHON_BIN=/home/admin/miniconda3/envs/unt_sim/bin/python ./scripts/validate_g1_inspire_dgx.sh
```

Existing hand-focused smoke check:

```bash
cd /home/admin/Documents/jeng/humanoid-vla
PYTHON_BIN=/home/admin/miniconda3/envs/unt_sim/bin/python
"$PYTHON_BIN" tools/test_inspire_sim_gestures.py --headless --enable_cameras --device cuda
```

This smoke check can select `--gesture open`, `--gesture close`, or `--gesture all`; it is still a hand test, not independent home/reach/pregrasp/grasp/lift/release regression coverage. Do not interpret it as passing those skills.

## Evidence

- Validator output and Isaac logs: `/tmp/isaaclab/logs/` and `/home/admin/miniconda3/envs/unt_sim/lib/python3.11/site-packages/isaacsim/kit/logs/Kit/Isaac-Sim/5.1/`.
- Before the post-OTA continuation, no new video or successful grasp/lift evidence had been generated. The new failed grasp/lift repeat and its video are recorded above.

## Blockers

- Need an available X display for GUI verification.
- Need complete gesture validator result and focused regression coverage for independent basic skills.
- IK frame/workspace/tracking errors remain unresolved; grasp tuning is therefore still blocked per plan.
- Launcher `scripts/run_g1_inspire_pickplace_dgx.sh` requires `DGX_IP` and `DDS_INTERFACE`; it is the DDS path, not the local basic-skill runner.
