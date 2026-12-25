---
title: Humanoid VLM VLA Master Plan
date: 2026-12-25
status: locked-baseline
version: 3.0
tags: [fibo, humanoid, robotics, vlm, vla, imitation-learning]
---
# Humanoid VLM / VLA — Master Plan v3.0

## Objective
Teleop-first, learning-first. Collect human demonstrations on real G1_23 + Inspire RH56 DFX using Quest 3 controllers and VRTRIX gloves; train a learned policy to pick up a bottle and place it in a box autonomously. Standalone VLM is optional. No locomotion.

## Stack
- GB10: main training, inference, storage and IsaacLab; ARM64 Ubuntu 24.04.4, CUDA 13.0.88, 121 GiB visible RAM, ~2.84 TiB free at original inspection.
- Windows notebook: VRTRIX, development and visualization; RTX 3050 4 GB, RAM 32 GB.
- Jetson AGX Orin 64 GB: teleoperation runtime only. No model training or policy inference on Jetson; GB10 handles both. Disk previously nearly full; no cleanup or large downloads without approval.
- Real robot G1_23, Inspire RH56 DFX, Quest 3, VRTRIX, xr_teleoperate, Unitree SDK2/DDS.
- LeRobot dataset; ACT baseline, GR00T N1.6 primary VLA candidate; N1.7 and π0.5 alternatives subject to compatibility.
- Preserve IsaacLab G1 29 DoF + Inspire, MuJoCo, existing runtime and evidence. Do not assume direct 29-to-23 DoF or DFTP-to-DFX mapping.

## Target system architecture

Planned architecture, not a claim of completed integration. Mermaid renders directly in GitHub and Obsidian.

```mermaid
flowchart TB
    subgraph INPUT["Human demonstration"]
        Q["Meta Quest 3 controllers"]
        W["Windows notebook / VRTRIX gloves"]
    end
    subgraph J["Jetson AGX Orin — teleop only"]
        IK["Arm IK"]
        HR["Hand retargeting / glove input"]
        T["Teleop command interface + safety"]
        IK --> T
        HR --> T
    end
    subgraph R["Real robot"]
        G["Unitree G1_23 + Inspire RH56 DFX"]
        S["Camera + measured robot and hand state"]
        G --> S
    end
    Q --> IK
    W --> HR
    T -->|"DDS / verified hand interface"| G
    S -->|"Feedback"| T
    T -->|"Executed commands + timestamps"| REC
    S -->|"Images + measured state"| REC
    REC["Existing recorder / minimal adapter<br/>Recording host to be verified"]
    subgraph B["GB10 — storage, training and inference"]
        D["Raw demonstrations"]
        V["LeRobot conversion + validation"]
        L["Validated dataset / episode splits"]
        A["ACT baseline"]
        N["GR00T N1.6 fine-tuning"]
        C["Trained checkpoint"]
        E["Offline evaluation + simulation"]
        P["Policy inference"]
        SAFE["Action mapping + safety validation"]
        D --> V --> L
        L --> A --> C
        L --> N --> C
        C --> E --> P --> SAFE
        OPT["Standalone VLM — optional"] -.-> P
    end
    REC --> D
    S -->|"Live observations during deployment"| P
    U["Task instruction"] --> P
    SAFE -->|"Approved autonomous execution only"| G
    classDef input fill:#dbeafe,stroke:#2563eb,color:#172554
    classDef compute fill:#dcfce7,stroke:#16a34a,color:#14532d
    classDef safety fill:#fef3c7,stroke:#d97706,color:#78350f
    class Q,W,U input
    class D,V,L,A,N,C,E,P compute
    class T,SAFE safety
```

Teleop and autonomous execution are mutually exclusive operating modes. The exact recorder host, transport, camera schema and hand interface remain subject to implementation validation. Jetson does not run learned policy inference or training.

## Roadmap
| Phase | Priority | Status | Acceptance |
|---|---|---|---|
| 1 — Hardware and teleop foundation | P0 | Partial | Verify hardware communication and state, reuse IK, retargeting, DDS, camera and watchdog |
| 2 — Real robot teleop validation | P0 | Current | Repeat supervised bottle pick/place with Quest + VRTRIX, no communication fault or abnormal motion |
| 3 — Dataset collection and validation | P0 | Next | Synchronized images, measured state and executed commands; verified schema, visualization and safe replay |
| 4 — Imitation learning and VLA training | P1 | Pending | Correct finite action semantics and held-out offline evaluation |
| 5 — Policy evaluation and deployment | P1 | Pending | Offline and simulation/action validation, safety gate, supervised hardware trials, autonomous pick/place |
| 6 — Multi-task manipulation | P2 | Deferred | Repeatable multiple objects, positions and language-conditioned tasks |
| 7 — Standalone VLM integration | Optional | Deferred | Semantic planning, task decomposition and recovery only when useful |

## Phase 2 — Immediate work
Verify G1_23 IK, DDS, Inspire IDs and feedback, VRTRIX calibration, camera continuity, watchdog and emergency stop. Start with upper-body teleop and stable supported stance, no locomotion. Use one arm if practical; choose side based on verified calibration and reach. Verify read-only first, then operator-approved bounded motion. Demonstrate successful bottle pick/place repeatedly before scaling collection.

## Phase 3 — Dataset
Record synchronized camera frames, measured arm and hand positions, actual executed arm and hand commands, timestamps, episode boundaries, task instruction and outcome. Verify units, ordering, action semantics, timing and camera configuration. Keep raw data and split by episode to prevent leakage. Reuse existing recorder/LeRobot integration before writing adapters.
- 5 episodes: recording validation.
- 30–50: initial training experiment.
- 100–200: policy development if needed.
- 300–600: generalization if justified by evaluation.
Counts are proposed, not guarantees or mandatory quotas. Use one task: Pick up the bottle and place it in the box. Verify camera placement and rate before fixing schema. Replay in simulation or bounded supervised hardware only after approval.

## Phase 4 — Training
ACT as simple baseline; GR00T N1.6 as primary VLA candidate with previously tested inference runtime. Prefer pretrained VLA fine-tuning over foundation training from scratch. Do not train all models unnecessarily. N1.7 and π0.5 compatibility on GB10 unverified. Reference bae-air-lab/G1_Dex3_PickVeggis_605ep for embodiment/config and data pipeline only after source inspection; no direct checkpoint compatibility assumed. Training requires separate approval.

## Phase 5 — Evaluation
Offline held-out evaluation → simulation/action validation → safety validation → operator-approved supervised real robot trials → autonomous pick/place. Track task/grasp/placement success, latency, smoothness, collisions, limits, safety violations and interventions. Proposed later MVP evaluation: at least 80% of 20 trials, no safety violations, no intervention in successful episodes. Not a guarantee or prerequisite for first demonstration.

## Preserve previous work
Keep G1_23 IK, XR/VRTRIX, Inspire controller, DDS, watchdog, GR00T runtime, IsaacLab/MuJoCo, actuator tests, scripts, videos and logs. Pause scripted planner and Step 3D grasp geometry; defer piston mapping. Latest reported Step 3D: no-bottle closure reached all six limits; half-speed max effort 0.6421 N·m and final master/follower errors below 0.00009 rad; three lower poses failed geometry gates, no bottle replay/lift/hold attempted. No successful scripted grasp established. Do not delete or rebuild existing environments.

## Historical evidence (retained from v2.0)
## Preserved evidence and blockers
- Old phases 0–1 PARTIAL; 2–3 PASS for bounded inference and in-sample evaluation only; old phase 4 BLOCKED at producer-to-controller mapping. New phase 1 is ready for MVP, not a retroactive PASS of all old gates.
- GB10 CUDA 13 + FlashAttention candidate passed bounded tests; dependency conflicts and reproducibility limitations remain. GR00T N1.6 piston checkpoint produced finite 1 x 30 x 30 actions; warm median 105.18 ms over four observations. No held-out generalization evidence.
- IsaacLab direct articulation runtime passed; 53 joints, 65 bodies, 41 tested axes moved as commanded. A 200 ms ramp reduced excursions above 0.001 rad from 7 to 0 over 13,500 physics steps. Camera 424 x 240 passed native preprocessing, not calibration.
- Piston replay and learned closed-loop control remain blocked: missing producer replay script or equivalent verified trace, arm signs/offsets, hand linkage, height/navigation handling and camera calibration. Do not guess mappings or silently pad/truncate actions.
- Native GR00T loader/evaluator reuse verified on bounded samples; OpenCV wrapper for unavailable TorchCodec. Keep local diagnostics and saved results.
- No verified alternative pair: Humanoid World B1 upstream requires x86-64 and gated data/model access; Unitree WBT/UnifoLM lacks verified matching Inspire IsaacLab pipeline and GB10 inference; nut-in-box paired data gated. Stop repeated searches until a concrete new lead or Phase 3 need arises.
- Preserve prior ACT/SmolVLA and Jetson reports; historical failed rollouts are not current MVP results. No successful tabletop grasp or learned rollout established yet.

## Reuse-first sources
- [Isaac-GR00T](https://github.com/NVIDIA/Isaac-GR00T), [Unitree IsaacLab](https://github.com/unitreerobotics/unitree_sim_isaaclab), [xr_teleoperate](https://github.com/unitreerobotics/xr_teleoperate), [unitree_lerobot](https://github.com/unitreerobotics/unitree_lerobot), [unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco), [LeRobot](https://github.com/huggingface/lerobot).
- Preserved [piston dataset](https://huggingface.co/datasets/birbirll/g1-inspire-piston-pick-place) and [N1.6 checkpoint](https://huggingface.co/birbirll/g1-inspire-piston-n16).
- Deferred candidates: [multi-task dataset](https://huggingface.co/datasets/MLeggiero/g1-gr00t-inspire-pick_and_place), [Unitree WBT vegetables](https://huggingface.co/datasets/unitreerobotics/G1_WBT_Inspire_Put_Vegetables_Into_Basket), [Humanoid World](https://github.com/NTUMARS/HumanoidWorld), [UnifoLM-WLA](https://github.com/unitreerobotics/unifolm-wla). See ALTERNATIVE_AUDIT.md for qualification evidence.

## Historical execution and evaluation rules (v2.0; superseded where inconsistent)
KISS, execution first, reuse before rebuild. Prefer upstream examples, native loaders, controllers and evaluators. Write only essential adapters. No unnecessary framework changes, services, refactors, environment rebuilds or repeated audits. Resolve recoverable errors independently within the current phase. Report at meaningful milestones or genuine blockers, not each dependency error.
Keep scripted, vision-based and learned results separate. Record success counts, stable placement, unintended collisions, joint limits and video; add latency and memory when relevant. First successful trial is an MVP milestone, not reliability evidence. Previous proposed target of 10 trials/task and 80% success remains a proposed later evaluation target, not a prerequisite for the first demonstration.
Use finite commands, verified units/limits, bounded motion and stale-input checks. No real robot communication/control during simulation. Use pretrained first; training/fine-tuning and real deployment require separate approval. Preserve shared environments, raw data, revisions and existing artifacts. Maintain README.md, progress.md and HANDOFF.md with concise evidence and reproducible commands.


## Active execution rules
Jetson is reserved for teleoperation only; historical edge deployment proposals are superseded. GB10 handles learned-policy inference and training.
KISS, reuse before rebuild, execution first. No unnecessary frameworks, repeated audits or broad dataset searches. Keep scripted and learned results separate. Preserve reproducible commands and artifacts; maintain README.md, progress.md and HANDOFF.md. No guessed action mappings. No real robot control during simulation. Training and real robot motion/deployment require separate operator approval; this roadmap is not authorization to execute them.

## Codex implementation work order (2026-12-25)
Prepare the complete teleop-to-training-to-inference pipeline now, without waiting for real demonstrations. Implementation readiness is distinct from hardware validation or training completion.
1. Read this plan and existing README/progress/HANDOFF, inspect current branches and working trees. Preserve local changes and paused simulation evidence.
2. Audit existing recorder, conversion, training and inference code in panuza1/xr_teleoperate, panuza1/vrtrix_rh56, official Unitree xr_teleoperate/unitree_lerobot/dfx_inspire_service, Hugging Face LeRobot and NVIDIA Isaac-GR00T. Inspect bae-air-lab/G1_Dex3_PickVeggis_605ep as a reference if accessible. Verify licenses, APIs, versions and embodiment compatibility; reuse native implementations, only add missing adapters. Do not assume all repositories or interfaces are available.
3. Prepare Jetson teleop-only runtime with Quest controller and VRTRIX, G1_23 + RH56 DFX. Preserve existing safety controls. Verify recording can capture synchronized camera, measured state and executed actions with episode start/stop, outcome and timestamps. Choose recording host based on actual existing recorder and measured resource limits; store datasets on GB10. Do not add model inference to Jetson.
4. Implement or reuse LeRobot export and validation; document exact joint order, units, timestamps, camera schema and hand actuator mapping. Test with clearly labeled fixture data, never mix synthetic fixtures into real demonstrations. Validate episode boundaries, missing frames, finite values, and episode-level splits.
5. Prepare native ACT baseline and GR00T N1.6 fine-tuning configs on GB10 with custom embodiment where required. Verify loader and model compatibility using bounded dry runs that do not update weights. N1.7/pi0.5 only if needed. No training without separate approval and validated real dataset.
6. Prepare GB10 policy inference, action mapping and bounded safety integration using existing interfaces; offline/simulation tests only until supervised hardware motion explicitly approved. No locomotion or standalone VLM in MVP.
7. Deliver runnable commands for teleop, record, validate/export, train, evaluate and infer; concise README/progress/HANDOFF, dependency versions, test evidence, and explicit blockers. Use one small end-to-end fixture smoke test where possible. Do not claim real data collection, training or deployment success without evidence.
Current phase remains Phase 2 for real hardware validation; software preparation for later phases may proceed in parallel. No destructive changes, unnecessary framework, new UI, or broad research.

## Plan lock
v3.0 supersedes v2.0 following user approval of the teleop-first direction and optional VLM on 2026-12-25. Previous plan preserved in Git history (blob 5b130d47eb80e88bd94617fc8aa8e1ae4782d9ad). Current priority: Phase 2 real robot teleop validation. No schedule or training budget assumed.

## Verified teleoperation & software baseline (2026-12-25)
- **Primary teleoperation branch:** `panuza1/xr_teleoperate` `feat/unified-teleop` (`9f1fcef`) on both GB10 and Jetson (includes ported opt-in `--quest-timeout` / `G1_23_ArmController(watchdog_timeout=...)`; prior GB10 `main@681de6f` edits preserved on local branch `backup/gb10-main-681de6f@65e1b69` and `archive/gb10-xr_teleoperate-main-681de6f.patch`).
- **Jetson Pinocchio/CasADi compatibility:** Resolved via `PYTHONNOUSERSITE=1` (prevents `~/.local` `pinocchio 4.1.0` from shadowing Conda `tv`'s `pinocchio 3.1.0` + `casadi 3.6.7`, with zero installs and `950M` free disk preserved).
- **GB10 autonomous inference entry point:** `tools/learning/infer.py` (`RobotControllerBridge` connected to frozen `G1_23_ArmController` + `Inspire_Controller_DFX`, reusing `G1_23_ARM_POSITION_LIMITS`, `kp`/`kd`/`mode`, velocity clipping, `watchdog_timeout`, `arm_stop_event` DFX interlock, and `hold_current_position()` safe stop; validated via mocks and loopback CycloneDDS; real hardware execution remains disabled via `REAL_AUTONOMOUS_EXECUTION_ENABLED = False` until hardware validation and explicit operator approval).
