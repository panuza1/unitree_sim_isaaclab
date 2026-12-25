<div align="center">
  <h1 align="center"> unitree_sim_isaaclab </h1>
  <h3 align="center"> Unitree Robotics </h3>
  <p align="center">
    <a> English </a> | <a href="README_zh-CN.md">中文</a> 
  </p>
  <a href="https://discord.gg/ZwcVwxv5rq" target="_blank"><img src="https://img.shields.io/badge/-Discord-5865F2?style=flat&logo=Discord&logoColor=white" alt="Unitree LOGO"></a>
</div>

## G1_23 teleoperation and learning (Master Plan v3.0)

Active roadmap: [MASTER_PLAN.md](MASTER_PLAN.md) (synced from `panuza1/obsidian@8131b24`). Jetson AGX Orin is **teleoperation-only** (`~950M` free on `/`); **GB10** (`2.8 TiB` free) handles storage, dataset conversion, training, simulation, and policy inference. No locomotion; standalone VLM remains optional. Hardware motion and model training both require explicit operator approval.

```mermaid
flowchart TB
    subgraph INPUT["Human demonstration"]
        Q["Meta Quest 3 controllers"]
        W["Windows notebook / VRTRIX gloves"]
    end
    subgraph J["Jetson AGX Orin — teleop only"]
        IK["G1_23 Arm IK (Pinocchio/CasADi)"]
        HR["VRTRIX / Inspire DFX input"]
        T["Teleop command + safety guards"]
        IK --> T
        HR --> T
    end
    subgraph R["Real robot"]
        G["Unitree G1_23 + Inspire RH56 DFX"]
        S["Head camera + rt/lowstate + rt/inspire/state"]
        G --> S
    end
    Q --> IK
    W --> HR
    T -->|"DDS rt/arm_sdk & rt/inspire/cmd"| G
    S -->|"Feedback"| T
    T -->|"Published targets + timestamps"| REC
    S -->|"ZMQ JPEG + measured state"| REC
    REC["GB10 read-only recorder (tools.learning.record)"]
    subgraph B["GB10 — storage, training and inference"]
        D["Raw episodes (episode_*/data.json + JPEG)"]
        V["LeRobot export + validation (22-ch)"]
        L["Disjoint episode splits (train/val/test)"]
        A["ACT baseline"]
        N["GR00T N1.6 fine-tuning"]
        C["Trained checkpoint"]
        E["Offline eval + PhysX replay"]
        P["Policy inference"]
        SAFE["ActionGate (limits + 0.25 s watchdog)"]
        D --> V --> L
        L --> A --> C
        L --> N --> C
        C --> E --> P --> SAFE
        OPT["Standalone VLM — optional"] -.-> P
    end
    REC --> D
    S -->|"Live observations (deployment)"| P
    U["Task instruction"] --> P
    SAFE -->|"Approved autonomous execution only"| G
```

### Software preparation status

| Stage | Status | Evidence |
|---|---|---|
| Teleop baseline (`feat/unified-teleop@9f1fcef`) | PASS (Jetson + GB10) | `results/learning/unified-teleop-jetson-tests.log` (32/32 tests, `0.447 s`, `G1_23_ArmIK` `pinocchio=3.1.0` via `PYTHONNOUSERSITE=1`), `results/learning/unified-teleop-gb10-tests.log` (32/32 tests, `1.529 s`), `tools.learning.smoke` (4/4) |
| Loopback DDS + ZMQ camera recording | PASS | `results/learning/loopback.log` (5 episodes, 225 frames, 30 Hz, 16.42 s, max receipt skew 33.88 ms) |
| LeRobot v3 export & replay validation | PASS | `results/learning/loopback-validate.log` (3/1/1 train/val/test splits, all 225 frames decoded & verified) |
| ACT loader, forward, save/reload & CLI eval | PASS (fixture) | `results/learning/loopback-act.log`, `results/learning/prep-verify/summary.json` (`reload_max_abs_diff=0.0`), `results/learning/prep-verify-act-reload.log` (warm `3.64–4.18 ms`) |
| GR00T N1.6 loader, frozen smoke & batch forward | PASS (fixture) | `results/learning/loopback-gr00t-inference.log`, `results/learning/loopback-gr00t-batch.log` (loss `1.305`, warm `~100 ms`) |
| Autonomous inference (`tools.learning.infer` + `RobotControllerBridge`) | PASS (mock + loopback DDS + dry-run; live HW disabled) | `tools/learning/test_infer_integration.py` (4/4 mock controller tests, `0.093 s`), `PHASE5_LOOPBACK_DDS_PASS` (`arm_cmds=67`, `hand_cmds=1`, `hold_confirmed=True`), `results/learning/infer-act-dryrun.log` (`3.87–4.80 ms`), `results/learning/infer-gr00t-dryrun.log` (`103.92–107.10 ms`); `REAL_AUTONOMOUS_EXECUTION_ENABLED=False` |
| Closed-loop ActionGate + 34-joint DFX mapping | PASS (fixture) | `results/learning/prep-verify/summary.json` (8 steps, 34 joints, 6/6 fault injections rejected, watchdog latch verified) |
| Training CLI & fixture rejection | PASS | `TrainPipelineConfig` parsed via `@parser.wrap()`; `results/learning/fixture-train-rejection.log` |
| G1_23 + DFX PhysX replay | PASS (fixture) | `results/learning/loopback-sim.log` (2,000 ticks, arm err `0.00737 rad`, finger err `0.01689 rad`, overshoot `0.000277 rad`) |

### Commands (no hardcoded interface or IP)

Set environment variables for your bench before running live commands:

```bash
export ROBOT_IFACE="<robot-dds-iface>"     # e.g. Jetson interface carrying G1 DDS
export CAPTURE_IFACE="<capture-dds-iface>" # GB10 interface seeing robot DDS
export CAMERA_IP="<teleimager-host-ip>"    # Host running TeleImager image server
export GLOVE_PORT="<vrtrix-udp-port>"      # Jetson feat/unified-teleop VRTRIX UDP port
```

- **Teleoperation on Jetson (`feat/unified-teleop@9f1fcef`, `PYTHONNOUSERSITE=1` avoids `~/.local` `pinocchio 4.1.0` shadowing; requires operator approval):**
  ```bash
  # Pass --authorize-hardware-movement --confirm-hardware-mode G1_23 --enable-real-glove only after onsite approval
  PYTHONNOUSERSITE=1 "$HOME/anaconda3/envs/tv/bin/python" \
    "$HOME/Documents/jeng/xr_teleoperate/teleop/teleop_hand_and_arm.py" \
    --arm G1_23 --input-mode controller --ee inspire_dfx --glove-port "$GLOVE_PORT" \
    --locomotion-input none --quest-timeout 0.25 \
    --network-interface "$ROBOT_IFACE" --img-server-ip "$CAMERA_IP"
  ```
- **Teleoperation alternative (GB10 `681de6f` + W4 SSH preview launcher):** see [doc/G1_LEARNING.md](doc/G1_LEARNING.md).
- **Record on GB10 (read-only subscriber; keys `s` start, `e` success, `f` failure, `q` quit):**
  ```bash
  bash tools/learning/xr-python.sh -m tools.learning.record \
    --interface "$CAPTURE_IFACE" --camera "$CAMERA_IP" --arm-topic rt/arm_sdk \
    --output "$RAW" --fps 30 --task 'Pick up the bottle and place it in the box.'
  ```
- **Export, validate, convert for GR00T N1.6:**
  ```bash
  bash tools/learning/python.sh -m tools.learning.data export "$RAW" "$DATA"
  bash tools/learning/python.sh -m tools.learning.data validate "$RAW" "$DATA"
  LEARNING_LEROBOT_SRC=runtime/learning-sources/lerobot-v040/src \
    bash tools/learning/python.sh -m tools.learning.convert_gr00t "$DATA" "$GR_DATA"
  bash tools/learning/gr00t.sh -m tools.learning.gr00t "$GR_DATA" --split train --loader-smoke
  ```
- **Train (requires validated real demonstrations + separate explicit approval):**
  ```bash
  bash tools/learning/python.sh -m tools.learning.train act "$DATA" "$ACT_OUT" --steps "$STEPS" --approved
  bash tools/learning/gr00t.sh -m tools.learning.train gr00t "$GR_DATA" "$GR_OUT" \
    --base-model runtime/learning-gr00t-base --steps "$STEPS" --approved
  ```
- **Offline checkpoint evaluation / inference (GB10):**
  ```bash
  bash tools/learning/python.sh -m tools.learning.act "$DATA" --split test --checkpoint "$ACT_CHECKPOINT" --frames 32
  bash tools/learning/gr00t.sh -m tools.learning.gr00t "$GR_DATA" --split test --checkpoint "$GR_CHECKPOINT" --frames 32
  ```
- **Guarded autonomous inference entry point (GB10; connected to frozen `G1_23_ArmController` + `Inspire_Controller_DFX` via `RobotControllerBridge`; real hardware execution remains disabled via `REAL_AUTONOMOUS_EXECUTION_ENABLED=False` until hardware validation and operator approval):**
  ```bash
  # Offline dataset dry-run (ACT / GR00T N1.6)
  bash tools/learning/python.sh -m tools.learning.infer --policy act --checkpoint "$ACT_CHECKPOINT" --dataset "$DATA" --split test --max-steps 8
  bash tools/learning/gr00t.sh -m tools.learning.infer --policy gr00t --checkpoint "$GR_CHECKPOINT" --dataset "$GR_DATA" --split test --task 'Pick up the bottle and place it in the box.' --max-steps 8
  # Phase 5 mock controller integration tests (G1_23_ArmController + Inspire_Controller_DFX)
  bash tools/learning/xr-python.sh -m unittest tools.learning.test_infer_integration -v
  # Live read-only dry-run on GB10 (GR00T runtime has cyclonedds + unitree_sdk2py)
  bash tools/learning/gr00t.sh -m tools.learning.infer --policy gr00t --checkpoint "$GR_CHECKPOINT" --interface "$CAPTURE_IFACE" --camera "$CAMERA_IP" --task 'Pick up the bottle and place it in the box.'
  ```
- **Fixture closed-loop safety & checkpoint reload check (no training, no hardware):**
  ```bash
  bash tools/learning/python.sh -m tools.learning.verify_closed_loop \
    results/learning/loopback-lerobot results/learning/new-prep-verify --steps 8
  bash tools/learning/sim.sh results/learning/loopback-actions.json results/learning/new-sim.jsonl
  ```

See [doc/G1_LEARNING.md](doc/G1_LEARNING.md) for pinned source revisions, overlay setup, and Windows W4 calibration details.

## Post-OTA status — 2026-12-24

## G1_23 + Inspire RH56 DFX manipulation status — 2026-12-24

G1_23 is the primary simulated embodiment; G1_29 + Inspire remains the reference and fallback. The generated G1_23 + DFX composite under `assets/robots/g1-23-inspire-dfx/independent-drives/` passed the accepted articulation, hand-cycle, follower and contact checks. P2.05 passed five no-contact Cartesian targets per arm with the 20 mm threshold and gravity enabled using Pinocchio RNEA feedforward. P3.01 passed three seeded tabletop pregrasp trials.

P3.02 is blocked before grasp closure. The measured G1_23 clearance check found 3.36 mm of cylinder overlap even when doubling the precontact ramp time. The cylinder-present retry, final approach, grasp, lift and Phases 3.03 through 5 remain gated. See the [recorded runs](results/v3/P3.02/measured-trajectory/status.json).

The validated G1_23 asset, metrics, exact planner compatibility probe and current next step are tracked in [TASKS.md](TASKS.md), [progress.md](progress.md), and [HANDOFF.md](HANDOFF.md). Preserve the validated arm controller, gravity compensation, DFX drives and acceptance thresholds. No model training or real hardware control is authorized.

## Current Phase 2.1 handoff

### Consolidated workspace and current runtime

Migration sources now live under `archive/`: the complete 12 GB phase1 tree,
the separate Unitree simulation checkout (including its local USDS payload),
and relocated originals. The source copy was checksum-compared with 32,518
files and the saved model, action, evaluation, dataset and video hashes passed.
`archive/phase1` contains the organized verified copy; `archive/originals/`
contains the original directories. The duplicate originals are retained so no
source material was discarded. The working main Git repository and its
teleimager submodule are at this project root.

The tested runtime remains Isaac Sim 5.1.0.0 / IsaacLab 0.54.4 from the existing
`unt_sim` environment (Python 3.11.15, PyTorch 2.9.0+cu130,
GB10 ARM64). It is the
working fallback. Official Isaac Sim 6.1 ARM64 requirements list DGX OS 7 and
driver 580.159.03; this machine reports Ubuntu 24.04.5 and driver 580.196.07.
The driver is newer, but the OS differs from the listed DGX OS. Isaac Sim 5.1's
ARM64 page also lists DGX OS 7.2.3. No system OS/driver changes were made. See
`progress.md` for source links and compatibility details.

The teleimager submodule source is available at `teleimager/src`. `sim_main.py`
now puts it on `sys.path`, fixing the stale editable install that still pointed
at the pre-migration directory. Python imports resolve from this project.

Finite no-DDS headless entrypoint test, verified with exit code 0 for 120 steps:

```bash
cd /home/admin/Documents/jeng/humanoid-vla
LD_PRELOAD=/lib/aarch64-linux-gnu/libgomp.so.1 \
  /home/admin/miniconda3/envs/unt_sim/bin/python sim_main.py \
  --offline_steps 120 --headless --enable_cameras --device cuda \
  --task Isaac-PickPlace-Cylinder-G129-Inspire-Joint
```

The same command without `--headless` is the GUI launch form for a terminal
with a working X display; GUI was unavailable in this session (`DISPLAY` and
`WAYLAND_DISPLAY` unset), so that GUI launch was unverified. The post-OTA
simulation video was generated by the native Pink IK baseline in `results/`.
`--offline_steps`
does not start the normal DDS/image-server loop and cannot command real hardware.
The normal `sim_main.py` control path still starts DDS; do not run it on a
network shared with hardware for this simulation-only phase.

The GR00T checkout is under `archive/source-Isaac-GR00T`; its source Git state
and submodules were preserved. Re-running the preserved N1.6 offline script
with that source and migrated checkpoint passed all four sample anchors, with
warm median 109.71 ms and model output shape 1x50x128 before processor decode.
The phase3 check passed in-sample action comparison over 120 aligned frames.
This is not held-out performance or closed-loop manipulation. Results and
hashes are under `archive/phase1/phase2` and `archive/phase1/phase3`.
The N1.6 Hugging Face base-model cache is also under `archive/models/`; the
inspected XR repository snapshot with G1_29 IK is at `archive/source-xr_teleoperate`.

Reproduce the offline GR00T inference against the migrated files:

```bash
cd /home/admin/Documents/jeng/humanoid-vla
PYTHONPATH="$PWD/archive/source-Isaac-GR00T" \
NO_ALBUMENTATIONS_UPDATE=1 HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 \
PYTHONUNBUFFERED=1 LD_PRELOAD=/lib/aarch64-linux-gnu/libgomp.so.1 \
  archive/phase1/runtime/gr00t-cu130/bin/python \
  archive/phase1/phase2/offline_inference.py
```

The consolidated project directory is `/home/admin/Documents/jeng/humanoid-vla`.
The original Unitree IsaacLab repository, Git history, assets and nested
teleimager submodule were moved here intact. Shared IsaacLab and robotics
repositories remain beside it in `/home/admin/Documents/jeng`.

Launch the existing G1 29 DoF + Inspire pick/place scene from a desktop session:

```bash
cd /home/admin/Documents/jeng/humanoid-vla
conda activate /home/admin/miniconda3/envs/unt_sim
./sim_main.py --device cuda --enable_cameras --task Isaac-PickPlace-Cylinder-G129-Inspire-Joint
```

Run the headless task/mapping and Inspire gesture smoke checks:

```bash
cd /home/admin/Documents/jeng/humanoid-vla
PYTHON_BIN=/home/admin/miniconda3/envs/unt_sim/bin/python ./scripts/validate_g1_inspire_dgx.sh
```

Validation passed on 2026-12-24: GPU/driver, Python/Isaac Sim/IsaacLab imports,
G1 + Inspire and table assets, Gym task registration, runtime Inspire joint
mapping, and Inspire gesture smoke test. This does not establish Cartesian IK
tracking, physical grasp, stable lift, release, or repeatability. The headless
runtime emitted warnings for absent display, Torch CUDA capability 12.1, and
shared-memory cleanup; the validator nevertheless exited successfully. A
separate post-OTA Pink IK simulation/video repeat is documented above and in
`progress.md`; it failed the stable grasp/lift gate.

See [progress.md](progress.md) and [HANDOFF.md](HANDOFF.md) for evidence and
remaining Phase 2.1 work. The execution plan is the pinned Master Plan v2.0
(commit `9bfeef1b4a55e54384dbc3cc98a32247baef0309`).

The hand test supports individual `--gesture open` and `--gesture close` runs.
Open-only exited successfully with the measured-motion check. The close-only
run is inconclusive. The current task still has no Cartesian IK action
configured; independent left/right reach and repeatability are unverified. The
post-OTA native Pink IK trial did not pass physical grasp/lift, so Phase 2.1 is
not PASS.

`sim_main.py` now resolves the moved `teleimager` submodule directly from
`teleimager/src`, even though the environment’s editable-install metadata still
points to the former project directory. Verify the entrypoint import/options with:

```bash
cd /home/admin/Documents/jeng/humanoid-vla
LD_PRELOAD=/lib/aarch64-linux-gnu/libgomp.so.1 \
  /home/admin/miniconda3/envs/unt_sim/bin/python sim_main.py --help
```

## Important Notes First
- Please use the [officially recommended](https://isaac-sim.github.io/IsaacLab/main/source/setup/installation/index.html) hardware resources for deployment
- The simulator may take some time to load resources during its first startup, and the waiting time depends on hardware performance and network environment
- After the simulator starts running, it will send/receive the same DDS topics as the real robot (Please note to distinguish between the simulator and real robot if there is a real robot running on the same network). For specific DDS usage, please refer to[G1 Control](https://github.com/unitreerobotics/unitree_sdk2_python/tree/master/example/g1) and [Dex3 Dexterous Hand Control](https://github.com/unitreerobotics/unitree_sdk2/blob/main/example/g1/dex3/g1_dex3_example.cpp)
- The weight files provided in this project are only for simulation environment testing
- Currently, our project has only been tested on RTX 3080, RTX 3090, and RTX 4090 GPUs. For the RTX 50 series GPUs, please use Isaac Sim version 5.0.0
- After the virtual scene starts up, please click PerspectiveCamera -> Cameras -> PerspectiveCamera to view the main view scene. The operation steps are shown below:
<table align="center">
    <tr>
    <td align="center">
        <img src="./img/mainview.png" width="300" alt="G1-gripper-cylinder"/>
      <br/>
      <code>Main View Finding Steps</code>
    </td>
    </tr>
</table>

## 1、 📖 Introduction

This project is built on **Isaac Lab** to simulate **Unitree robots** in various tasks, facilitating data collection, playback, generation, and model validation. It can be used in conjunction with the [xr_teleoperate](https://github.com/unitreerobotics/xr_teleoperate) repository for dataset collection. The project adopts the same DDS communication protocol as the real robot to enhance code generality and ease of use.

Currently, the project employs Unitree G1/H1-2 robots equipped with different actuators, and provides simulation scenarios for multiple tasks. The task names and corresponding illustrations are summarized in the table below. Tasks that include `Wholebody` in their names enable mobile operations.

<table align="center">
  <tr>
    <th>G1-29dof-gripper</th>
    <th>G1-29dof-dex3</th>
    <th>G1-29dof-inspire</th>
    <th>H1-2-inspire</th>
  </tr>
  <tr>
    <td align="center">
      <img src="./img/pickplace_clinder_g129_dex1.png" width="300" alt="G1-gripper-cylinder"/>
      <br/>
      <code>Isaac-PickPlace-Cylinder-G129-Dex1-Joint</code>
    </td>
    <td align="center">
      <img src="./img/pickplace_clinder_g129_dex3.png" width="300" alt="G1-dex3-cylinder"/>
      <br/>
      <code>Isaac-PickPlace-Cylinder-G129-Dex3-Joint</code>
    </td>
    <td align="center">
      <img src="./img/Isaac-PickPlace-Cylinder-G129-Inspire-Joint.png" width="300" alt="G1-dex3-cylinder"/>
      <br/>
      <code>Isaac-PickPlace-Cylinder-G129-Inspire-Joint</code>
    </td>
    <td align="center">
      <img src="./img/Isaac-PickPlace-Cylinder-H12-27dof-Inspire-Joint.png" width="300" alt="G1-gripper-redblock"/>
      <br/>
      <code>Isaac-PickPlace-Cylinder-H12-27dof-Inspire-Joint</code>
    </td>
  </tr>
  <tr>
    <td align="center">
      <img src="./img/pickplace_redblock_g129_dex1.png" width="300" alt="G1-gripper-redblock"/>
      <br/>
      <code>Isaac-PickPlace-RedBlock-G129-Dex1-Joint</code>
    </td>
    <td align="center">
      <img src="./img/pickplace_redblock_g129_dex3.png" width="300" alt="G1-dex3-redblock"/>
      <br/>
      <code>Isaac-PickPlace-RedBlock-G129-Dex3-Joint</code>
    </td>
    <td align="center">
      <img src="./img/Isaac-PickPlace-RedBlock-G129-Inspire-Joint.png" width="300" alt="G1-dex3-redblock"/>
      <br/>
      <code>Isaac-PickPlace-RedBlock-G129-Inspire-Joint</code>
    </td>
    <td align="center">
      <img src="./img/Isaac-PickPlace-RedBlock-H12-27dof-Inspire-Joint.png" width="300" alt="G1-dex3-redblock"/>
      <br/>
      <code>Isaac-PickPlace-RedBlock-H12-27dof-Inspire-Joint</code>
    </td>
  </tr>
  <tr>
    <td align="center">
      <img src="./img/stack_rgyblock_g129_dex1.png" width="300" alt="G1-gripper-redblock"/>
      <br/>
      <code>Isaac-Stack-RgyBlock-G129-Dex1-Joint</code>
    </td>
    <td align="center">
      <img src="./img/stack_rgyblock_g129_dex3.png" width="300" alt="G1-dex3-redblock"/>
      <br/>
      <code>Isaac-Stack-RgyBlock-G129-Dex3-Joint</code>
    </td>
    <td align="center">
      <img src="./img/Isaac-Stack-RgyBlock-G129-Inspire-Joint.png" width="300" alt="G1-dex3-redblock"/>
      <br/>
      <code>Isaac-Stack-RgyBlock-G129-Inspire-Joint</code>
    </td>
    <td align="center">
      <img src="./img/Isaac-Stack-RgyBlock-H12-27dof-Inspire-Joint.png" width="300" alt="G1-dex3-redblock"/>
      <br/>
      <code> Isaac-Stack-RgyBlock-H12-27dof-Inspire-Joint</code>
    </td>
  </tr>
    <tr>
    <td align="center">
      <img src="./img/Isaac-Move-Cylinder-G129-Dex1-Wholebody.png" width="300" alt="G1-gripper-redblock"/>
      <br/>
      <code>Isaac-Move-Cylinder-G129-Dex1-Wholebody</code>
    </td>
    <td align="center">
      <img src="./img/Isaac-Move-Cylinder-G129-Dex3-Wholebody.png" width="300" alt="G1-dex3-redblock"/>
      <br/>
      <code>Isaac-Move-Cylinder-G129-Dex3-Wholebody</code>
    </td>
    <td align="center">
      <img src="./img/Isaac-Move-Cylinder-G129-Inspire-Wholebody.png" width="300" alt="G1-dex3-redblock"/>
      <br/>
      <code>Isaac-Move-Cylinder-G129-Inspire-Wholebody</code>
    </td>
  </tr>
</table>

## 2、⚙️ Environment Setup and Running

This project requires Isaac Sim 4.5.0/Isaac Sim 5.x.0 and Isaac Lab. You can refer to the [official installation guide](https://isaac-sim.github.io/IsaacLab/main/source/setup/installation/pip_installation.html)  or follow the steps below. The installation methods for Ubuntu 20.04 and Ubuntu 22.04 (and later versions) are different. Please choose the installation method based on your system version and GPU resources.

### 2.1 Isaac Sim 4.5.0 Environment Installation

The environment can be installed using one of the following two methods:
- Use the `auto_setup_env.sh` script for automatic installation.

```
chmod +x auto_setup_env.sh
bash auto_setup_env.sh 4.5 unitree_sim_env
```
- Follow the documentation below for installation.

Please refer to the <a href="doc/isaacsim4.5_install.md">Isaac Sim 4.5.0 Environment Installation Steps</a> for the setup.

### 2.2 Isaac Sim 5.0.0/5.1.0 Environment Installation

The environment can be installed using one of the following two methods:
- Use the `auto_setup_env.sh` script for automatic installation.

```
chmod +x auto_setup_env.sh
bash auto_setup_env.sh 5.0 unitree_sim_env 
or 
bash auto_setup_env.sh 5.1 unitree_sim_env
```
- Follow the documentation below for installation.

Please refer to the <a href="doc/isaacsim5.0_install.md">Isaac Sim 5.0.0 Environment Installation Steps</a>， <a href="doc/isaacsim5.1_install.md">Isaac Sim 5.1.0 Environment Installation Steps</a> for the setup.

**Recommended:** Use the `auto_setup_env.sh` script to automatically install the environment and download the required assets.

### 2.3 Build the Docker Environment (Using Ubuntu 22.04 / IsaacSim 5.1)

#### 2.3.1 Build the Docker environment
```shell
sudo docker pull nvidia/cuda:12.2.0-runtime-ubuntu22.04
cd unitree_sim_isaaclab
sudo docker build \
  --build-arg http_proxy=http://127.0.0.1:7890 \
  --build-arg https_proxy=http://127.0.0.1:7890 \
  -t unitree-sim:latest -f Dockerfile .

# If you need to use a proxy, please fill in
# --build-arg http_proxy=http://127.0.0.1:7890 --build-arg https_proxy=http://127.0.0.1:7890
```

#### 2.3.2 Enter the Docker environment

```shell
xhost +local:docker

sudo docker run --gpus all -it --rm   --network host   -e NVIDIA_VISIBLE_DEVICES=all   -e NVIDIA_DRIVER_CAPABILITIES=compute,utility,video,graphics,display   -e LD_LIBRARY_PATH=/usr/local/nvidia/lib:/usr/local/nvidia/lib64:$LD_LIBRARY_PATH   -e DISPLAY=$DISPLAY   -e VK_ICD_FILENAMES=/etc/vulkan/icd.d/nvidia_icd.json   -v /etc/vulkan/icd.d:/etc/vulkan/icd.d:ro   -v /usr/share/vulkan/icd.d:/usr/share/vulkan/icd.d:ro   -v /tmp/.X11-unix:/tmp/.X11-unix:rw   -v /home/unitree/newDisk/unitree_sim_isaaclab_usds:/home/code/isaacsim_assets   unitree-sim /bin/bash

# The option `-v /home/unitree/newDisk/unitree_sim_isaaclab_usds:/home/code/isaacsim_assets` maps the `unitree_sim_isaaclab_usds` directory on the host machine to `isaacsim_assets` inside the Docker container, making it convenient to share data between the host and the container. Please modify it according to your own setup.
```

### 2.4 Run Program

#### 2.4.1 Asset Download

Use the following command to download the required asset files

```
sudo apt update

sudo apt install git-lfs

. fetch_assets.sh
```

#### 2.4.2 Teleoperation

```
python sim_main.py --device cpu  --enable_cameras  --task  Isaac-PickPlace-Cylinder-G129-Dex1-Joint    --enable_dex1_dds --robot_type g129
```

- `--task`: Task name, corresponding to the task names in the table above
- `--enable_dex1_dds/--enable_dex3_dds`: Represent enabling DDS for two-finger gripper/three-finger dexterous hand respectively  
- `--robot_type`: Robot type, currently has 29-DOF unitree g1 (g129),27-DoF H1-2
- `--no_render`: Run without launching the Sim window and enable the WebRTC video stream. If running in a Docker environment, please add this parameter. You can use the Isaac Sim WebRTC Streaming Client to view the video feed.
.

**Note 1:** If you need to control robot movement, please refer to `send_commands_8bit.py` or `send_commands_keyboard.py` to publish control commands, or you can use them directly. Please note that only tasks marked with `Wholebody` are mobile tasks and can control the robot's movement.

**Note 2:** The Isaac Sim WebRTC Streaming Client is a tool provided by NVIDIA Isaac Sim for viewing the Sim window remotely. For installation and usage details, please refer to the 
[official documentation](https://docs.isaacsim.omniverse.nvidia.com/6.0.0/installation/manual_livestream_clients.html)

#### 2.4.3 Data Replay

```
python sim_main.py --device cpu  --enable_cameras  --task Isaac-Stack-RgyBlock-G129-Dex1-Joint     --enable_dex1_dds --robot_type g129 --replay  --file_path "/home/unitree/Code/xr_teleoperate/teleop/utils/data" 
```
- `--replay:` Specifies whether to perform data replay.

- `--file_path:` Directory where the dataset is stored (please update this to your own dataset path).


**Note:** The dataset format used here is consistent with the one recorded via teleoperation in [xr_teleoperate](https://github.com/unitreerobotics/xr_teleoperate) .

**Note:** For task-discrete rewards, you can use the `get_step_reward_value` function to retrieve them.


#### 2.4.4 Data Generation
During data replay, by modifying lighting conditions and camera parameters and re-capturing image data, more diverse visual features can be generated for data augmentation, thereby improving the model’s generalization ability.
```
python sim_main.py --device cpu  --enable_cameras  --task Isaac-Stack-RgyBlock-G129-Dex1-Joint     --enable_dex1_dds --robot_type g129 --replay  --file_path "/home/unitree/Code/xr_teleoperate/teleop/utils/data" --generate_data --generate_data_dir "./data2"
```

- `--generate_data:` Enables generation of new data.

- `--generate_data_dir:` Directory to store the newly generated data.

- `--rerun_log:` Enables logging during data generation.

- `--modify_light:` Enables modification of lighting conditions (you need to adjust the update_light function in main accordingly).

- `--modify_camera:` Enables modification of camera parameters (you need to adjust the batch_augment_cameras_by_name function in main accordingly).

**Note:**
If you wish to modify lighting or camera parameters, please tune and test the parameters carefully before performing large-scale data generation.


**Note:** If you are using the simulation together with `xr_teleoperate` for data collection, you need to modify the IP address of the `image_server` in `xr_teleoperate` to match the IP address where the simulation is running.


## 3、Task Scene Construction

### 3.1 Code Structure

```
unitree_sim_isaaclab/
│
├── action_provider                   [Action providers, provides interfaces for reading file actions, receiving DDS actions, policy-generated actions, etc. Currently mainly uses DDS-based action acquisition]
│
├── dds                               [DDS communication module, implements DDS communication for g1, gripper, and three-finger dexterous hand]
│
├── image_server                      [Image publishing service, uses ZMQ for image publishing]
│
├── layeredcontrol                    [Low-level control module, gets actions and sets them in virtual environment]
│
├── robots                            [Basic robot configurations]
│
├── tasks                             [Task-related files]
│   ├── common_config
│   │     ├── camera_configs.py       [Camera placement related configurations]
│   │     ├── robot_configs.py        [Robot setup related configurations]
│   │
│   ├── common_event
│   │      ├── event_manager.py       [Event registration management]  
│   │
│   ├── common_observations
│   │      ├── camera_state.py        [Camera data acquisition]  
│   │      ├── dex3_state.py          [Three-finger dexterous hand data acquisition]
│   │      ├── g1_29dof_state.py      [Robot state data acquisition]
│   │      ├── gripper_state.py       [Gripper data acquisition]
│   │
│   ├── common_scene                
│   │      ├── base_scene_pickplace_cylindercfg.py         [Common scene for cylinder grasping task]  
│   │      ├── base_scene_pickplace_redblock.py            [Common scene for red block grasping task] 
│   │
│   ├── common_termination                                 [Judgment of whether objects in different tasks exceed specified working range]
│   │      ├── base_termination_pick_place_cylinder         
│   │      ├── base_termination_pick_place_redblock 
│   │
│   ├── g1_tasks                                            [All g1-related tasks]
│   │      ├── pick_place_cylinder_g1_29dof_dex1            [Cylinder grasping task]
│   │      │     ├── mdp                                      
│   │      │     │     ├── observations.py                  [Observation data]
│   │      │     │     ├── terminations.py                  [Termination judgment conditions]
│   │      │     ├── __init__.py                            [Task name registration]  
│   │      │     ├── pickplace_cylinder_g1_29dof_dex1_joint_env_cfg.py           [Task-specific scene import and related class initialization]
│   │      ├── ...
│   │      ├── __init__.py                                  [Display all task names existing in g1]
│   ├── utils                                               [Utility functions]
├── tools                                                   [USD conversion and modification related tools]
├── usd                                                     [USD model files]
├── sim_main.py                                             [Main function] 
├── reset_pose_test.py                                      [Test function for object position reset] 
```

### 3.2 Task Scene Construction Steps
If using existing robot configurations (G1-29dof-gripper, G1-29dof-dex3) to build new task scenes, just follow the steps below:

#### 3.2.1、Build Common Parts of Task Scene (i.e., scenes other than the robot)
According to existing task configurations, add new task common scene configurations in the common_scene directory. You can refer to existing task common configuration files.
#### 3.2.2 Termination or Object Reset Condition Judgment
Add termination or object reset judgment conditions according to your scene needs in the common_termination directory
#### 3.2.3 Add and Register Tasks
Add new task directories in the g1_tasks directory and modify related files following existing tasks. Taking the pick_place_cylinder_g1_29dof_dex1 task as an example:

- observations.py: Add corresponding observation functions, just import the corresponding files as needed
 ```

# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0  
from tasks.common_observations.g1_29dof_state import get_robot_boy_joint_states
from tasks.common_observations.gripper_state import get_robot_gipper_joint_states
from tasks.common_observations.camera_state import get_camera_image

# ensure functions can be accessed by external modules
__all__ = [
    "get_robot_boy_joint_states",
    "get_robot_gipper_joint_states", 
    "get_camera_image"
]

 ```
- terminations.py: Add corresponding condition judgment functions, import corresponding files from common_termination
 ```
 from tasks.common_termination.base_termination_pick_place_cylinder import reset_object_estimate
__all__ = [
"reset_object_estimate"
]
 ```

- pick_place_cylinder_g1_29dof_dex1/```__init__.py ```

Add ```__init__.py``` in the new task directory and add task name, as shown in the ```__init__.py``` under pick_place_cylinder_g1_29dof_dex1:

```
# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0  

import gymnasium as gym

from . import pickplace_cylinder_g1_29dof_dex1_joint_env_cfg


gym.register(
    id="Isaac-PickPlace-Cylinder-G129-Dex1-Joint",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    kwargs={
        "env_cfg_entry_point": pickplace_cylinder_g1_29dof_dex1_joint_env_cfg.PickPlaceG129DEX1BaseFixEnvCfg,
    },
    disable_env_checker=True,
)


```
- Write the environment configuration file corresponding to the task, such as pickplace_cylinder_g1_29dof_dex1_joint_env_cfg.py

Import common scenes, set robot positions, and add camera configurations

- Modify g1_tasks/```__init__.py```

Add the new task configuration class to the ```__init__.py``` file in the g1_tasks directory as follows:

```

# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0  
"""Unitree G1 robot task module
contains various task implementations for the G1 robot, such as pick and place, motion control, etc.
"""

# use relative import
from . import pick_place_cylinder_g1_29dof_dex3
from . import pick_place_cylinder_g1_29dof_dex1
from . import pick_place_redblock_g1_29dof_dex1
from . import pick_place_redblock_g1_29dof_dex3
# export all modules
__all__ = ["pick_place_cylinder_g1_29dof_dex3", "pick_place_cylinder_g1_29dof_dex1", "pick_place_redblock_g1_29dof_dex1", "pick_place_redblock_g1_29dof_dex3"]

```
### 📋 TODO List

- ⬜ Continue adding new task scenes
- ⬜ Continue code optimization 

## 🙏 Acknowledgement

This code builds upon following open-source code-bases. Please visit the URLs to see the respective LICENSES:

1. https://github.com/isaac-sim/IsaacLab
2. https://github.com/isaac-sim/IsaacSim
3. https://github.com/zeromq/pyzmq
4. https://github.com/unitreerobotics/unitree_sdk2_python
