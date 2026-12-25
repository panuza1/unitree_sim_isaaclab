# G1_23 learning pipeline on GB10

The active roadmap is the [teleoperation-first Master Plan v3.0 at commit 7db3892](https://github.com/panuza1/obsidian/blob/7db3892/work-fibo/Humanoid%20VLM%20VLA%20Master%20Plan.md). The scripted grasp work remains a separate experiment. Commands below start in the `humanoid-vla` project root unless stated otherwise.

## Software and source compatibility

| Source | Inspected revision and reuse |
|---|---|
| [XR fork](https://github.com/panuza1/xr_teleoperate/commit/f604be1fb1f679d757377b85b7fea3e96f75b91b) | Jetson and GB10 use `feat/unified-teleop` at `f604be1fb1f679d757377b85b7fea3e96f75b91b`. It supplies G1_23 IK and arm control, VRTRIX UDP and Inspire DFX, TeleImager, and EpisodeWriter. |
| [VRTRIX fork](https://github.com/panuza1/vrtrix_rh56) | Inspected the connected repository's W4 entry, controller and RH56 axis enum. Windows x64 vendor SDK/DLL and measured calibration are required. The connector returned no root LICENSE. Reuse your checkout without redistributing its code or vendor libraries. |
| [Unitree XR](https://github.com/unitreerobotics/xr_teleoperate/tree/7e5026e4732cf166bcd1210d7958a75575d5fc95) | Apache 2.0. Source reference for Quest and DDS. Existing fork has the locally validated G1_23 path. |
| [Unitree LeRobot](https://github.com/unitreerobotics/unitree_lerobot/tree/41c2805742de879ddab2d8d6beaeaf215f876395) | Apache 2.0, Python 3.10. Checked the JSON converter and replay interfaces. Raw adapter reads equivalent named XR groups and exports with the current LeRobot writer. Application-specific checks retain timing, provenance and labels. |
| [DFX service](https://github.com/unitreerobotics/dfx_inspire_service/tree/d6c4eae9bc959990bf87c262f29f62142519e923) | BSD 3-Clause. C++ G1 service subscribes to `rt/inspire/cmd` and publishes `rt/inspire/state`. Confirm the existing Jetson binary and device IDs on the bench. No new service build was needed for fixture testing. |
| [LeRobot](https://github.com/huggingface/lerobot/tree/9f4476652dc4371618fcbe1607620e2e3b9e46a2) | Apache 2.0. Current source for writer, playback, ACT and visualization on Python 3.12. v0.4.0 source used only for the preserved N1.6 converter's legacy API. |
| [Isaac-GR00T](https://github.com/NVIDIA/Isaac-GR00T/tree/e29d8fc) | NVIDIA License in the preserved checkout. Native N1.6 loader, modality registry, fine-tuning CLI and policy. GB10 Python 3.11 and CUDA 13 runtime. OpenCV for native video reading on this ARM64 runtime. |
| [PickVeggis dataset](https://huggingface.co/datasets/bae-air-lab/G1_Dex3_PickVeggis_605ep/tree/5a565a1d680203736af6238dd44dc64b64bea4da) | CC BY 4.0. Inspected actual modality metadata. The layout is 5+5 arms and 7+7 Dex3 hands with two different camera views. Reference for dataset grouping and language annotation only. |
| [Unitree IsaacLab](https://github.com/unitreerobotics/unitree_sim_isaaclab/tree/e30c25b) | Apache 2.0 in the preserved checkout. Existing DDS Inspire normalization and G1_29 simulation served as references. This task replays through the locally validated G1_23 DFX PhysX asset and named follower mapping. |

LeRobot uses the local overlay `runtime/learning` and the existing IsaacLab CUDA Torch libraries. Recreate it with the same Python, the pinned source above, and `results/learning/overlay-versions.txt` using `uv pip install --no-deps`. The XR overlay on available Python 3.10 contains `logging-mp==0.2.5` for the fork's `getLogger` API. Existing Conda and IsaacLab package sets are kept as installed. GR00T's official processor metadata for the cached base revision `d0814e7ecb19202e7c8468b46098b0b7ef3a6d61` is under `runtime/learning-gr00t-base` with symlinks to its frozen weights.

## Host setup and baseline verification

On both hosts, check the sibling XR checkout against the full commit before using the recorder or bridge. The learning launcher resolves that checkout by default and accepts an explicit `XR_TELEOP_DIR` when needed.

```bash
git -C ../xr_teleoperate fetch origin feat/unified-teleop
git -C ../xr_teleoperate switch feat/unified-teleop
git -C ../xr_teleoperate merge --ff-only f604be1fb1f679d757377b85b7fea3e96f75b91b
test "$(git -C ../xr_teleoperate rev-parse HEAD)" = f604be1fb1f679d757377b85b7fea3e96f75b91b
git -C ../xr_teleoperate submodule status
```

Use an enrolled SSH public key and a verified host key before using the Jetson or GB10 connection helpers. Keep the private identity in the SSH client or agent and use a host alias in `~/.ssh/config` for Windows W4 preview when needed. The Jetson helpers default to `~/.ssh/id_ed25519` and accept a key path in `TELEOP_SSH_IDENTITY`. Verify key-only access with `ssh -o BatchMode=yes -o PreferredAuthentications=publickey -o StrictHostKeyChecking=yes <host-alias> true`.

The affected GB10 checks use the XR `tv` environment and local fixtures:

```bash
bash tools/learning/xr-python.sh -m unittest \
  tools.learning.smoke.PipelineSmoke.test_episode_writer_round_trip \
  tools.learning.smoke.PipelineSmoke.test_close_finalizes_unlabeled_episode \
  tools.learning.test_infer_integration
```

The recorder also passed the existing `tools.learning.loopback` fixture on DDS domain 173 with a loopback ZMQ camera. The bridge passed a separate DDS loopback on domain 174, including arm-only command fields, DFX wire order, measured hold, and endpoint closure. Live autonomous execution remains disabled.

## Supervised teleoperation and recording

After operator approval and a read-only bring-up, use the existing Jetson XR Python, DDS interface and camera service. Verify G1_23 motor IDs and DFX readback against the actual device, secure the stationary stance, calibrate Quest alignment and check the physical stop. The publisher checks DDS feedback age. With `--quest-timeout`, it also stops on stale Quest tracking or expired arm targets. The arm command path below selects the arm SDK topic with locomotion input disabled. In the XR terminal, use the existing start and quit keys. The Jetson launcher needs `XR_PYTHON` and optionally `XR_TELEOP_DIR` set for that checkout.

```bash
bash tools/learning/xr-python.sh ../xr_teleoperate/teleop/teleop_hand_and_arm.py \
  --arm G1_23 --input-mode controller --motion --locomotion-input none \
  --quest-timeout 0.25 --network-interface "$ROBOT_IFACE" --img-server-ip "$CAMERA_IP"
```

On Windows, install and calibrate the existing W1B/W2 glove runtime, verify W4 proposals with the chosen measured thumb profile, and copy the reviewed `glove_source.py` launcher beside the VRTRIX checkout. Run with that checkout on Python's import path. W4 stays in preview mode while sending targets over SSH. Configure public-key authentication and verify the Jetson host key before starting W4 preview. Synchronize both hosts' clocks for the 250 ms timestamp gate. Only one hand process may publish to the combined DDS hand topic. The inactive hand retains its initial measured target. This integration currently supports one active glove.

```powershell
python -m app.w2_calibrate
python path/to/glove_source.py --jetson user@jetson --side left 'cd /path/to/humanoid-vla && bash tools/learning/xr-python.sh -m tools.learning.glove_sink --side left'
```

The dry receiver prints targets with no DDS initialization. After validating the six axis directions, the same receiver accepts `--operator-armed --interface <robot-interface>` for a separately approved hardware bench session. Only run it with your operator at the stop. W4 calibration files and actual Quest/glove/device input were unavailable on GB10. The processes use independent watchdogs, so an arm stop does not disarm the W4 hand receiver. DDS publish success does not confirm actuator execution or release motor torque. Confirm the physical stop and controller handover on the Jetson before collecting demonstrations.

Use GB10 for recording if its selected interface sees DDS traffic and the camera stream at the requested rate. This keeps capture and disk writes off the Orin. The recorder only subscribes. It samples the latest measured state and post-clipping published targets at each camera receipt. Measure actual camera rate and receipt skew in the first bench session. Independent receive times do not identify source exposure times or duplicates emitted by the camera server.

```bash
bash tools/learning/xr-python.sh -m tools.learning.record \
  --interface "$CAPTURE_IFACE" --camera "$CAMERA_IP" --arm-topic rt/arm_sdk \
  --output "$RAW" --fps 30 --task 'Pick up the bottle and place it in the box.'
```

Type `s` to start, `e` to save success, `f` to save failure, or `q` to quit. Incomplete episodes have null outcome and fail validation. The raw record retains monotonic timestamps at GB10 for the received image, arm and hand states and arm and hand commands. The validator rejects missing images, unexpected joint dimensions/order, nonfinite values, invalid hand units, monitoring gaps over 1.5 frame periods, and stale observations or commands at frame receipt. Check first five real episodes for camera coverage, loss, timing and repeatable supervised pick-and-place before scaling.

## Convert, validate, visualize and replay

The common 22-channel order is left arm, right arm, left hand, right hand. Arm order is shoulder pitch, shoulder roll, shoulder yaw, elbow and wrist roll in radians. DFX order is pinky, ring, middle, index, thumb bend and thumb rotation, normalized to the published DDS convention where 1 is open. The dataset stores absolute measured positions and published absolute targets. It uses the full head RGB camera. LeRobot video timestamps are on the uniform nominal frame grid, and the unmodified raw episodes carry the measured timestamps.

```bash
bash tools/learning/python.sh -m tools.learning.data export "$RAW" "$DATA"
bash tools/learning/python.sh -m tools.learning.data validate "$RAW" "$DATA"
bash tools/learning/python.sh -m lerobot.scripts.lerobot_dataset_viz \
  --repo-id local/g1_23_dfx-test --root "$DATA/test" --episode-index 0 --save 1 \
  --output-dir results/learning/visualization --num-workers 0
LEARNING_LEROBOT_SRC=runtime/learning-sources/lerobot-v040/src \
  bash tools/learning/python.sh -m tools.learning.convert_gr00t "$DATA" "$GR_DATA"
bash tools/learning/gr00t.sh -m tools.learning.gr00t "$GR_DATA" --split train --loader-smoke
```

The exporter writes separate train, validation and test datasets and a split manifest keyed by raw episode folder. The latest two successful real episodes are reserved for validation and test respectively. The test split also retains failed episodes for diagnosis. Use distinct raw roots for fixtures and real episodes. To capture the full loopback fixture, run `bash tools/learning/xr-python.sh -m tools.learning.loopback /new/path/raw`. It uses DDS domain 173 on the loopback interface, a local JPEG publisher and the real recorder. To produce a smaller data-only fixture, set `RAW`, `DATA` and `GR_DATA` to new directories, run `bash tools/learning/python.sh -m tools.learning.data fixture "$RAW"`, and append `--fixture` to export and validate. Validation decodes the videos and compares every state, action, frame/episode index, task, and success label against the raw recording.

## Training and offline policy evaluation

Both training commands require separately approved training and recorded real data with a fully successful training split. Use the held-out validation split for development and keep test episodes for final evaluation. Select the number of steps before approval. The wrapper invokes the native trainers.

```bash
bash tools/learning/python.sh -m tools.learning.train act "$DATA" "$ACT_OUT" --steps "$STEPS" --approved
bash tools/learning/gr00t.sh -m tools.learning.train gr00t "$GR_DATA" "$GR_OUT" \
  --base-model runtime/learning-gr00t-base --steps "$STEPS" --approved
```

Run offline checkpoint inference and teacher-forced evaluation on GB10. Set `--frames` to the desired number of held-out frames. These commands report per-group mean absolute error, rejected actions and per-frame latency.

```bash
bash tools/learning/python.sh -m tools.learning.act "$DATA" --split test --checkpoint "$ACT_CHECKPOINT" --frames 32
bash tools/learning/gr00t.sh -m tools.learning.gr00t "$GR_DATA" --split test --checkpoint "$GR_CHECKPOINT" --frames 32
```

For bounded no-weight-update checks, run ACT with `--fixture-smoke --actions /new/path/actions.json`. The GR00T custom fixture model uses the official frozen base weights and replaces only processor statistics and layout in a new fixture directory.

```bash
bash tools/learning/gr00t.sh -m tools.learning.gr00t_fixture_model "$GR_DATA" \
  runtime/learning-gr00t-base results/learning/new-gr00t-fixture-model
bash tools/learning/gr00t.sh -m tools.learning.gr00t "$GR_DATA" \
  --checkpoint results/learning/new-gr00t-fixture-model --fixture-batch --frames 4
bash tools/learning/sim.sh /new/path/actions.json /new/path/sim.jsonl
bash tools/learning/xr-python.sh -m unittest tools.learning.smoke -v
```

The simulation launcher only accepts fixture actions. It maps the first accepted 22-channel target to the named articulation joints, applies the verified finger followers and gravity feedforward, then checks the trajectory over 2,000 PhysX ticks. The stale action gate has a stop callback and latches on invalid input. The native checkpoint tools run open loop. Real autonomous action execution requires a separately approved measured-feedback experiment after training and held-out evaluation.
