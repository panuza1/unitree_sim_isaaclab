# ACT and GR00T N1.6 readiness on GB10

The input is the validated stress-test fixture at project commit `faebbd9`. It has 31 labeled episodes and 51,150 frames across train, validation, and test. The existing LeRobot v3 export provides 30 Hz head RGB at 128 × 96 and 22 float32 values each for state and absolute action. The channel order is left and right five-joint arms in radians, followed by left and right six-channel normalized DFX hands. The N1.6 converter preserves the split manifest and every state, action, episode index, frame index, and task index. The frozen DFX tag still points to `1040682da945f724a8c38a0df804d1150c9dc9c6`.

ACT used the native LeRobot dataloader with two workers and batch size eight. The action tensor was `[8, 100, 22]`. The probe checked train-split normalization, inverse action normalization, the padding mask at the last frame of a validation episode, finite VAE and action loss terms, and a validation forward pass. The probe initialized ACT from a fixed random seed with downloads disabled. The training profile records the native backbone initialization default for a future run.

GR00T used the existing N1.6-3B base revision `d0814e7ecb19202e7c8468b46098b0b7ef3a6d61` with fixture-only processor metadata computed from train. The native episode loader, shard preprocessing, and collator produced batch size four with `[4, 50, 128]` model tensors and exactly `[4, 16, 22]` active actions. The probe used a small native shard and single-process collation. It checked group slices against stored channels, normalized state and action round trips, finite training-mode and validation forwards, and decoded absolute action chunks. Constant fixture hand values exercised zero-range normalization.

| Model | Forward peak MiB | Inference peak MiB | Warm median ms | Warm p95 ms |
| --- | ---: | ---: | ---: | ---: |
| ACT | 242.49 | 224.45 | 3.41 | 3.89 |
| GR00T N1.6 | 6,587.07 | 6,431.35 | 101.48 | 102.60 |

All 20 measured first actions per model passed the existing named action guard. [ACT metrics](act.json) · [GR00T metrics](gr00t.json).

The latency measurements cover preprocessing, one complete action chunk, and decoding with CUDA synchronization. The source observations are already loaded before timing. Each model uses three initial calls and 20 measured calls from the test split. Memory is PyTorch peak CUDA allocation and reservation for the measured forward or inference phase. GR00T uses the native bf16 policy runtime, which reports a capability-range warning for GB10 even though the measured CUDA calls passed. Backward memory, optimizer memory, long-running trainer throughput, and learned task performance remain unmeasured. No training or weight updates occurred.

[Training profiles](training-profiles.json) mirror the existing guarded native trainer settings. Real demonstration paths and step counts are unset. The existing trainer rejects fixture data. Evaluation on this fixture checks the pipeline, and its losses are diagnostic.

Reproduce from the project root with fresh paths for converted data, fixture metadata, and metrics.

```bash
DATA=results/learning/stress-30min-20261227/lerobot
PROFILES=results/learning/readiness-20261227/training-profiles.json
LEARNING_LEROBOT_SRC=runtime/learning-sources/lerobot-v040/src \
  bash tools/learning/python.sh -m tools.learning.convert_gr00t "$DATA" "$CONVERTED"
bash tools/learning/gr00t.sh -m tools.learning.gr00t_fixture_model \
  "$CONVERTED" runtime/learning-gr00t-base "$FIXTURE_MODEL"
bash tools/learning/python.sh -m tools.learning.readiness act "$DATA" "$PROFILES" "$ACT_METRICS"
bash tools/learning/gr00t.sh -m tools.learning.readiness gr00t "$DATA" "$PROFILES" "$GR_METRICS" \
  --converted "$CONVERTED" --checkpoint "$FIXTURE_MODEL"
```
