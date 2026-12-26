# ACT and GR00T isolated policy execution

The production live entry point ran against the frozen G1_23 and Inspire DFX controller classes in simulation mode. In-process DDS and camera doubles supplied a JPEG and synthetic motor feedback. The bridge published into recording sinks. Deterministic action chunks drove every simulated command. The fixtures exercise the software execution path and controller threads. They do not measure physics, transport latency, camera exposure time, or manipulation performance. No training, locomotion, or physical hardware execution occurred.

## Findings and fixes

- The previous GR00T adapter returned only step zero. The live adapters now retain the executable horizon and the loop dispatches a bounded prefix. ACT retains the checkpoint's `n_action_steps` and temporal-ensemble behavior. GR00T defaults to one action per prediction and supports a larger prefix with `--chunk-steps`.
- The previous live loop waited synchronously for inference. The new loop stops on the action or observation deadline, while the model worker has no access to publishers. A timed-out model call may continue computing until it returns. Sample age uses the oldest required local receipt timestamp, including the observation that produced a buffered action. The loop discards a chunk tail that would expire before its next dispatch and rejects an invalid executable prefix before its first dispatch.
- The first integrated test run showed the final arm target could be replaced by the shutdown hold before the asynchronous arm publisher sampled it. The final target now receives its scheduled interval, capped by the active deadline. The regression checks every commanded arm target in the published messages.
- Warm-up runs before bridge startup. Controller and transport teardown is registered as resources open. Hand samples that report lost motors do not refresh the observation timestamp.

## Results

Ten tests passed. The six original test methods cover the bridge, command gating, lower-level feedback and target watchdogs, write failure, arm-to-hand stop propagation, and the hardware interlock. The four added test methods exercise 12 fixture scenarios through the normal live entry point.

- The ACT-like and GR00T-like schedules each executed six ordered targets from two predictions, with all arm and hand channels matched and zero error in the next observed state relative to the previous chunk's last setpoint.
- The configured interval was 40 ms. The slow fixture injected 105 ms of inference on each refill. The longer refill interval was visible in the trace and the loop resumed at regular intervals without a catch-up burst.
- An expiring chunk executed fixture rows 0 and 1, discarded its remaining rows, then executed rows 4 and 5 from a fresh prediction.
- Camera loss and a 350 ms model delay each stopped after one command at the 250 ms watchdog boundary. The late model result caused zero additional commands. Frozen arm and hand observations each tripped the freshness check. Five bad chunks produced zero DFX commands.
- Separate native adapter smoke checks on GB10 returned finite ACT `(1, 22)` and GR00T `(16, 22)` arrays. Eight warm samples per model gave median and p95 of 5.51 and 5.94 ms for ACT and 104.91 and 108.07 ms for GR00T. Those local fixture checkpoints were used only for inference. Their actions were never sent to a controller. These two checks completed before GPU coordination was requested. Remaining tests ran CPU-only after agreeing on a shared GPU lock with the other session.

[Controller metrics](controller-metrics.jsonl) · [Controller test log](controller-tests.log)

## Reproduction

Run from the feature worktree alongside `humanoid-vla`, `xr_teleoperate` and `unitree_sdk2_python`. The project base is `0fc8740`, the frozen DFX baseline is `1040682`, and the controller checkout is `f604be1fb1f679d757377b85b7fea3e96f75b91b`. The ignored URDF is copied locally. Its SHA-256 was `4dc2de8375ab646a3e32ef1a586b031b55d0a064d20993ce3a6aca530a4ee103`. No RNG is used for the motion fixture.

```bash
asset=assets/robots/g1-23-inspire-dfx/independent-drives/full.urdf
mkdir -p "$(dirname "$asset")"
test -e "$asset" || cp "../humanoid-vla/$asset" "$asset"

CUDA_VISIBLE_DEVICES="" \
PYTHONPATH="$PWD/../humanoid-vla/runtime/learning-xr-overlay" \
bash tools/learning/xr-python.sh -m unittest tools.learning.test_infer_integration -v
```

For native inference only, use the same preserved checkpoint directories with the project runtimes. The first inference warms up the model. The remaining eight calls are measured around the returned CPU array, with no execution loop or controller created.

```bash
export POLICY_WORKTREE="$PWD" HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1
probe='
import os, sys, time
import numpy as np
sys.path.insert(0, os.environ["POLICY_WORKTREE"])
from tools.learning.infer import load_policy
predict = load_policy(*sys.argv[1:], chunked=True)
rgb = np.zeros((96, 128, 3), np.uint8)
state = np.array([0.0] * 10 + [0.7] * 12)
predict(rgb, state)
times = []
for _ in range(8):
    start = time.monotonic()
    output = predict(rgb, state)
    times.append(1000 * (time.monotonic() - start))
assert output.ndim == 2 and output.shape[1] == 22 and np.isfinite(output).all()
print(output.shape, np.percentile(times, [50, 95]).tolist())
'
flock /tmp/jeng-gb10-gpu.lock bash ../humanoid-vla/tools/learning/python.sh \
  -c "$probe" act results/learning/prep-verify/act_checkpoint ''
flock /tmp/jeng-gb10-gpu.lock bash ../humanoid-vla/tools/learning/gr00t.sh \
  -c "$probe" gr00t results/learning/readiness-20261227/gr00t-fixture-model \
  'Pick up the bottle and place it in the box.'
```
