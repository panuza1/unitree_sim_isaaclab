# GB10 data-collection stress test

The simulation baseline is project commit `1040682da945f724a8c38a0df804d1150c9dc9c6`; the separate XR checkout used by the recorder is `f604be1fb1f679d757377b85b7fea3e96f75b91b`. No training or physical hardware execution was performed. The fixture sends synthetic data on loopback DDS domain 173 and a loopback ZMQ camera endpoint; its labeled captures are not demonstrations.

The DFX baseline remains unqualified for a stable grasp: the best settled upward force bound was 0.902 N against a 3.924 N bottle weight. Coupling under load, collision-pad geometry, mass distribution, and a calibrated force fixture remain unvalidated; the authored hand mass is 0.191797 kg versus the manufacturer's 0.540 kg no-wrist specification. Lift, three-second hold, place/release, and vision localization remain open. See the [reference comparison](../../v3/P3.02/step3l-reference-comparison/report.md) and [asset review](../../v3/P3.02/step3k-asset-review/report.md).

## Thirty-minute capture and audit

The fresh run lasted 1,803.975 seconds and published 54,120 synthetic frames at a nominal 30 Hz. It recorded 52,139 frames in 32 episodes: 25 labeled success, six deliberately labeled failure, and one interrupted without an outcome. The 31 scheduled pauses between episodes account for the sequence jumps at boundaries; there were zero missing sequence numbers within episodes and zero repeated or reversed sequences. All 32 episodes passed the audit of indices, local receive timestamps and fixture channel mapping. Maximum interframe receipt gap was 46.261 ms, maximum state/command receipt age was 38.494 ms, and maximum mapping error was 7.45e-9. The synchronization gate is 50 ms at 30 Hz. Mapping checks cover the fixture's per-channel arm offsets and fixed hand values; they do not establish live command latency or calibration.

The capture ran concurrently with replay of an earlier fixture dataset during its initial minutes. The final episode was closed with no outcome and excluded from staging; the remaining 31 episodes were exported with LeRobot. See [metrics](metrics.json), [per-episode audit](run/audit.json), and [recovery manifest](exportable/recovery.json). Raw frames, publisher log, exported videos and full logs are retained in the local results directory and are not included in Git.

Reproduce the capture and audit with a new output path:

```bash
bash tools/learning/xr-python.sh -m tools.learning.stress_loopback RUN --duration 1800
bash tools/learning/xr-python.sh -m tools.learning.stress_analyze RUN
```

## Recovery behavior

A controlled quit during capture closes the last episode with `success: null`; export requires an explicit Boolean. A SIGKILL after a flushed frame leaves incomplete JSON. A restart preserves the old file and creates a distinct episode, and export fails closed on the incomplete source. The new `stage-complete` command creates a separate directory of symlinks to explicitly labeled episodes and writes `recovery.json` listing missing, malformed and unlabeled episodes. It does not repair or delete interrupted data. Normal export still validates all staged episodes, images, timing and provenance. The links reference the original local paths, so retain those files; review excluded episodes separately. Run this only after recording stops.

```bash
bash tools/learning/xr-python.sh -m tools.learning.stress_recovery_probe
bash tools/learning/python.sh -m tools.learning.data stage-complete RAW STAGED
bash tools/learning/python.sh -m tools.learning.data export STAGED OUTPUT --fixture
bash tools/learning/python.sh -m tools.learning.data validate STAGED OUTPUT --fixture
```

The loopback audit measures GB10 receipt timestamps, not camera exposure time or cross-device clock synchronization. The export replay checks decoded image validity and exact state/action values, but does not compare decoded pixels to original images. Live transport, hardware calibration, physical recovery and real demonstrations remain untested.
