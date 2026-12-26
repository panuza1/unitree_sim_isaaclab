# GB10 vision-guided pre-grasp

All eight placements in the final run were detected and reached pre-grasp. Mean localization error was 4.11 mm and maximum error was 4.70 mm. Mean reach error against the ground-truth pre-grasp reference was 12.91 mm and maximum error was 13.21 mm. Peak reported robot contact force was 0 N. The final settled positions span 11.2 mm in X and 37.4 mm in Y. The success gate required localization, command tracking for both palms, and end-to-end reach error below 20 mm. The bottle drift limit during the reach was 2 mm. [Metrics](evidence/metrics.json) · [Input hashes](evidence/inputs.sha256).

| Trial | Settled X / Y (mm) | Localization (mm) | Reach error (mm) | Video |
| --- | ---: | ---: | ---: | --- |
| 1 | 188.0 / 202.0 | 4.70 | 13.21 | [Clip](evidence/trial-01.mp4) |
| 2 | 199.2 / 200.5 | 3.95 | 12.49 | [Clip](evidence/trial-02.mp4) |
| 3 | 194.9 / 197.1 | 4.27 | 12.73 | [Clip](evidence/trial-03.mp4) |
| 4 | 188.0 / 218.0 | 4.02 | 13.01 | [Clip](evidence/trial-04.mp4) |
| 5 | 197.1 / 217.4 | 3.97 | 12.73 | [Clip](evidence/trial-05.mp4) |
| 6 | 189.0 / 214.0 | 3.94 | 12.91 | [Clip](evidence/trial-06.mp4) |
| 7 | 188.0 / 234.0 | 4.04 | 13.21 | [Clip](evidence/trial-07.mp4) |
| 8 | 196.8 / 234.4 | 4.01 | 13.03 | [Clip](evidence/trial-08.mp4) |

Branch `feature/g123-vision-pregrasp` starts at `0fc8740`. The shared DFX baseline tag resolves to `1040682da945f724a8c38a0df804d1150c9dc9c6`. The run uses the existing fixed-base G1_23 articulation, PackingTable, independent DFX drives, upstream Pinocchio/CasADi IK, and gravity feedforward. The arm stops at pre-grasp with a nominal hand target throughout.

The vision fixture uses the archived square tea bottle at a uniform scale of 0.350 / 0.204. Its original collision geometry remains in use at that scale. The render layer binds opaque materials and hides non-collision wrist axis markers for the experiment. This is a controlled single-object tabletop setup. The camera is fixed and calibrated within Isaac Sim. The result applies to the stated bottle, lighting, camera, and position grid.

A local pretrained YOLO26n model supplies the bottle crop. RGB and optical-axis depth are sampled together with the scene paused. The depth estimator trims the detection to its upper center, finds the densest horizontal depth slice near the expected cap height, and estimates the cap axis from the observed points. OpenCV computes the optical rays because the installed IsaacLab `unproject_depth` puts the homogeneous coordinate in the wrong position. IsaacLab supplies the optical camera pose and coordinate transform. The known bottle height and table plane define the cap search band. A camera estimate and an 80 mm vertical clearance specify the target for the existing IK. The bottle pose enters the evaluation fields only. The contact guard samples the robot’s reported contact force every physics tick and aborts the run on contact.

The calibration sequence found that the archived glass material reduced pretrained detection reliability, then that the original deprojection could localize a false cap. The final fixture uses opaque rendering and the corrected optical ray calculation. Missing or ambiguous detection, invalid cap geometry, and excessive IK residual reject the trial before reach motion.

The original nine-placement run passed its first eight reaches. The ninth setup at world XY `(0.226, 0.234) m` registered 86.58 N on the left wrist during reset. The guard stopped the run before localization or a reach command for that placement. Some placements shifted during settling next to the tray. The contact source pair was not measured. [Setup abort](setup-abort.json). The final fixture set uses the eight placements that had previously completed the reach.

From the integrated GB10 project root, use the pinned runtime and local assets. The launcher acquires the shared GPU lock.

```bash
run_root=$(mktemp -d "$PWD/results/v3/vision-pregrasp/integration.XXXXXX")
G123_SHARED_ROOT="$PWD" bash scripts/run_g123_vision_pregrasp.sh \
  results/v3/vision-pregrasp/grid-config.json "$run_root/run"
rg '^VISION_RESULT pass=8/8$' "$run_root/run/run.log"
runtime/learning/bin/python tools/g123_vision_report.py "$run_root/run" "$run_root/report"
```

The simulator is Isaac Sim 6.1 with IsaacLab source `ae37b028ea415c91ea2bc32609efcd759ed2b974` and XR IK source `f604be1fb1f679d757377b85b7fea3e96f75b91b`. The detector is local Ultralytics 8.4.103 and the SHA-256 of its checkpoint is `9b09cc8bf347f0fc8a5f7657480587f25db09b34bf33b0652110fb03a8ad4fef`. No training, locomotion, or physical hardware execution occurred.
