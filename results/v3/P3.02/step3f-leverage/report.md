# P3.02 Step 3F · Deeper side grasp on GB10

Two grasps held opposing contact through all 40 settled close samples. Both failed the 3.924 N load gate. A third pose stopped at precontact. Isaac Sim issued no lift or hold command in these trials. Place-and-release and vision localization remain pending.

| Seed 0 trial | Minimum modeled palm gap | Settled approach TCP error | Peak and settled upward load bound | Outcome |
| --- | ---: | ---: | --- | --- |
| Original bottle location, 78° bearing | 11.54 mm | 4.14 mm | 1.596 N peak, 0.298–1.237 N settled | Load gate |
| Shifted bottle, 75° bearing | 6.09 mm | — | — | 0.153 N palm contact and 0.012 mm bottle movement stopped precontact |
| Shifted bottle, 84° bearing | 8.55 mm | 3.67 mm | 2.090 N peak, 0.438–0.793 N settled | Load gate |

The offline screen tested 80 candidates at each bottle location using the existing Step 2B waist-assisted IK, hand collision hulls, and Step 3E checks. Four passed at the original location and ten passed after shifting the initial bottle position by −45 mm in world X and +3 mm in world Y. The shifted location used the same table and bottle. After precontact stopped the 75° trial, an 8 mm minimum modeled clearance filter selected the 84° candidate from that shifted set. The 84° replay reached zero-contact preclose with 0.028 mm peak bottle movement. During closure it maintained zero unintended contact, 0.081 mm peak penetration, and 0.00724 rad settled arm/waist error. Applied-effort readings are IsaacLab drive estimates.

A static control sampled the resting bottle for 40 ticks. Its net vertical normal force averaged 3.92386 N at the 5 ms physics timestep, consistent with the 3.92400 N weight. The static-table filtered view returned zero, so that control establishes the unfiltered force scale only. In the 84° grasp, the settled directional estimate with assumed μ=1 was 0.290–0.526 N. The existing sign-independent bound at μ=1.5 still fell short of the bottle weight. The drive limits, materials, colliders, and lift and hold gates used their baseline settings.

## Evidence

| Trial | Metrics | Video |
| --- | --- | --- |
| Original location | [Metrics](metrics.json) | [316 frames at 20 fps](original-placement.webm) |
| Shifted location, precontact stop | [Metrics](shifted-precontact-metrics.json) | [143 frames at 20 fps](shifted-precontact-stop.webm) |
| Shifted location, clearance candidate | [Metrics](shifted-clearance-metrics.json) | [318 frames at 20 fps](shifted-clearance.webm) |

The original AVI, CSV, JSONL and Kit logs are in the GB10 workspace. The three run directories under `results/v3/P3.02` are `step3f-leverage`, `step3f-replay.9iLnJF`, and `step3f-replay.PKwCEr`, respectively. The AVI digests are in the metrics files. The static control samples are in [force-audit.json](force-audit.json). All committed WebM files decoded to the source frame counts.

## Reproduction on GB10

Run from the project root with the existing assets, Step 2B/3B/3E artifacts, and IsaacLab 3.0 EA runtime available.

```bash
d=results/v3/P3.02/step3f-leverage
tv=/home/admin/miniconda3/envs/tv/bin/python
"$tv" "$d/screen.py" --output "$d/original-reproduction.json"
bash "$d/run.sh" "$d/original-reproduction.json"
"$tv" "$d/screen.py" --offset -0.045 0.003 --output "$d/shifted-reproduction.json"
bash "$d/run.sh" "$d/shifted-reproduction.json"
"$tv" "$d/screen.py" --offset -0.045 0.003 --minimum-palm-gap-mm 8 --output "$d/clearance-reproduction.json"
bash "$d/run.sh" "$d/clearance-reproduction.json"
```

Each replay writes to a fresh directory and exits successfully only if lift and hold pass. On this checkpoint, all three replays exited without passing. Use `runtime/IsaacLab-v3.0.0-EA/.venv/bin/python "$d/metrics.py" <replay-directory>` for the metrics and video verification.

The active XR checkout at `f604be1` rejects the historical offline waist-assisted 11-joint input with its ten-joint teleoperation validation. The screen loads the preserved `681de6f` G1_23 IK implementation in the offline process and reproduces the selected original-location plan and the 80 candidate records. Isaac Sim still uses its existing Pinocchio gravity worker and DFX mapping.
