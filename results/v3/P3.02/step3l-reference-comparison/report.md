# RH56DFX reference-model comparison

The reference and current left hands share almost the same joint placement and non-palm inertial values. Their follower equations differ enough to shift fingertips by several millimeters in an unloaded kinematic sweep. The evidence identifies coupling and contact geometry as comparison targets. It does not establish replacement values for the G1_23 hand or justify a PhysX parameter change.

## Pinned sources

The controller is pinned at `2e08a1f594e6feaf67043e8ec341b42ad51e4d9a`. Its `h1_mujoco` gitlink is pinned at `fa8795a1ce1c2be418e8d87b72761c3a452efcd6`. Both checkouts are saved under `runtime/references/`. The [reference manifest](reference-pin.json) records both URLs, commits and SHA-256 hashes for the left/right XML and 33 STL files. The checkouts are local workspace artifacts; recreate them from the pinned public Git revisions if they are absent. The controller records the H1 model as its own submodule. [Controller commit](https://github.com/correlllab/rh56_controller/tree/2e08a1f594e6feaf67043e8ec341b42ad51e4d9a) · [Pinned model](https://github.com/correlllab/h1_mujoco/tree/fa8795a1ce1c2be418e8d87b72761c3a452efcd6/inspire)

The [research documentation](https://github.com/correlllab/rh56_controller/blob/2e08a1f594e6feaf67043e8ec341b42ad51e4d9a/docs/sim.md) identifies the right-hand model as its real-to-simulation reference and says its coupling and control ranges were adapted for damaged hands. The pinned submodule also contains a left-hand model. The comparisons below use that left XML and the existing left G1_23 URDF. No symmetry is assumed between the left and right calibrations. Availability of a left XML does not establish that its coupling or dynamics were validated on an undamaged left hand.

## Geometry and motion

The comparison uses MuJoCo 3.11 and Pinocchio 3.9 forward kinematics without stepping physics. A proper rigid transform fitted the five proximal joint anchors in the two **left** palm frames at zero angles. The largest fit residual was 0.000021 mm. All 12 zero-pose joint axis dot products exceeded 0.999999999. Eleven joint anchors differed by less than 0.0001 mm and the index intermediate anchor differed by 0.191 mm.

For trajectory comparisons, the existing URDF fingertip point on each distal link was transferred into the corresponding reference body at zero. This holds the same point on the link across both models. The reference's named fingertip sites are at different offsets and cannot be substituted directly. Eight poses swept finger proximal joints from 0.15 to 1.2 rad with thumb pitch 0.3 rad and yaw 0.6 rad. The equal-joint-position sweep produced at most 0.22 mm point discrepancy across all digits. Applying each model's own coupling instead produced maximum fingertip differences of 3.50 mm index, 5.99 mm middle, 5.30 mm ring, 4.24 mm pinky and 5.01 mm thumb. At the lower bound of the sweep, the reference middle, ring and pinky follower positions were clipped to their XML joint limits for the kinematic calculation. The sweep uses identical numeric master angles, not calibrated encoder positions or loaded motion.

| Linkage | Current source / command target | Correll left equality |
| --- | --- | --- |
| Four finger intermediate joints | `q_f = q_prox` | `q_f = 1.1169*q_prox - 0.15` for middle/ring/pinky; index offset −0.05 |
| Thumb intermediate | `q_f = 1.6*q_pitch` | `q_f = 0.15 + 1.33*q_pitch` |
| Thumb distal | `q_f = 2.4*q_pitch` | `q_f = 0.15 + 0.66*q_pitch` |

The current model commands each follower as an independent position drive. The MuJoCo model uses six equality constraints. Its finger proximal joint ranges are 0–1.47 rad, compared with 0–1.7 rad in the current source. Its left thumb distal range is 0–0.4 rad, compared with 0–1.2 rad in the current source. Joint signs and the rigid palm-frame transform were applied before the comparison. An open-loop calculation of a shared point is not a contact or linkage calibration.

## Collisions, inertia and drives

The current standalone left USD uses 13 convex-hull collider definitions derived from its source link meshes. The pinned left MuJoCo XML uses separate STL collision meshes for the finger and thumb links, reuses some finger collision meshes across digits, and approximates the palm with one cylinder and seven boxes. It assigns MuJoCo collision parameters with four-dimensional contact and uses a friction tuple of `1 0.005 0.001`; the current PhysX replay uses its own contact material. The meshes and their transforms have different representations. No numerical surface-distance or contact-pressure equivalence has been established.

Across the 12 non-palm bodies, paired masses agree within 0.000004 kg and principal moments within 0.126%. This comparison of principal values does not independently validate inertial frame orientation. The compiled fixed-base MuJoCo palm has 0.880507 kg and the current URDF palm has 0.141430 kg. The pinned XML supplies no explicit palm `<inertial>` element, so MuJoCo infers it from geometry and defaults. Its compiled total is 0.930868 kg; the current full hand is 0.191797 kg. Neither assembled value equals Inspire's 0.540 kg no-wrist specification. The reference's inferred palm mass is not a validated replacement inertia. [Inspire product specifications](https://en.inspire-robots.com/product/rh56dfx/)

The pinned left XML defines six position actuators with `kp=100`, `dampratio=1`, joint damping 0.1, armature 0.01 and friction loss 0.001. The current Isaac model uses 12 implicit position drives with stiffness 80, damping 4, and 1 N·m per joint. The two engines' drive and constraint parameters do not have a verified direct conversion. The research paper reports calibration for the evaluated MuJoCo speed profiles and reports an approximate 20% gap in its illustrated grasp. It does not validate the entire contact range or this left-hand PhysX asset. [Research paper](https://arxiv.org/html/2603.08988)

## Minimum evidence-backed action for Isaac Sim

The comparison supports keeping the existing joint frames, subject to checking the 0.191 mm index intermediate offset and defining matching fingertip points. It identifies follower targets and collision geometry as the smallest discrepancies to investigate in a separate model qualification. No exact coupling, collision or inertia replacement is established by the pinned reference, particularly given its damaged-hand calibration and prior hard-coupling instability in this runtime.

Before changing the baseline, obtain the left-hand linkage and mass/inertia specification or a measured matched fixture, then propose an isolated comparison of the current software follower targets against a qualified linkage representation with identical commands. Include contact geometry and fingertip displacement checks, a calibrated force fixture, and the existing simulator stability and lift gates. Any modified coupling or physics settings require approval under the current task constraint. The reference point-site mismatch must be reconciled explicitly before using reference fingertip coordinates in Isaac Sim.

[Machine-readable joint, inertia and trajectory comparison](comparison.json) · [Reproducible script](compare.py) · [Prior loaded fixture](../step3j-dfx-validation/report.md)
