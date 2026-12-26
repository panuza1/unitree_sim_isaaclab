# RH56 DFX simulation validation on GB10

The standalone Inspire hand sustained opposing contact in the isolated fixture. With the cylinder held at the measured Step 3H preclose pose, the hand still produced only **0.476–0.487 N** of estimated upward capacity against the **3.924 N** lift gate. The corresponding free-cylinder Step 3H result was 0.902–1.336 N. The fixture isolates the hand at one pose and supplies an external reaction, so the absolute readings differ between the two setups. Both results show low sustained normal force in this closure. Cylinder escape and whole-arm compliance are insufficient explanations on their own.

## Manufacturer specifications and the simulation asset

| Item | Inspire RH56DFX-2L | Authored and live model |
| --- | --- | --- |
| Degrees of freedom and joints | 6 controlled axes, 12 moving joints | Six command channels and 12 revolute joints. Five fixed fingertip frames are present in the URDF. |
| Hand mass without wrist | 540 g | 191.797 g in the source and composed left-hand URDFs, confirmed by live PhysX readback. The model is 64.5% lighter. |
| Thumb lateral motion | Greater than 65° | Authored yaw spans 80.2°. Used span depends on contact and joint tracking. |
| Speed | 107°/s lateral thumb, 70°/s thumb bending, 260°/s finger bending | The live solver limits every hand joint to 0.5 rad/s, or 28.6°/s. The Step 3H closure ramps the fastest channel at approximately 0.25 rad/s. Thumb bending speed is a manufacturer mechanism specification and the model has three thumb flexion joints. |
| Fingertip strength | 15 N thumb and 10 N finger in the product parameter table | The model exposes joint effort limits of 1 N·m and an implicit position drive. The published fingertip numbers lack a test fixture and load direction on the product page, so they cannot be converted directly to a simulated joint limit or compared as a matched force test. |

[Manufacturer product parameters](https://en.inspire-robots.com/product/rh56dfx/) · [Asset inventory](asset-inventory.json)

The source mimic rules are 1:1 between each finger’s proximal and intermediate joint, and 1.6:1 and 2.4:1 from thumb pitch to the two thumb followers. The standalone and mounted generated assets preserve their source limits and collision mesh names. They implement the ratios through software targets to independent drives. The isolated USD authors 13 convex-hull collider definitions from the source hand meshes. This establishes mesh provenance and collider approximation. There is no manufacturer reference collision surface, contact-pad compliance, or force calibration in the checked assets.

The live isolated drive readbacks were 80 N·m/rad stiffness, 4 N·m·s/rad damping, and 1 N·m effort per joint. The hand and cylinder used the existing coefficients of 0.5 and 1.5. The source 1 N·m value is an authored limit. The published 2 N·m specification belongs to the wrist-equipped model’s wrist module.

## Isolated closure result

The test used the standalone left hand, fixture-local world anchor, the original 36 mm diameter cylinder held kinematically, and the measured Step 3H preclose transforms. It replayed the same close targets and ramp at 5 ms, with the existing 0.001 rad excursion and 2 mm penetration guards. The palm moved at most 0.043 mm. Maximum penetration was 0.029 mm and maximum joint excursion was 0.000101 rad. Opposing contact held across all 40 settled samples.

Mean settled summed per-link normal magnitudes by digit were 0.178 N thumb, 0.047 N middle, 0.052 N ring, and 0.044 N pinky. On the final sample, eight joints reached the 1 N·m **estimated** applied effort limit. Thumb yaw settled at 0.472 rad against a 0.600 rad target. Pinky intermediate settled at 1.019 rad against a 1.100 rad target, and its measured 1:1 linkage error was 0.055 rad relative to the proximal joint. The model therefore falls short of commanded closure and follower geometry under load. Its estimated torques do not establish the actual solver torque distribution or explain the full difference from the commercial hand. The earlier 2 N·m sensitivity result also limits the case for attributing the force deficit to the configured cap alone.

Setup checks found that the standalone converter’s fixed joint references a container Xform. The diagnostic fixture anchored it explicitly to the world in the active stage and verified palm motion; the PhysX articulation metadata still reported a floating root with an external constraint. Initial setup attempts were stopped before closure. The successful run passed its fixture and contact checks. The committed robot and scene assets retain their existing values.

This is a fixture-specific grip-force result. No manufacturer-matched fingertip test or lift result was produced. The supported conclusion is that the current drive and linkage representation delivers insufficient normal force for the reference closure even when the wrist and cylinder are held in position.

[Run metrics](metrics.json) · [Compressed trace](fixed-cylinder.jsonl.gz) · [Replay script](fixed_cylinder.py)
