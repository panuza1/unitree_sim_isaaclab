# P3.02 Step 3H · Grasp geometry and load audit

Step 3F failed because its opposing finger contacts generated too little sustained normal force to support the 3.924 N cylinder through friction. The thumb loaded the upper side while the active fingers loaded the side below it. In the last 200 ms the mean separation in contact height was 55.6 mm and the mean dot product of opposing contact normals was −0.616. The maximum absolute vertical component of any active normal was 0.0084. The index target stayed at zero and the middle, ring, and pinky supplied comparatively weak counterpressure. Ring and pinky proximal joints ended 0.045 and 0.038 rad short of their targets, respectively, while their followers reached the commanded angles. Those measurements explain why the opposing-contact predicate passed with a weak grip.

The baseline summed 0.483 N mean normal force across the reported patches. The original upward bound combines an absolute vertical normal contribution with the largest recorded friction coefficient, 1.5. It gave 0.298–1.237 N at settled close. With signed normal directions and an illustrative coefficient of 1.0, the range was 0.198–0.817 N. The signed normal plus reported friction averaged +0.062 N. The working bottle and hand materials read back at 1.5 and 0.5 respectively. The 1.0 calculation is a sensitivity check for an averaged pair coefficient. The original 1.5 calculation and pass criterion stayed in the control path.

In the corrected geometry trials, the settled and pre-abort patch vectors reconciled with the per-partner contact-force matrix. The audit compares the same hand-to-bottle filters, excludes the table from the grasp calculation, and records the bottle net normal separately. For the tighter close at the original palm pose, the maximum patch-to-matrix discrepancy was below 0.000001 N. The other upward-capacity check derived from the filter matrix matched the 0.902–1.336 N patch-based range on that replay. Reaching the guard requires the least value over the final 40 close ticks to reach bottle weight. Contact force and pose are measured in PhysX, while planned interference estimates come from offline hulls.

## Geometry trials

Each seed-0 trial used the original bottle placement and live readback of 1 N·m on all 12 left DFX drives. G1_23 IK, joint gains, material friction, motion guards, and the 50 mm and three-second hold gates were inherited from the existing Isaac Sim replay. The planner screened the altered targets for table clearance and self-collision. The closed target hulls were allowed to intersect the fixed offline bottle proxy by up to 7 mm to model commanded preload. PhysX still enforced the 2 mm contact-penetration guard. The position-control targets never bypassed the runtime contact, joint, or load gates.

| Trial | Correction | Peak upward bound | Last 40 close ticks | Outcome |
| --- | --- | ---: | --- | --- |
| Step 3F | Original pose and targets | 1.596 N | 40/40 opposition, 0.298–1.237 N | Load gate |
| Tighter close | Added 0.05 rad to middle, ring, pinky and thumb yaw at original palm pose | 2.535 N | 40/40 opposition, 0.902–1.336 N | Load gate |
| Index opposition | Shifted the palm 8.66 mm in −X and 2.25 mm in −Y in the base frame. Closed on index and ring with thumb yaw aimed across the bottle | 2.221 N | Thumb loaded before index and ring | Thumb pitch guard at −0.001116 rad |
| Lowered palm | Lowered the palm target 5 mm. Closed on middle and ring with a flexed thumb | 1.749 N | 21/40 opposition, 0.093–1.721 N | Sustained opposition gate |
| Lowered palm with tighter close | Used the same 5 mm-lower pose with the tighter three-finger targets | 2.390 N | 40/40 opposition, 0.776–1.389 N | Load gate |

The tighter close raised peak summed finger contact from 1.062 to 1.882 N and improved minimum settled load capacity by 0.604 N. Mean settled contact-height mismatch rose to 59.6 mm and measured mean vertical support was −0.081 N. The lowered palm reduced the mean thumb-to-finger height mismatch to 48.3 mm, with intermittent opposition. Adding the tighter three-finger targets at the lowered pose restored continuous opposition, with a lower minimum bound than the same targets at the original palm height. The index correction loaded the thumb before the planned opposing fingers could engage. A search for an index correction with flexed thumb at the same shifted palm pose found no candidate that passed the offline screen.

## Reproduction and evidence

At GB10, `plan_geometry.py` uses the preserved Step 3F offline IK and geometry dependencies. Replay uses the existing headless Isaac Lab environment and the on-host scene assets and Step 2B and Step 3E code. Run `plan_geometry.py <case>` in the existing `tv` Python environment to generate an unrun plan. The archived diagnostic runner takes that case as its argument. It calls `exec` before handing off to Isaac Sim and uses shell noclobber on the trial log. A duplicate launch was rejected before Isaac Sim started, and the existing log digest was preserved. The original Step 3G launcher uses the same log handling and still rejects repeats of its completed sensitivity test.

[Comparison and load audit](comparison.json) · [Tighter close video](../step3h-geometry-closure/trial.webm) · [Index opposition video](../step3h-geometry-opposition/trial.webm) · [Lowered palm video](../step3h-geometry-lower-palm/trial.webm) · [Lowered palm with tighter close video](../step3h-geometry-lower-palm-closure/trial.webm)

Each trial directory contains the plan, verified video metrics, and compressed console log, grasp trace, stage events, and force-matrix audit. All four runs stopped before a lift command. Place-and-release and vision-based localization remain pending.
