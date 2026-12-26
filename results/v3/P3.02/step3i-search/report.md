# P3.02 Step 3I · Bounded grasp search at 1 N·m

## Search and qualification

The Step 3H tighter closure at the original palm position was the reference. Its minimum settled upward bound was 0.902 N over the last 40 close ticks with opposition in all 40. The bottle weighs 3.924 N.

The position grid used local normal offsets of −6, 0, and +6 mm, lateral offsets of −12, 0, and +12 mm, and height offsets of −10, −4, 0, and +8 mm. Each position was paired with five palm-roll requests from −12° to +12° or a yaw request of −8° or +8°. The offline optimizer used the same arm and waist joint limits, with an orientation objective for these target variations. The actual simulator retained the existing control path and gates.

For each of the 252 pose requests, the screen searched authored thumb pitch, thumb yaw, and finger flexion ranges with the existing follower mapping. It considered two to four opposing fingers and different command interference depths. It checked side-contact witnesses, open-hand clearance, self-collision, table clearance, and a 50 mm lift trajectory. The 11 mm fixed-bottle overlap cap limits predicted setpoint interference in this offline model. The runtime penetration limit remained 2 mm.

All 252 pose requests converged in IK. The screen rejected 72 for palm alignment or upright angle and 71 for open-hand bottle clearance. Another 21 lacked the required modeled side opposition. Of the 45 detailed candidate sweeps used to select the five orientation and finger-group variants, 39 exceeded the command-interference cap and one self-collided. The accepted five left 0.117–0.324 rad of shoulder-yaw margin. Left shoulder yaw was the nearest arm or waist joint limit throughout the grid. Seven poses came within 0.005 rad of that limit.

A second ranking solved static force and moment equilibrium at the modeled contact points using an eight-ray friction pyramid with coefficient 1.5. It considered up to 320 shortlisted contact sets and selected a collision-screened layout with an ideal minimum total normal force of 6.086 N. The five primary layouts required 10.304–20.263 N in this model. This calculation assumes free redistribution among contacts, so it gives a geometry comparison without predicting achievable drive force. A separate control kept the reference palm pose and raised the three finger flexion targets and thumb yaw by 0.05 rad each.

[Pose grid and clearance results](screen.json) · [Wrench-based screen](balanced-screen.json)

## Isaac Sim results

All seven new replays used seed 0 and verified 1 N·m on all 12 left DFX joints. They kept the gain, friction, physical guards, opposing-contact check, lift requirement, and hold requirement from Step 3H. Every replay registered zero wrist and unintended contact force.

| Trial | Opposing ticks in settled close | Minimum settled upward bound | Peak upward bound | Stopped at |
| --- | ---: | ---: | ---: | --- |
| [Step 3H tighter closure](../step3h-geometry-closure/trial.webm) | 40/40 | 0.902 N | 2.535 N | Load gate |
| [01 · Negative roll, middle/ring](../step3i-search-candidate-01/trial.webm) | 0/40 | 0.096 N | 4.302 N | Opposition gate |
| [02 · Negative yaw, middle/index](../step3i-search-candidate-02/trial.webm) | 40/40 | 0.303 N | 1.602 N | Load gate |
| [03 · Reference roll, middle/ring](../step3i-search-candidate-03/trial.webm) | 0/40 | 0.070 N | 2.095 N | Opposition gate |
| [04 · Positive roll, middle/index](../step3i-search-candidate-04/trial.webm) | 0/40 | 0.036 N | 2.573 N | Opposition gate |
| [05 · Positive roll, middle/ring](../step3i-search-candidate-05/trial.webm) | 0/40 | 0.021 N | 2.574 N | Opposition gate |
| [Higher preload at reference pose](../step3i-search-preload-control/trial.webm) | 39/40 | 0.424 N | 3.228 N | Opposition gate |
| [Lower modeled force requirement](../step3i-search-balanced-contact/trial.webm) | — | — | 11.794 N | Thumb pitch limit |

The Step 3H geometry remains the best tested configuration by minimum settled load. Candidate 02 was the only new candidate with 40/40 opposition. Its mean summed patch normal was 0.328 N versus the baseline’s 0.787 N. The higher-preload control pushed the bottle 4.012 mm and lost opposition on one settled tick. Candidate 01’s transient 4.302 N unsigned bound occurred before its opposing fingers loaded. The reported vertical normal and friction forces on the bottle at that tick summed to −2.198 N.

The lower-wrench configuration reached the planned palm pose and began closure. At 4.780 s the thumb proximal pitch measured −0.002328 rad while commanded to +0.091923 rad. It crossed the 0.001 rad joint excursion guard before settling. The static contact layout fit within the commanded joint ranges, and the loaded closure reached the pitch stop in PhysX.

The search stopped after seven replays. Within the tested poses the reachable side contacts failed to sustain the normal load needed for lift, or the thumb pitch guard interrupted closure. The 3.924 N load gate remains unresolved, so there is no lift-and-hold result to validate.

[Comparison and peak-force directions](comparison.json)

## Evidence

Each trial directory includes verified video metadata, its plan and approach route, compressed console log, and raw close and force audit telemetry. The search scripts use the existing GB10 assets, Step 3H runner, and the preserved offline IK environment. The video checker decoded each WebM and matched its frame count and rate to the source AVI.
