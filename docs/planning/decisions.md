# Decision log

## 27 November 2026 · Evidence update

Native Simscape and a Linux ROS 2 Jazzy/Gazebo Harmonic environment now have execution records. The 40-case qualification covers the specified simulation checks. G1–G4 remain blocked on platform access, pilot data, independent pose and calibration. G5–G6 await their decisions. [Caster twin experiment record](../progress/2026-11-27-janus-experiments.md) · [Gate requirements](decision-gates.md)

## Recorded decisions

| ID | Date | Decision / rationale | Evidence and authority | State |
| --- | --- | --- | --- | --- |
| D01 | Reported 30 Sep 2026 | Individual execution with advisor supervision | Student's report of advisor discussion | Reported agreement; no company access implied |
| D02 | 30 Sep 2026 | Physics/twin/profile study is primary; compact prediction study is secondary | Revised execution baseline, RQ1-RQ3 | Current student baseline |
| D03 | 30 Sep 2026 | GitHub is the public progress and report area | Student explicitly selected public access | Implemented; company material remains permission dependent |
| D04 | 7 Oct 2026 | Use Onshape for a simplified parametric assembly: chassis, two drive wheels, caster fork and caster wheel. Reuse company CAD if supplied. | Student explicitly accepted Onshape and requested this direction be locked | Locked working baseline; actual Arche dimensions remain unverified |
| D05 | 7 Oct 2026 | MATLAB is the primary modelling/analysis environment; Gazebo is a bounded integration demonstrator. Start preparing both before the visit; use sequential SI JSON/CSV replay on dual-boot installations. Continuous coupling is not a prerequisite. | Student-approved discussion, coordinated chat and [pre-visit roadmap](pre-visit-roadmap-2026-10-07.md) | Locked baseline; Windows MATLAB/Simulink/Simscape/Multibody integrator test passed; Ubuntu Gazebo runtime unverified |
| D06 | 7 Oct 2026 | Complete pre-visit preparation by Friday 9 Oct, 11:00 Europe/Istanbul; freeze the demonstration by 09:15. Use provisional parameters with explicit provenance. | Deadline stated directly by the student | Preparation deadline fixed; no company booking or physical validation implied |
| D07 | 7 Oct 2026 | Build a readable student-owned Simulink starter: M0 ideal drive + caster kinematics; M1 calibrated drive; M2 same drive plus caster forces. Reuse papers/examples as references, not a copied full model. | Student instructions in **Değerlendir caster digital twin yol**, reconciled under explicit cross-chat coordination authority | M0 ran six scenarios with 32/32 numerical checks passing. The synthetic torque-driven planar M2 passed 57/57 numerical checks on Windows; M1 drive calibration and robot validation still require measured data |
| D08 | 7 Oct 2026 | Implement a synthetic force-coupled planar M2 with independent wheel torques, body/wheel/caster inertia, passive contact and explicit COM. Preserve M0 as the kinematic reference. Refine the existing Onshape geometry using the student's light-metal/charcoal/orange industrial reference; keep its four revolute axes and shared geometry. | Student explicitly requested the dynamic corrections and reference-based CAD improvements in this chat | CAD V3 saved: five solids/five instances/four mates; caster swivel and roll each ran 0–360 degrees; trail 50→60→50 mm regenerated. M2 ran twelve scenarios with 57/57 numerical checks passing, exit 0. No measured robot calibration or 3-D contact/overturning validation |

| D09 | 7 Oct 2026 | Restore the original simple CAD form; retain only colour changes and the functional assembly. The student rejected the detailed industrial revision and explicitly requested no chamfers. | Direct student instruction in this chat; supersedes the CAD appearance/geometry portion of D08, not the M2 dynamics | V1 geometry restored exactly except appearances; five instances/four revolute mates inspected with offsets and limits disabled; native caster swivel and roll each completed 0–360 degrees. No manufacturing hardware or collision certification implied |

| D10 | 7 Oct 2026 | Preserve the student’s manual body, wheel and caster-holder styling; match the other wheel and add separate concept mounting hardware. | Direct student instruction in this chat; V5 protects the manual model, V7 records the revised assembly | 24 solids/instances; four revolute mates plus five rigid Groups; all four native 0–360 degree animations completed. Final regeneration has no notices and nominal-pose interference check reports none. Motor coupling, selected bearings, fits, threads, strength and physical validation remain pending |

G1-G6 have not passed. Record each gate outcome here with its evidence, reviewer, limitations and next action. Negative results and reduced-scope decisions remain visible.
