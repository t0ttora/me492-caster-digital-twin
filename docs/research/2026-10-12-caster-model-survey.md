# Survey of caster physics models

I compared eight published models and code bases that claim to simulate a caster, checked what each one really computes, and chose the route for the Python model.

Research date: 12 October 2026. Source inspection only; no simulation was run for this survey.

## What counts as a caster model

A mechanically meaningful swivel caster has a vertical swivel joint, a wheel rolling joint, nonzero trail between pivot and wheel axle, mass/inertia and wheel–ground contact. At the simplest level, rolling constraints determine angle evolution. At the dynamic level, forces, resistance and inertial reactions must feed back into chassis acceleration and motor demand.

| Level | Input → calculated result | What it can answer |
| --- | --- | --- |
| Kinematic caster | Actual/prescribed base twist → caster angle and roll rate | Alignment time/direction under assumed rolling; not extra motor torque or slip-induced path error |
| Constrained multibody dynamics | Generalized torque/force → acceleration and motion with rolling constraints | Inertial coupling; contact reactions under idealized no-slip assumptions |
| Contact-aware dynamics | Wheel torque/identified drive response → wheel slip, ground forces, swivel/chassis acceleration | Surface/load-dependent disturbances and actuator demand, within the contact model's calibration |
| Compliant caster/shimmy | Structural/tyre/contact states and excitation → vibration/stability | Requires additional measured stiffness, damping and tyre relaxation; not guaranteed by a rigid-body caster |

A ball caster is a valid support mechanism for some robots, but it is not an offset swivel caster. A fixed low-friction sphere has no independent caster steering state. A freely rotating sphere with a ball joint still does not supply the trail/fork geometry of a swivel caster. A mesh named `caster` is insufficient evidence.

This review distinguishes original author models, author/vendor code and third-party student examples. “Source available” below does not mean executed successfully in this task. Absence of public code means none was verified in the targeted search, not proof that no private or unindexed implementation exists.

## Eight strongest model/code routes

These are eight relevant routes, not eight interchangeable ready-to-run Python packages. Source/licence availability is a selection criterion alongside physics.

| ID | Model / primary source | Actual availability and evidence | Best use / principal limit |
| --- | --- | --- | --- |
| C1 | Schröder, Lenord & Lange, **Enhanced Motion Control of a Self-Driving Vehicle Using Modelica, FMI and ROS**, 2019; DOI 10.3384/ecp19157441. [Full paper](https://2019.international.conference.modelica.org/proceedings/html/papers/Modelica2019paper4B2.pdf) | Original planar plant and control study: wheel slip/traction, normal loads, torque-driven wheels, caster trail/swivel, bore friction including stiction and motor torque limits. Physical ActiveShuttle DevKit control experiments are reported. The paper's complete `SelfDrivingVehicles` library/plant FMU was not found as a verified public package. | Closest physics/control reference. Public FMI adapter is integration infrastructure, not the missing plant. Paper explicitly makes no real-time requirement for its plant simulation. |
| C2 | Wu et al., **Steering-angle computation for the multibody modelling of differential-driving mobile robots with a caster**, 2018; DOI 10.1177/1729881418820166. [Publisher](https://journals.sagepub.com/doi/10.1177/1729881418820166), [institutional full text](https://escholarship.mcgill.ca/downloads/fj2366747?locale=en) | Original multibody/inertial modelling and caster steering computation for the matching topology. The primary indexed text and prior local reference record were inspected; fresh institutional download returned 403. No author Python/MATLAB implementation was verified. | Useful constrained-dynamics derivation and with/without-caster reasoning. Do not assign detailed slip/bore-friction laws or physical validation to it without full-text confirmation. |
| C3 | Trojnacki, **Dynamics Model of a Three-Wheeled Mobile Robot Taking into Account Slip of Wheels**, 2017; first online 2016; DOI 10.1007/978-3-319-48923-0_41. [Publisher abstract](https://link.springer.com/chapter/10.1007/978-3-319-48923-0_41) | Publisher confirms two driven wheels plus caster, tyre friction/rolling resistance/slip and an electromechanical servomotor model. Full chapter, exact input equation, validation details and executable source were not accessed. | Particularly relevant motor/contact lead; not an implementation-ready recommendation or an assumed voltage-input model. Use university access if this extra actuation model becomes necessary. |
| C4 | Arrizabalaga et al., **A caster-wheel-aware MPC-based motion planner for mobile robotics**, ICAR 2021; DOI 10.1109/ICAR53236.2021.9659478. [Author full text](https://arxiv.org/html/2110.05604v1) | Original caster kinematics, observer and differentiable caster penalty in NMPC; real intralogistics experiments. Base motion takes `v, omega`; caster equations assume no slip. Paper reports CasADi/IPOPT implementation; a complete public author implementation was not verified. | Good low-cost observer/planner baseline. It does not replace a torque/contact plant predicting deviations from ideal commanded motion. |
| C5 | MathWorks **Caster_4_Whl** and **Caster_4_Whl_Hill**, legacy Contact Forces Library. [Repository](https://github.com/mathworks/Simscape-Multibody-Contact-Forces-Library), [model file](https://github.com/mathworks/Simscape-Multibody-Contact-Forces-Library/blob/master/Examples/3D/Caster_4_Whl/Caster_4_Whl.slx) | Vendor model files exist in the local source snapshot; SLX XML was inspected again. Two torque-driven wheels and two passive swivel casters, wheel roll joints and contact blocks. Swivel is `NoTorque` / `ComputedMotion`, with zero spring stiffness and damping. | Most concrete assembled mechanical source; simulation runtime was not checked here. Point/sphere contact is a numerical wheel-contact approximation, not a validated finite-patch bore/shimmy law. Vendor licence restricts derivatives to MathWorks products. |
| C6 | Toronto Robotics Club **Gazebo_caster_sample**. [Repository](https://github.com/Toronto-Robotics-club/Gazebo_caster_sample), [inspected Xacro](https://github.com/Toronto-Robotics-club/Gazebo_caster_sample/blob/6d44bf4b27605e7a66ae26fb170d5fe2e697cdff/jimmy_description/urdf/jimmy.xacro) | Actual independent z-swivel and y-roll joints with a 0.037 m wheel offset; inertial/contact geometry and drive commands. Author documents Gazebo 7.16, ROS Kinetic, Ubuntu 16.04. Source exists; no physical validation or current-stack execution was established. | Reuse topology as a reference, not a calibrated contact law or drop-in Jazzy/Harmonic project. Package licence literally says `TODO`; copying/distribution permission is unresolved. |
| C7 | **nuric_wheelchair_model_02**, Python dynamics + UKF. [Project](https://github.com/patilnabhi/nuric_wheelchair_model_02), [actual model code](https://raw.githubusercontent.com/patilnabhi/nuric_wheelchair_model_02/master/src/ukf_wheelchair.py) | Seven-state chassis/caster update and RK4 helper are present. However the inspected source contains `ef omegas` rather than `def`, scales gravity as `9.81/50`, uses hard-coded force approximations, and the predictor does not consume the published candidate twist/drive torque. ROS 1 script publishes commands on construction. | Concrete Python reference to understand state/observer structure; reject as a runnable, command-conditioned physical predictor. No licence grant, unit justification, benchmark or physical validation was established. Do not run it on a robot. |
| C8 | DLR **PlanarMechanics 1.7.0**, open Modelica components. [Repository](https://github.com/dzimmer/PlanarMechanics), [tagged wheel source](https://raw.githubusercontent.com/dzimmer/PlanarMechanics/v1.7.0/PlanarMechanics/VehicleComponents/Wheels/SlipBasedWheelJoint.mo), [wheel docs](https://build.openmodelica.org/Documentation/PlanarMechanics.VehicleComponents.Wheels.html) | Actual reusable planar bodies/joints/wheel code under BSD-3-Clause; release 1.7.0 dated 3 July 2026. Slip-based wheel exposes normal load, longitudinal/lateral slip and friction parameters; wheel element is mass-free, so wheel/fork inertia must be composed explicitly. | Best unrestricted public physics-component starting point. It is the basis used by C1, but does not prove Bosch's added bore/stiction model or a complete caster robot is included. Not native Python. |

## State, action and physics comparison

Symbols: Y = explicitly evidenced; A = requires assembly/configuration; U = not established at inspected depth; N = absent from the inspected model or not its purpose. “Inertia” refers to relevant multibody coupling, not merely a mass number in a visual file.

| Route | State / actual input contract | Trail + swivel/roll | Inertia | Bearing resistance | Finite-patch bore torque | Slip/contact | Loads / ground |
| --- | --- | --- | --- | --- | --- | --- | --- |
| C1 Bosch plant | Planar chassis and wheel/caster states; driven-wheel torque N·m. Control path also consumes velocity requests. | Y | Y, planar | Revolute joint; separate measured bearing law U | Y, stiction-aware | Y, limited traction | Normal-load block; flat plane/slow-acceleration assumptions |
| C2 Wu | Chassis/bracket/wheel multibody state and steering computation; generalized actuation/control level; exact native implementation unavailable | Y | Y | U | U | Constrained model; calibrated slip law U | Plane; detailed load/contact implementation U |
| C3 Trojnacki | Robot/wheel/servo states; exact electrical/torque input and order U because only abstract inspected | Y in topology; explicit state details U | Dynamic model, exact terms U | U | U | Y, tyre slip/friction/rolling resistance | Tyre–ground contact; detailed load law U |
| C4 caster MPC | Base `x,y,yaw` and caster orientation/rolling state; `v` m/s, `omega` rad/s; NMPC accelerations as controls | Y | N as a full torque/contact plant | N | Penalty/proxy; not a complete contact force law | No-slip caster kinematics | Planar; no compliant terrain plant |
| C5 MathWorks | Multibody positions/velocities; rear torque actuation; caster passive | Y | Y | Swivel damping/stiffness zero in inspected configuration | Not established | Generic contact blocks; calibration needed | Contact-based 3D geometry; hill model exists |
| C6 Toronto | Physics-engine base/joint states; `/cmd_vel` m/s and rad/s through drive plugin | Y | Y in URDF/engine | Joint setting exists, calibration U | No verified explicit caster bore law | Engine contact/friction | Ground collision + gravity; no measured tyre model |
| C7 Python wheelchair | `[yaw_rate, signed_speed, signed_y, x, yaw, casterL, casterR]`; derivative driven by hard-coded force approximations | Y in angle equations | Simplified chassis mass/yaw inertia | N in inspected predictor | N | Fixed `mu*N` force approximation; no wheel-slip states | Fixed load fractions; gravity scaling unresolved |
| C8 PlanarMechanics | Modelica body/frame/roll states, rotational torque connectors; wheel `dynamicLoad` in N | A via revolute + trail offset + wheel | A, external body/rotor | A via friction/damping element | Requires a validated extension | Y for slip wheel component | Planar; normal load supplied by assembly |

The matrices deliberately leave uncertain cells uncertain. C3's abstract does not justify claiming every desired caster effect. C5/C6 contact solvers can calculate forces once configured; they do not make their coefficients identified or their finite-patch moments realistic.

### Why the kinematic baseline cannot answer the entire question

For a caster pivot whose instantaneous velocity expressed in the caster rolling frame is `(v_parallel, v_perp)`, rolling without lateral slip leads to a swivel-rate relation proportional to `v_perp / trail`, with a body-yaw correction depending on the chosen angle convention. This describes how the wheel aligns when chassis motion is known. It does not tell how much chassis motion occurs when the motors struggle against caster resistance.

To answer that second question, applied axle torque must first interact with wheel rotation, contact forces, caster swivel/roll inertia and chassis dynamics. A model that forces the base to follow the requested twist exactly cannot independently discover a tracking error caused by caster torque. The motor speed servo can hide or amplify the effect; the actual drive interface must be identified.

## Code availability, maintenance and licences

| Source | Inspected revision / maintenance evidence | Licence and execution boundary |
| --- | --- | --- |
| PlanarMechanics | Tagged `v1.7.0`, 3 July 2026; tagged wheel source verified; release SHA not obtained | BSD-3-Clause; Modelica, with OpenModelica compatibility stated by author. No model compiled here. |
| Bosch `fmi_adapter` | Current `rolling` README inspected; ROS 1 retained in `melodic_and_noetic`; exact current HEAD unavailable | Apache-2.0; FMI 2 real-valued interfaces; README says not production-ready. No caster plant/FMU verified in it. [Source](https://github.com/boschresearch/fmi_adapter) |
| MathWorks Contact Forces Library | Local reviewed snapshot `0c7768fe4752b26bdd5040ad6ad3db67f4326001`; this is not asserted as current HEAD | Licence clause 3 permits software/derivatives solely with MathWorks products/services. Do not translate vendor library source into a general Python package on assumed Apache/MIT terms. [Licence](https://github.com/mathworks/Simscape-Multibody-Contact-Forces-Library/blob/master/LICENSE.md) |
| Toronto caster sample | Inspected `6d44bf4b27605e7a66ae26fb170d5fe2e697cdff`; legacy version requirements documented; current HEAD not verified | `jimmy_description/package.xml` says `TODO` for licence. Source visibility is not redistribution permission. [Package manifest](https://raw.githubusercontent.com/Toronto-Robotics-club/Gazebo_caster_sample/6d44bf4b27605e7a66ae26fb170d5fe2e697cdff/jimmy_description/package.xml) |
| Python wheelchair example | Moving `master` source inspected on research date; exact SHA/current maintenance unavailable | Licence grant not verified; source has a concrete syntax error. Source inspection is not a runnable check. |
| C1–C4 papers | Original publication/author preprint; no complete author-code release verified | Paper access does not automatically license copied executable code. Derive/cite equations and inspect any future source package's own terms. |

Latest-commit API requests were attempted but inaccessible through the research tool; no exact current HEAD is invented. Existing local snapshot identifiers are labelled as such. Repository activity/star counts were not used as proof of maintained compatibility. No old Gazebo binary was downloaded to satisfy a legacy example.

For Python integration, a Modelica model could eventually be compiled/exported as an FMU and called from another runtime, but this adds a model compiler, generated binary and FMI lifecycle. `fmi_adapter` wraps an existing FMU—it cannot generate missing caster mechanics. This route is worth considering if a complete validated Modelica assembly is already available; it is not automatically simpler than the local numerical kernel.

## False matches and additional relevant research

| Lead | Assessment and primary evidence |
| --- | --- |
| Gazebo Harmonic “Building your own robot” | Official model uses spherical support with a ball joint. No offset fork/swivel/roll geometry. Good simulator tutorial, excluded as a swivel-caster physics model. [Tutorial](https://gazebosim.org/docs/harmonic/building_robot/) |
| `karthik0497/ros2-amr-simulation` | Advertises Jazzy/Harmonic but inspected wheel code fixes the support sphere to the chassis. No independent caster state. [Repository/source](https://github.com/karthik0497/ros2-amr-simulation) |
| Hello Robot Stretch MuJoCo | Author's contribution notes explicitly say caster contact is a frictionless ball. Useful robot simulation, excluded for actual caster trail dynamics. [Author notes](https://github.com/hello-robot/stretch_mujoco/blob/main/docs/contributing.md) |
| Siwek et al., 2023, PMC9865440; DOI 10.3390/ma16020683 | Physical TurtleBot2 drive identification is useful for command/plant calibration, but the inspected dynamics do not establish independent caster angle/inertia/bore states. Do not mistake drive identification for a complete caster plant. [Primary article](https://pmc.ncbi.nlm.nih.gov/articles/PMC9865440/) |
| Torres et al., ACC 2014; DOI 10.1109/ACC.2014.6859308 | Slip/traction lead. Publisher access was blocked; an author-uploaded abstract identifies ball-type support casters. This is not evidence of an offset swivel-caster model; full primary method/code remains unverified. [Publisher record](https://doi.org/10.1109/ACC.2014.6859308) |
| Jaswin & Indrawanto, 2020 | Kalker linear/simplified rolling-contact simulation of a steerable-wheel robot. Relevant slip-force theory; different topology, no verified ready passive-caster package or physical validation. [Author preprint](https://arxiv.org/abs/2011.01066) |
| Montazerijouybari, 2022 master's thesis | Local thesis discusses differential drive/free casters, load/COM and Simscape contact; useful assembly reference. No complete downloadable executable project or real-robot validation established here. [Institutional thesis](https://publications.polymtl.ca/10216/) |
| Ioi et al., 2015; DOI 10.7763/IJMMM.2015.V3.173 | Caster shimmy mechanics/test rig, not a whole differential-drive robot model. Use only if measured oscillations justify compliance/stability scope. [Publisher paper](https://www.ijmmm.org/vol3/173-M0031.pdf) |
| MSC caster-aware AMR, 2026 | Author page is a current-control lead, not a verified ready physics implementation. Manuscript/code completeness was not established in this pass. [Author page](https://jeonghyeoklim.github.io/projects/caster-aware-amr.html) |
| MRPT MVSim | Real vehicle simulator with Python API and `differential_3_wheels`, but inspected docs alone do not establish a passive swivel-state/inertia/trail/bore implementation. Source endpoint failed; do not count it as confirmed caster dynamics. [Docs](https://mvsimulator.readthedocs.io/en/stable/world_vehicles.html), [author repository](https://github.com/MRPT/mvsim) |

These exclusions are important: replacing the caster with a ball removes the very phenomenon under investigation. They do not imply that those simulators/projects are generally poor choices for navigation.

## MuJoCo, PyBullet and Chrono: engines versus a supplied model

[MuJoCo](https://github.com/google-deepmind/mujoco), [Bullet/PyBullet](https://github.com/bulletphysics/bullet3) and [Project Chrono](https://github.com/projectchrono/chrono) are available general dynamics engines, not proof that a validated ready Arche caster model exists inside them. This review inspected their official repository descriptions; only MuJoCo received a focused API/contact review. It does not claim equivalent caster accuracy or performance between the engines.

MuJoCo is a practical Python-accessible alternative when an independent articulated/contact model is needed. Its C-backed Python API advances physics without needing a ROS graph or viewer. An actual caster assembly would require a passive vertical hinge, offset fork/trail, passive wheel hinge, masses/inertias, wheel collision/contact and the verified drive actuator convention. Its documented joint damping/friction loss and contact torsional/rolling friction can represent resistance mechanisms, but coefficients need calibration; tyre relaxation/shimmy does not follow automatically. Code is Apache-2.0. [Python API](https://mujoco.readthedocs.io/en/stable/python.html), [joint/contact reference](https://mujoco.readthedocs.io/en/stable/XMLreference.html).

Context7 resolved `/google-deepmind/mujoco` and confirmed actuator/contact API capabilities. These capabilities are not an executed caster example. A configured torque motor, velocity servo and direct body-twist override are physically different inputs. Use the appropriate one and retain actuator dynamics. Do not introduce a new graphics/learning framework to run a handful of short-horizon rollouts.

For an onboard Linux computer, a headless engine is plausible. For a microcontroller with little memory, a small numerical model or generated C is a different design route. Neither target is identified in the current project; “embedded” cannot be used as a verified performance claim.

## Compare the existing M2 fairly before changing environments

The SLX presentation is much larger than the physics core. Eight directly inspected files—geometry, support loads, slip, friction, generalized forces, mass terms, motion derivative and energy/power—total **98 source lines including comments/blank lines**. That count excludes configuration validation, integration, initial-state/command handling, verification and reporting; a complete safe port is not a 98-line promise.

M2's mechanical flow is understandable independently of Simulink:

```text
applied left/right axle torque in N·m
  -> wheel acceleration and wheel/contact slip
  -> ground forces + bearing/bore resistance
  -> coupled chassis/caster/wheel acceleration
  -> integrate state over time
  -> axle-origin pose, yaw, wheel rates and caster angle
```

Its essential solve is `M(state) * acceleration = generalized_force - bias`, a seven-velocity system. Caster contact force and swivel inertia react back on the chassis. This is substantially different from prescribing ideal base motion and merely animating caster angle.

| Existing phase | Meaning for a Python comparison |
| --- | --- |
| M0 | Ideal base/caster kinematics: useful reference, not a torque/contact predictor |
| M1 intended drive calibration | Identify the real motor/servo response; measured data still required |
| M2 current synthetic planar dynamics | Existing coupled torque/contact kernel to reuse and compare; parameters are provisional |
| Compliance/shimmy/3D terrain extension | Add only after physical evidence requires it; not a prerequisite for the initial planar predictor |

M2 has quasi-static loads, smooth phenomenological slip/contact saturation, explicit swivel bearing resistance and bore resistance sharing a contact limit. It does not implement Kalker/FASTSIM, Bosch's exact hybrid stiction law, a measured motor electrical model, tyre relaxation or tipping/impact dynamics. Its recorded numerical checks do not validate those missing physical effects.

The canonical origin A is the drive-axle midpoint; integration uses body COM B. Preserve `A_world = B_world - R(yaw)*body_com_xy`, body-relative caster angle versus world angle, angular signs, SI units and command zero-order hold. The input is wheel-axle torque, not voltage, current, pre-gearbox motor torque, wheel speed or body twist. A speed-controlled robot needs its identified servo/actuator model before an honest M2 comparison.

## Minimal physically meaningful Python recommendation

**First choice for this workspace:** a bounded port of the existing M2 numerical kernels, with an explicit parameter/input/state contract and one integrator. The equations already exist; avoid rebuilding the same model in a large new simulator solely because the block diagram is hard to read. Use published C1/C2 as external conceptual checks rather than silently claiming an exact replication. This choice reduces new code, preserves provenance and gives direct access to forces, caster state and uncertainty.

**Best independently reusable public components:** PlanarMechanics 1.7.0. Its permissive source and transparent wheel/joint equations are stronger reuse evidence than a paper-only model or a broken student repository. It requires an assembled caster/drive/load model and a Modelica toolchain, so select it if that infrastructure is already useful; do not assume it supplies the complete Bosch plant.

**Best separate articulated-engine route:** a small headless MuJoCo assembly with actual caster hinges/trail. Use it as an independent contact/model comparison or when 3D body/contact effects become necessary. It remains a model to configure/calibrate, not a ready validated caster package found in this search. Keep Gazebo for the already planned ROS integration role if that is the actual platform's interface; do not add ROS/Gazebo to an embedded numerical predictor unnecessarily.

### A future port should pass four evidence gates

1. **Equation and contract parity.** Match existing derivative outputs at representative states/torques before integrating. Preserve parameter validation, positive normal-load checks, inertia coupling and friction signs; do not replace a matrix solve with arbitrary fixed accelerations.
2. **Numerical parity.** Replay the same initial states, commands and parameters against available M2 CSVs, including reversal/misaligned start/passive coast. Test step-size convergence and energy/passivity. Agreement proves a port of the synthetic model, not reality.
3. **Actuator and physical calibration.** Obtain identified speed/torque response, mass/geometry/load, synchronized encoders/IMU/caster observations and independent pose. Fit only identifiable parameters; retain held-out sessions/surfaces. Do not use simulator true caster/friction as online hardware input.
4. **Target runtime and useful prediction.** Measure complete 0.5-second rollouts, not one derivative. Include state alignment, queued commands, uncertainty samples, p50/p95/p99 latency and memory. If too costly, reduce a validated model or fit a small surrogate; do not assume Python or C-backed physics is automatically fast enough.

This is a proposed selection/verification route, not authorization to implement. Existing MATLAB files remain valuable as a reference even if Python becomes the preferred interface.

## Compute complexity and physical-validation boundaries

No reproducible caster-plant onboard benchmark was obtained from C1–C8. C4 reports a 2-second NMPC horizon at 20 Hz in its own robot study, which is planner evidence, not an M2/MuJoCo simulation timing. C7's `rate=50` is a requested ROS loop, not a measured 50 Hz performance result; its source cannot parse as inspected. C1 explicitly excludes a real-time plant requirement. No millisecond promise is justified for Arche.

For the current fixed-step M2 setting, a 0.5-second horizon / 0.0005-second step is 1,000 steps. Classical RK4 evaluates derivatives four times per step; an ensemble multiplies that work by its sample count. A 7×7 solve inside a derivative is small, but thousands of steps, Python calls and uncertainty samples can still dominate. An event-triggered predictor on new commands or deteriorating state may cost less than recomputing every control tick; validate whether skipped updates miss caster transients.

Contact-engine cost additionally depends on contact count, constraints, iteration settings, penetration regularization and collision geometry. A headless primitive model can avoid rendering/mesh overhead, but this is a design rationale, not a measured performance guarantee. Never optimize away calibration, input checks, deadline handling or the independent robot watchdog.

Real calibration must distinguish swivel bearing friction from ground bore friction, normal-load/payload changes, rolling resistance, longitudinal/lateral slip and motor response. Do not fit all of them from yaw alone. Without torque sensing or calibrated current-to-torque conversion, commanded torque cannot validate actual torque. Without current **and** voltage/power calibration, mechanical work cannot establish electrical energy saving.

A rigid planar model supports smooth indoor surface studies within its envelope. Flexible-tyre/fork shimmy, rough 3D terrain, wheel unloading, tipping and impacts require additional states/contact/compliance and separate measurements. Caster oscillation in a simulation can be a numerical artifact; an animation is not shimmy validation.

## Source audit and completion record

| Evidence | What was read / confidence boundary |
| --- | --- |
| C1 | Primary full paper, relevant plant/control sections, plus existing local A05 text; original full plant code not located |
| C2 | Primary institutional indexed text and local bibliographic review; fresh institutional PDF blocked; no new full-text/code claim |
| C3 | Original publisher abstract/metadata only; detailed equations/validation unknown |
| C4 | Original full preprint sections III–V and local A04 text; kinematic assumptions explicitly checked |
| C5 | Existing local vendor source snapshot, SLX joint XML and actual licence; no MATLAB opening/run |
| C6 | Pinned actual joint Xacro, package licence and author launch requirements; no simulation run |
| C7 | Actual raw Python model and RK4 helper, project README; concrete code/units/input defects observed; no runtime invoked |
| C8 | Author release/licence, tagged slip-wheel source and generated component docs; full robot assembly not supplied |
| Engines | MuJoCo official Python/XML docs + Context7; Bullet/Chrono repository descriptions only; no engine or model installed |

Unverified risk: no ready, calibrated, command-conditioned embedded Python caster package was established; target runtime and physical prediction accuracy require later measurements.
