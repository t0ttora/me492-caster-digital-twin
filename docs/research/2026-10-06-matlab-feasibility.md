# MATLAB and Simulink feasibility

I checked whether the caster-aware twin could be built in MATLAB and Simscape, which published models come closest and what has to be measured first.

Research date: 6 October 2026. Published as written before the build; sections on the local computer and the visit requests are left out.

**Decision: technically feasible, with conditional execution readiness.** Use MATLAB for analysis and parameter estimation, Simulink/Simscape Multibody for a bounded mechanical model, and the existing ROS 2/Gazebo direction for robot integration. Begin with one executable mechanical model and recorded-data comparison. Do not make two continuously coupled physics engines a prerequisite.

This is a targeted literature and source-code review, not a systematic review or an experimentally validated digital twin. Generic model parameters must be labelled synthetic.

## The closest research, ranked by purpose

| Reference | What was verified | Role in this project | Reproduction limit |
| --- | --- | --- | --- |
| [1] Wu et al., 2018 | Full multibody differential-drive model includes caster wheel/fork; steering-angle estimation and with/without-caster simulations | Mechanical equations and the case for including caster inertia | Paper and full text verified; downloadable MATLAB/Simulink implementation not verified |
| [2] Arrizabalaga et al., ICAR 2021 | Caster-aware planning term and state estimator; experiments on ActiveShuttle | Trajectory-planning reference closest to the research question | Implementation reported as CasADi/IPOPT, not a supplied `.slx` |
| [3] Schröder et al., 2019 | Bore-friction/stiction model, path filter, FMI-to-ROS integration and prototype tests | Low-speed turn and reversal resistance; useful simpler control baseline | Modelica/FMI/ROS, not MATLAB; plant section explicitly lacks measurement-based model validation |
| [4] Ioi et al., 2015 | Caster shimmy test rig, Newton–Euler model, fork compliance and measured friction parameters | Caster-level identification and measurement requirements | Equations and experiments available; executable Simulink package not verified |
| [5] Beregi et al., 2019 | Elastic tyre, sticking/sliding and distributed contact delay; nonlinear and experimental analysis | Distinguish true shimmy from ordinary swivel realignment | Requires a specialised tyre/contact model; much more than a rigid-wheel demo |
| [6] Badia Torres et al., 2024 | Passive caster included in offset-differential robot; MATLAB simulations and physical trials | Additional evidence that MATLAB can handle coupled caster dynamics | Extra actuated platform axis differs from a conventional differential-drive AMR |

**Interpretation.** [1] is the mechanical modelling starting point; [2] motivates a later planner extension; [3] makes bore resistance and motor limits explicit. [4–5] justify a separate shimmy investigation only if measurements support it. [6] demonstrates MATLAB use, but its platform must not be presented as mechanically identical to Arche.

For [2], the paper reports a 2 s prediction horizon, a 20 Hz controller, and an ActiveShuttle experiment. These are that study's choices, not an adequate sampling prescription for a different robot or a shimmy experiment. The observer is a candidate for adaptation, not evidence that Arche can dispense with angle validation. [Paper, Sections III–V](https://arxiv.org/pdf/2110.05604).

For [3], distinguish successful physical controller tests from a calibrated physical twin: Section 2.3 explicitly says the plant was not validated against real measurements. Also, the reported path filter alters commanded motion. Any adoption must preserve route constraints and collision margins. [Full paper, Sections 2.2–2.3 and 5](https://2019.international.conference.modelica.org/proceedings/html/papers/Modelica2019paper4B2.pdf).

## Actual MATLAB/Simulink projects found

### Official caster model: first execution candidate

The [MathWorks Simscape Multibody Contact Forces Library](https://github.com/mathworks/Simscape-Multibody-Contact-Forces-Library) contains:

| File | Source inspection | Practical use |
| --- | --- | --- |
| `Examples/3D/Caster_4_Whl/Caster_4_Whl.slx` | Four wheel revolute joints, two front caster swivel joints; rear wheels accept torque inputs | Closest ready mechanical starting point |
| `Examples/3D/Caster_4_Whl/Caster_4_Whl_Hill.slx` | Actual model file verified and XML parsed | Later slope/contact extension; keep outside first flat-ground acceptance |
| `Examples/3D/Robot_2_Whl/Robot_2_Whl.slx` | Two drive-wheel revolute joints; sphere-plane contacts at wheels and bumpers | Differential-drive/contact reference; no caster swivel joint was found |

**Specific limitations of the inspected caster example:** the swivel joints use `NoTorque` and `ComputedMotion`; spring stiffness and damping are zero. Contacts reference the older `Contact_Forces_Lib/3D/Sphere to Plane Force` library. Those settings make it a useful passive-caster example, not a calibrated representation of bearing resistance, finite tyre contact-patch bore torque or shimmy. Geometry and load distribution must be changed to match Arche. Angle/torque logging and initial caster orientations must be exposed for experiments.

The complete source snapshot was downloaded without executing its code, with licences and project files retained. Snapshot commit: `0c7768fe4752b26bdd5040ad6ad3db67f4326001`. Archive integrity, model ZIP integrity and XML structure were checked. **Runtime compatibility remains pending.** The README documents versions through R2024b; newer MATLAB releases require an actual opening/compilation test. Do not confuse repository maintenance dates with tested compatibility.

The source licence permits use with MathWorks products and requires retaining its notices; it is not an unrestricted licence for translating the library into another simulator.

### Ready playground versus matching mechanical model

The official [Robotics Playground](https://github.com/mathworks-robotics/robotics-playground) supplies MATLAB/Simulink virtual environments for driving, navigation and obstacle interactions. Source inspection at commit `25bb0a0700dac935c1fd9cdd7c1da1f60ba10e5f` found Left Wheel and Right Wheel blocks in `lib/Resources/RP_Simulator_Components.slx`; a separate caster swivel joint was not verified in that inspected component library. Treat it as an educational/control playground, not a validated caster plant. It was not installed or executed.

**A mechanically matching published Simscape model was found:** Khadr and Houidi [7] use two differential-drive wheels plus one rear caster. Section 2.2 explicitly separates the chassis-to-caster-clamp swivel and caster-wheel rotation joints. Section 2.3 uses the same Sphere to Plane Force library family as the downloaded MathWorks examples, and Section 3 applies PI wheel-speed control through torque inputs. The paper provides diagrams and inertial/contact parameters. Its conclusion explicitly leaves experimental validation to future work; downloadable CAD/SLX source was not verified. [Publisher PDF](https://www.ojs.arqiipubl.com/index.php/AMS_Journal/article/download/1383/251/3909).

**Recommendation:** use the downloaded official caster project as the executable-source candidate, adapt it to two drive wheels and one caster, and use [7] to check the joint/control architecture. Use Robotics Playground only if an educational navigation environment is itself needed. Compilation and runtime tests remain pending on a licensed MATLAB host.

### Native contact examples: preferred building blocks for new work

The separate official [Spatial Contact Force Examples repository](https://github.com/mathworks/Spatial-Contact-Force-Examples-Simscape-Multibody) has release-specific packages, including R2025a, R2025b and R2026a. Its current inspected tree contains `Multibody_Contact_Force_Examples.prj`; use the actual file rather than the differently named project in the README. It provides contact/terrain examples, not a verified ready caster-aware AMR. [Repository releases](https://github.com/mathworks/Spatial-Contact-Force-Examples-Simscape-Multibody/releases).

The native [Spatial Contact Force block](https://www.mathworks.com/help/sm/ref/spatialcontactforce.html) supports normal penalty contact, smooth stick-slip friction and user-provided force laws. This avoids adopting an extra contact library when building a new model. However, tangential force at a contact point does not by itself establish accurate finite-patch twisting resistance. Contact moments about a reference frame and physical bore friction are distinct. Add or validate a torsional contact law only when required by the measurement target; do not count the same resistance twice. A rigid wheel/contact model also does not automatically reproduce tyre relaxation or fork-compliance shimmy.

### What to avoid treating as a caster model

MathWorks' [differentialDriveKinematics](https://www.mathworks.com/help/robotics/ref/differentialdrivekinematics.html) is useful for the ideal baseline. Its `[x,y,theta]` state and wheel-speed inputs do not include caster inertia, swivel friction or contact-patch dynamics. Navigation demos and virtual-caster swarm coordination models are not substitutes for the mechanical phenomenon under study.

The inspected sources did not establish a single turnkey package combining Arche geometry, calibrated passive-caster dynamics, Simulink control and modern Gazebo synchronization. The verified official caster `.slx` is the shortest credible starting point, with a clearly bounded adaptation.

## Software architecture and licence feasibility

| Stage | Minimum practical tools | What is optional |
| --- | --- | --- |
| Numerical model and CSV comparison | MATLAB | Simulink and robotics toolboxes are unnecessary for a handwritten ODE baseline |
| Block-diagram model | MATLAB + Simulink | Simscape if equations are implemented directly |
| Mechanical multibody/contact model | MATLAB + Simulink + Simscape + Simscape Multibody | Electrical/motor detail only if it answers the experiment |
| Live ROS 2 or native ROS bag analysis | ROS Toolbox in addition to the chosen modelling stack | Robotics System Toolbox for algorithms; not a substitute for ROS Toolbox |
| Optimisation | Existing MATLAB facilities or available optimisation toolbox | MPC Toolbox only if adopting its workflow; an MPC idea does not inherently require it |
| Generated deployed ROS nodes | MATLAB Coder or Simulink Coder as applicable | Deployment is outside the pre-visit milestone |

Installed products and licence availability are separate checks. Verify `version`, `ver`, and the relevant licence checkout on the actual MATLAB host. University entitlement and company licences were not assumed.

**Recommended first architecture:** one physics plant in Simscape, MATLAB analysis of saved experiments, and later a ROS-facing Gazebo model with matching mechanical parameters. Shared parameter tables and replayed inputs provide comparison without first engineering a distributed solver.

For modern integration use:

```text
MATLAB / Simulink + ROS Toolbox
              ↕ ROS 2 topics
         ROS 2 Jazzy + ros_gz
              ↕ Gazebo Transport
           Gazebo Harmonic
```

[MathWorks ROS Toolbox requirements](https://www.mathworks.com/help/ros/gs/ros-system-requirements.html) recommend Jazzy for MATLAB R2025a onward in the inspected table; R2023b–R2024b recommend Humble. [Gazebo's compatibility guidance](https://gazebosim.org/docs/harmonic/ros_installation/) pairs Jazzy with Harmonic on Ubuntu 24.04. Match the company's actual stack before selecting the integration configuration. An older MATLAB installation need not block independent mechanical modelling or CSV-based analysis.

**Critical distinction:** Robotics System Toolbox's direct Gazebo co-simulation framework lists Gazebo 9, 10 and 11, i.e. Classic. It is not documented Harmonic support. Do not install Classic just to make a legacy tutorial work. [Co-simulation requirements](https://www.mathworks.com/help/robotics/ug/gazebo-simulation-requirements.html).

MathWorks separately provides release-matched Docker support files with Jazzy/Harmonic environments. That confirms a modern ROS-mediated route, not reuse of the Classic plugin. Native Ubuntu on an available development computer is the simpler first option; containers are an alternative when the actual host warrants them. [Official Docker guidance](https://www.mathworks.com/help/ros/ug/install-and-set-up-docker-for-ros-2-and-gazebo.html), [release branches](https://github.com/mathworks-robotics/Support-and-Docker-Files-for-ROS-Toolbox).

ROS topic connectivity is asynchronous communication, not deterministic lockstep. Bridge `/clock`, retain source timestamps, agree message/QoS definitions, reject stale commands and define pause/reset behavior before interpreting closed-loop results. Start with bag/CSV replay if network timing cannot be controlled. [Gazebo ROS integration](https://gazebosim.org/docs/harmonic/ros2_integration/).

## Model fidelity that serves the research question

| Level | Include | Legitimate claim |
| --- | --- | --- |
| M0: ideal drive | Wheel radius, track, pose, ideal wheel-speed response | Baseline trajectory geometry |
| M1: caster kinematics | Trail, swivel angle, caster location, initial orientation, rolling direction | Realignment and reversal geometry; no force/energy claim |
| M2: mechanical dynamics | Wheel/fork/body inertia, load distribution, drive limits, swivel resistance, ground contact and calibrated bore/rolling resistance where needed | Torque demand and tracking response under explicit assumptions |
| M3: compliance/tyre dynamics | Identified fork/tyre compliance, relaxation and appropriate dissipative effects | Shimmy stability/frequency only after numerical and physical checks |

No promise of shimmy follows from M1, or from seeing a caster oscillate in an animation. A sustained oscillation may be a numerical/contact artifact. M3 is an extension triggered by real evidence and data availability, not a prerequisite for the whole semester project.

For the initial rigid-body model define the pose reference at the driven axle midpoint, rather than silently at the centre of mass. For a caster with a vertical swivel axis, retain two revolute degrees of freedom: fork swivel and wheel rolling. Record trail as the horizontal offset from the swivel axis to the wheel/contact location, separately from wheel radius. If the actual steering axis is tilted or there is suspension, that geometry changes the model.

Keep bearing friction, rolling resistance, lateral slip friction and ground bore torque as separate effects. Estimate a small identifiable subset first. Geometry, mass and friction cannot all be reliably inferred from one short odometry trace. If drive commands impose perfect wheel speeds, caster forces may change required torque while leaving the trajectory almost unchanged. For a tracking-error claim the plant must include the actual controller response, saturation/slip or measured wheel-speed response, rather than overwriting the physical state with commands.

URDF can seed bodies, joints and inertia with `smimport`, but it does not transfer a Gazebo model's complete physics/plugins. The official import documentation excludes SDF and Gazebo extensions from that workflow; check and add contact/actuation separately. [URDF import limitations](https://www.mathworks.com/help/sm/ug/urdf-import.html).

## Test plan before the visit

The following dates are engineering targets, not completed tests or guarantees. A MATLAB host with the necessary licences is the first dependency.

| Date | Smallest useful result | Acceptance evidence |
| --- | --- | --- |
| Tue 6 Oct | Ranked literature, upstream source snapshot and compatibility decision | This report, bibliography and source manifest |
| Wed 7 Oct | Open/compile/run original caster example on the MATLAB host | Release/toolbox record, diagnostic log, saved angle/pose/torque traces |
| Thu 8 Oct | Flat-floor synthetic baseline with straight, reversal, turn-on-spot and curved/S maneuver | Initial conditions, parameter table, input profiles, solver settings, exported results and limitations |
| Fri 9 Oct | Demonstration and prioritised company requests | Honest separation of generic simulation from the pending Arche twin |

First run the upstream example unchanged. Duplicate the project before adapting it; preserve the upstream snapshot. Add initial caster-angle control and logs, then a small parameter study. Test one nominal and one acceleration/jerk-limited profile. Full MPC, photorealism, fleet simulation and simultaneous two-engine physics are not needed for the first milestone.

Meaningful checks:

1. Stationary settled plant: no persistent self-propulsion; normal-force sum consistent with weight on a flat surface within a stated numerical tolerance.
2. Symmetric straight drive and mirrored turns: verify coordinate signs and symmetry. Start reversal with multiple caster angles; a perfectly antiparallel ideal caster can remain at an unstable equilibrium until perturbed. Record deliberate perturbations.
3. Saturation: a commanded motion outside available drive torque must not remain an ideal imposed-speed trajectory.
4. Step/tolerance refinement: halve the maximum step and tighten tolerance once; compare peak torque, swivel transient and energy/residual behavior. Choose an acceptance threshold before comparison. Numerical agreement does not establish physical accuracy.
5. Repeatability: same parameters, inputs and initial conditions reproduce the trace; independent body-pose output is retained alongside drive odometry.

Do not invent caster damping or a universal “tile friction” to obtain attractive plots. Use labelled synthetic ranges until measurements exist. Do not lift recommended solver settings from a demonstration without checking this plant's stiffness and fastest dynamics.

For quantitative assessment use body-pose/cross-track RMSE, heading error, caster realignment time, peak/mean motor torque, saturation duration and completion time. Include jerk or vibration only with a stated derivative/filtering procedure. Mechanical work `integral(torque * angular_speed)` and electrical energy are different; electrical claims need voltage/current and drive-loss information. Comparisons must account for any slower travel time in the improved profile.

## Go/no-go conditions

**Proceed with the MATLAB mechanical route** if MATLAB/Simulink/Simscape Multibody access exists and the example runs. Missing ROS Toolbox need not delay standalone modelling: use CSV first. **Proceed with modern ROS integration** after verifying release compatibility and the actual robot software. **Claim an Arche-specific twin** only after geometry/configuration is established; **claim a calibrated twin or a physical improvement** only after held-out real measurements support it.

Without physical access the deliverable remains a simulation and sensitivity study. Without angle/independent pose measurements, narrow the claims to what is observable. An unmeasured shimmy hypothesis or an uncalibrated friction coefficient is not a reason to postpone the useful M0–M2 work.

## References


1. X. Wu, J. Angeles, T. Zou, H. Xiao, W. Li and P. Lou, “Steering-angle computation for the multibody modelling of differential-driving mobile robots with a caster,” *International Journal of Advanced Robotic Systems*, 15(6), 2018. [DOI: 10.1177/1729881418820166](https://doi.org/10.1177/1729881418820166). [Institutional full text](https://escholarship.mcgill.ca/downloads/fj2366747?locale=en).
2. J. Arrizabalaga, N. van Duijkeren, M. Ryll and R. Lange, “A caster-wheel-aware MPC-based motion planner for mobile robotics,” *2021 20th International Conference on Advanced Robotics (ICAR)*, pp. 613–618. [DOI: 10.1109/ICAR53236.2021.9659478](https://doi.org/10.1109/ICAR53236.2021.9659478). [Author preprint](https://arxiv.org/abs/2110.05604).
3. N. Schröder, O. Lenord and R. Lange, “Enhanced Motion Control of a Self-Driving Vehicle Using Modelica, FMI and ROS,” *Proceedings of the 13th International Modelica Conference*, pp. 441–450, 2019. [DOI: 10.3384/ecp19157441](https://doi.org/10.3384/ecp19157441). [Conference full text](https://2019.international.conference.modelica.org/proceedings/html/papers/Modelica2019paper4B2.pdf).
4. K. Ioi, Y. Matsumoto, S. Nishikawa, A. Suda and M. Tagami, “Study on Shimmy Vibrations of Wheeled Casters,” *International Journal of Materials, Mechanics and Manufacturing*, 3(2), pp. 92–96, 2015. [DOI: 10.7763/IJMMM.2015.V3.173](https://doi.org/10.7763/IJMMM.2015.V3.173). [Publisher full text](https://www.ijmmm.org/vol3/173-M0031.pdf).
5. S. Beregi, D. Takacs, G. Gyebroszki and G. Stepan, “Theoretical and experimental study on the nonlinear dynamics of wheel-shimmy,” *Nonlinear Dynamics*, 98, pp. 2581–2593, 2019. [DOI: 10.1007/s11071-019-05225-w](https://doi.org/10.1007/s11071-019-05225-w).
6. J. Badia Torres, A. Perez Gracia and C. Domenech-Mestres, “Driving Strategies for Omnidirectional Mobile Robots with Offset Differential Wheels,” *Robotics*, 13(1), article 19, 2024. [DOI: 10.3390/robotics13010019](https://doi.org/10.3390/robotics13010019). MATLAB simulation is reported in Section 7.1; applicability is limited by the different platform architecture.

7. A. Khadr and A. Houidi, “Designing Digital Twin of a Three Wheeled Robot Using Simscape for Trajectory Tracking,” *Applications of Modelling and Simulation*, 10, pp. 163–172, 2026. Published 19 June 2026. [Publisher full text](https://www.ojs.arqiipubl.com/index.php/AMS_Journal/article/download/1383/251/3909). Exact two-drive-wheel/one-caster layout and numerical-only validation verified in Sections 2 and 5.

