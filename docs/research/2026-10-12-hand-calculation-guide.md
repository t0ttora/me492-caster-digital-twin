# Deriving the caster model by hand

I worked out the caster model on paper before trusting any code, so that every equation could be traced to a drawing and a primary source.

Research date: 12 October 2026. This is an English summary of my working notes. All numbers used in the exercises were hypothetical.

## Order of work

- Rigid-body motion: velocity of one point from another, then force and moment balance about the centre of mass.
- Geometry: separate the wheel roll axis from the swivel axis, and define trail.
- Kinematics: resolve the pivot velocity along and across the caster wheel.
- One caster: free-body diagram, pivot force, contact force and their moment arms.
- Chassis: sum of drive forces moves the robot, their difference turns it.
- Contact: normal load, contact patch and the resistance to turning on the spot.
- Assembly: join the part equations in shared variables, and keep motor and friction effects separate.

## Primary sources

| Source | Used for | Does not provide |
| --- | --- | --- |
| [Peraire and Widnall, MIT 16.07 Lecture L21](https://ocw.mit.edu/courses/16-07-dynamics-fall-2009/resources/mit16_07f09_lec21/) | Planar rigid-body velocity, force and moment balance | Wheel slip, ground or motor models |
| [Siegwart and Nourbakhsh, Autonomous Mobile Robots, chapter 3 slides](https://www.ladispe.polito.it/corsi/meccatronica/01CFI/2004-05/Slides/Slides_Autonomous_Mobile_Robots_3.pdf) | Caster geometry and rolling constraints | Forces or motor torque |
| [Arrizabalaga et al., ICAR 2021](https://arxiv.org/abs/2110.05604) | Caster angle and roll kinematics | A full torque-to-motion plant |
| [Ioi et al., 2015](https://doi.org/10.7763/IJMMM.2015.V3.173) | Single-caster free-body diagram, side force and swivel resistance | Chassis and motor dynamics |
| [Čerkala and Jadlovská, 2015](https://doi.org/10.15546/aeei-2015-0021) | Drive forces, yaw moment and friction in a differential chassis | A caster |
| [Schröder, Lenord and Lange, 2019](https://doi.org/10.3384/ecp19157441) | Bore resistance, normal load and low-speed sticking | A public plant model |

A seventh source, on joining part equations into one robot model, was used for the final assembly step.

## Points that prevent common errors

- Taking moments about a moving pivot needs the acceleration term. Writing inertia times angular acceleration directly at the pivot is wrong.
- Drive force times half the track turns the chassis. Drive force times wheel radius loads the axle. They are different moments.
- An ideal caster equation predicts how the wheel aligns when the robot motion is already known. It cannot say how much the caster disturbs that motion.
- If the simulation forces the base to follow the command, it cannot find a tracking error caused by the caster.

## Where it went

The derivation became the [mechanical derivation](../../caster-physics-python-v2/output/pdf/Arche_Mechanical_Derivation_EN.pdf) and the [calculation proofs](../../caster-physics-python-v2/output/pdf/Arche_Calculation_Proofs_EN.pdf), and it is the basis of the Python model.
