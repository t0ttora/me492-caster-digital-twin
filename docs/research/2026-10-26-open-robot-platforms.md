# Open robot platforms with a real caster

I searched for an open robot that could stand in as a reference while company data was unavailable, and checked how each public model represents the caster.

Research dates: 26 October 2026. This is an English summary of two working notes. Values come from the published sources and were not measured.

## What I needed

Two independent drive wheels, one passive swivel caster, a vertical swivel axis, a horizontal roll axis and nonzero trail. Ball supports and robots with several casters do not keep the same mechanics.

## Result

No open robot offered everything: a single caster, measured parameters and a correct ready-made simulation. **ROMR** was the best mechanical match. Its paper documents two drive wheels and one swivel caster, and its CAD can be downloaded. Its public Gazebo model fixes the caster in place, so the caster physics would have to be rebuilt.

My first choice, MiR100, was withdrawn. It has four casters, so it would have changed the load sharing and the equations.

## Platforms compared

| Platform | Caster in the public model | Decision |
| --- | --- | --- |
| [ROMR](https://pmc.ncbi.nlm.nih.gov/articles/PMC10197097/) | One swivel caster in CAD; fixed joint in the inspected Gazebo model | Best mechanical match |
| [MiR100, DFKI model](https://github.com/DFKI-NI/mir_robot) | Four casters with free swivel and roll | Withdrawn; different layout |
| [PAL PMB2](https://github.com/pal-robotics/pmb2_robot) | Both caster joints fixed | Geometry reference only |
| Robotnik RB1 | Support wheel fixed in the inspected version | Not selected |
| [TurtleBot3](https://emanual.robotis.com/docs/en/platform/turtlebot3/features/) | Ball support, no trail | Not a swivel caster |
| Pioneer P3-DX | One caster on the real robot; joints fixed in the inspected model | Not a better source than ROMR |

## A mismatch worth remembering

The ROMR paper gives a total mass of 17.1 kg, while the explicit link masses in its robot description add up to about 8.33 kg. The sources do not explain the gap. Adding the missing mass anywhere convenient would not make the centre of mass or inertia correct.

## What it changed

I kept the single-caster model derived by hand as the base instead of switching platform. The search also set the list of quantities to measure on the physical robot: geometry, trail, mass, load sharing, drive response and time-stamped motion.
