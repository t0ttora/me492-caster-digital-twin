# 25 December 2026 - calibration and disturbance prediction

The caster-aware model has been calibrated on recordings from a physical differential-drive robot, and a first disturbance predictor has been evaluated offline.

Publication scope: methods, relative improvements and limitations. Recordings, platform dimensions, interfaces, fitted parameters and the code that contains them are private.

## Work completed

- Calibrated the planar caster model with whole recordings held out. Median end-of-run heading error fell 68% against the earlier provisional parameters; yaw-rate error fell 20%, and 18% against a command-only baseline.
- Calibrated a second twin in MuJoCo as a cross-check. The planar model tracks overall motion better.
- Built a virtual caster sensor: a particle filter that infers caster angle from robot motion, using straight driving as the alignment reference.
- Trained a predictor on motion history and the estimated caster state. In straight driving, half a second ahead and without knowing future commands, it names the correct side in 86% of held-out samples, against 70% without the caster state. Cross-validation inside the training recordings gives 76% against 70%.
- Replayed recorded disturbances with a simulated correction. Prediction leaves 11-16% less heading deviation than yaw-rate feedback alone. This replay assumes that the next half second of commands is known. At a 50 ms delay, prediction slightly increases overall yaw-rate error.

## Negative findings

- Neither twin reproduces the caster disturbance. The planar model gives about a tenth of the measured peak; the MuJoCo twin gets the side right no better than chance.
- In straight driving the calibrated twin is barely better than the command-only baseline.
- Prediction fails around commanded turns: 38% correct side in cross-validation.
- The estimated caster angle has a median error of 23 degrees while the simulated caster reorients. It cannot be checked on the physical robot.
- Dry-friction sticking of the swivel was tested as an explanation for late disturbances and was not supported.

## Evidence limits

One robot, one recording session. The held-out recordings were viewed several times during development, so they are not a confirmation set. No independent pose reference was available, and nothing has been tested in closed loop on the robot.

## Next

Compare model architectures under live conditions, reduce false warnings, prepare an observe-only real-time version, compare the baseline and smoother speed profiles on the physical robot, and record more turns together with a controlled confirmation set. The calibrated parameters have not yet been run in Simscape or Gazebo.

## Research questions

- RQ1, model fidelity: partly answered. Yaw-rate error improved; position accuracy is untested.
- RQ2, motion profiles: open. Compared only in simulation.
- RQ3, prediction: promising in straight driving, not usable in turns.
