# Caster awareness for foundation robot policies

I looked at whether a large vision-language-action policy could use a caster model, and whether that would be new, useful and realistic for a semester project.

Research date: 12 October 2026. This is a summary of a longer study. It is a targeted source review with no training or robot run.

## Decision

The strongest idea was a calibrated caster model that decides how much of a proposed command sequence stays reliable before the robot needs new feedback. The project should start with a conventional controller and a small numerical predictor. A foundation policy is worth adding only if the task needs vision or language and suitable demonstrations exist.

This led to the current scope: a compact disturbance predictor instead of a large policy.

## What already exists

- Caster-aware planning with a caster-angle observer has been tested on real robots. [Arrizabalaga et al., 2021](https://arxiv.org/abs/2110.05604)
- Adapting how long a command sequence is executed is established. [Liang et al., 2026](https://arxiv.org/abs/2604.04161), [Black et al., 2025](https://arxiv.org/abs/2506.07339)
- Correcting a policy's commands online is established. [Sendai et al., 2025](https://arxiv.org/abs/2509.23224), [Jo et al., 2026](https://arxiv.org/abs/2606.10501)

Broad novelty claims would therefore be false. I did not find a direct test of caster state deciding the execution length, but a targeted search cannot prove that none exists.

## Eight options compared

| Option | Idea | Outcome |
| --- | --- | --- |
| C1 | Filter or correct commands with a calibrated caster model | Finalist |
| C2 | Choose a reliable execution length from the predicted caster transient | Recommended |
| C3 | Give the caster state and its uncertainty to the policy | Finalist, conditional |
| C4 | Detect caster events and trigger an approved recovery | Deferred; needs event labels |
| C5 | Use calibrated uncertainty to generate training data | Low-cost fallback |
| C6 | Compare command representations | Low priority |
| C7 | Choose the shortest informative calibration manoeuvres | Strong engineering alternative |
| C8 | A benchmark for caster, delay and command-interface errors | Used as evaluation support |

## Rules I kept for the predictor

- Split data by whole recordings, never by overlapping windows.
- Use only information available at decision time.
- Compare against simple baselines before claiming a benefit.
- Lock the settings before the final test, and report failures.
- Better tracking gained only by driving slower is a different result.

## Limits

No policy was adapted or trained for this study. Its hypothesis has not been tested on a robot.
