# S0: PD gains settled with training ●● 🔧

**Suggested: Skye with JP (who trains the policy). Needs: T0, and [MANUAL §14, §21, §22](../MANUAL.md#22-pd-gains-do-we-need-to-tune-them). Hardware: bench runs with JP.**

## Why
In MIT mode each motor runs a PD loop: `torque = kp·(target − pos) + kd·(0 − vel)`. **The policy learns to walk with specific kp/kd.** Different gains on the robot make it a different robot, and the policy fails. So we don't "tune the gains on the robot". We **choose them once, train with them, and deploy the same numbers**.

Today the gains are the simulator's defaults. Most look reasonable, but hip pitch is about 4× more damped than the usual design rule (kd/kp = 0.24 vs about 0.064). That is part of why it lags a moving target by 145-295 ms.

## Read first
- [MANUAL §14](../MANUAL.md#14-measuring-the-leg-what-the-numbers-mean): lag ≈ kd/kp, sag = gravity/kp, damping ratio ζ.
- [MANUAL §21](../MANUAL.md#21-measured-numbers-right-leg): the measured inertia J and gravity per joint.
- The research report, "sim-to-real" section ([`docs/research/reports/`](../research/reports/)).

## Background: what each gain does
| | higher kp | higher kd |
|---|---|---|
| sag under gravity (gravity/kp) | less | no change |
| lag behind a moving target (≈ kd/kp) | less | more |
| overshoot | more | less |
| torque noise | | more (kd multiplies the velocity reading's noise) |
| ζ = kd / (2·√(kp·J)) | lower | higher: < 0.7 overshoots, > 1.5 is sluggish |

A common rule (mjlab): pick a natural frequency ω (about 10 Hz = 63 rad/s) and ζ ≈ 2, then kp = J·ω² and kd = 2·ζ·J·ω, where J is the joint's reflected motor inertia (armature). That gives kd/kp = 2ζ/ω ≈ 0.064 for any joint.

## Steps
1. **Spreadsheet.** For each joint: current kp/kd, measured J and gravity. Compute lag (kd/kp), sag (gravity/kp, in degrees) and ζ (using the measured J).
2. **Propose a candidate set.** Change as little as possible; hip pitch kd is the obvious candidate. Write down why for each change.
3. **Simulator first.** Put the candidate in a copy of the config and run `traj_test.py` in `nova_sim` for the same moves as the baseline (knee −5→−60° in 1 s, hip pitch 0→80° in 1 s, yaw ±40° in 0.6 s). Compare lag, overshoot and sag.
4. **Bench (JP present).** Put the candidate in `nova_robot.yaml` **on a branch**, run `move.py make-config`, then the same `traj_test.py` runs on `move_policy.yaml`. Compare real against simulated.
   - If real and sim differ with the **same gains**, the simulator's actuator model is wrong (friction, armature, delay). That's a finding for JP's training: don't change the gains to compensate.
5. **Hand the table to JP.** Candidate gains plus the evidence (sim and real numbers side by side). JP trains with them.
6. **After training:** the gains in `nova_robot.yaml` must equal the training config exactly. Ideally both read one shared file; propose how.

## Done when
- [ ] A table in `docs/NOTEBOOK.md`, per joint: old and new kp/kd, lag, sag, ζ, overshoot, sim vs real.
- [ ] JP has trained with the chosen set, and the robot runs the identical numbers.

## Watch out
- **Never merge gain changes to `main` without the matching trained policy.**
- Each motor model has a maximum kd (RS00: 5). The config loader rejects values above it. Higher kd also amplifies velocity-sensor noise, so check the torque trace for buzzing.
- The ankle gains are joint-space and get converted to motor gains through the linkage. Leave them until the ankle is mapped (JP's task J3).
