# U5: Arm bench baseline ●● 🔧

**Suggested: Abby + Paige. Needs: U3 (and U4). Hardware: yes, with JP.**

## Why
Before a policy runs on the arms, we need numbers for each joint: friction, inertia, gravity, and how well each one tracks policy-like moves. The training's actuator model and the limit brake both use them. Comparing them over time shows wear.

## Read first
- [MANUAL §14](../MANUAL.md#14-measuring-the-leg-what-the-numbers-mean): what each number means.
- [`learning/08_measuring_the_leg.md`](../../learning/08_measuring_the_leg.md).
- [MANUAL §21](../MANUAL.md#21-measured-numbers-right-leg): the leg's numbers, to compare against.

## Steps (JP present, limb supported, e-stop in hand)
1. Run `bench_check.py` on weak, then medium, then strong. Keep each report path.
2. Run `characterize.py` on strong, all joints, **twice**. Numbers that change by more than 20 % between runs are not settled: repeat that joint.
3. Put `inertia` (**the largest measured**), `gravity` and `brake_decel` in each joint's config entry. The startup log then prints the planned brake for each joint.
4. Run `traj_test.py` on the policy level: one slow move and one fast move per joint, plus a move that ends near each limit.

## Done when
- [ ] A table in `docs/NOTEBOOK.md` with J, friction (moving and breakaway), gravity, noise, and tracking lag per joint.
- [ ] The config has inertia, gravity and brake per joint.
- [ ] All reports are linked in the PR.

## Watch out
- **Never set inertia smaller than measured.** A brake planned with too little inertia starts too late.
- Hold the arm so gravity doesn't drag it into a stop while characterize sweeps it.
