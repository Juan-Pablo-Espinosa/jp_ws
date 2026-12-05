# U4: Arm leadscrews ●● 🔧

**Suggested: Abby + Paige. Needs: U3. Hardware: yes, with JP.** Skip this task if the arms have no leadscrews.

## Why
Leadscrews aren't back-drivable and can push hundreds of newtons. The node remembers their multi-turn position on disk. If that memory, the direction or the travel limit is wrong, the screw drives into its end. The leg went through exactly this procedure (NOTEBOOK, 2026-11-23).

## Read first
- [MANUAL §9 Leadscrews](../MANUAL.md#9-leadscrews).
- The `leadscrew:` block in `nova_robot.yaml`. Every parameter there has a comment.

## Steps (JP present)
1. **Zero.** Retract fully, by hand or at weak, slowly. Then run `NOVA_NS=/nova/upper novactl prismatic-zero <name>`.
2. **Direction.** Command +2 mm at weak with `move.py`. The screw must get longer; if not, flip `positive_direction`.
3. **Power-cycle test.** Move to 20 mm, cut motor power, restore it: the node must read 20 mm.
4. **3-turn power-off test.** Move to 24 mm (3 turns), stop the node and cut power, restart. It must read 24 mm, not 24 − 8·n.
5. **Travel limit.** Find the hardware end slowly at weak (`slow_test.py`). Set `max_mm` with margin, and write down who measured it and when. **Never raise it later without measuring again.**
6. **Torque.** Run `characterize.py --joints prismatic` on strong, to get drag and the torque needed.

## Done when
- [ ] The 3-turn test passes.
- [ ] The travel is in the config with who and when.
- [ ] The characterize report is in the PR.

## Watch out
- **Weak torque can jam a screw**: 0.4 N·m stalled the leg screws. If it says `jammed`, raise the level; don't push harder by hand.
- **Moving a screw by hand while powered off** makes it UNHOMED. That is safe: it refuses to move until zeroed again.
