# S6: Wear report ● 🟢

**Suggested: Skye (good first task). Needs: T0. No hardware: it reads existing files.**

## Why
Each `characterize.py` run leaves a report in `state/readings/char_*/`. Friction that slowly rises means wear or a binding bearing. Gravity torque that changes means something shifted. Nobody compares the runs today.

## Steps
1. Read every `state/readings/char_*/report.txt` (and its `params.yaml` if present). Look at the two 2026-12-02 runs first to learn the format.
2. Write `tools/wear_report.py`, which prints a table per joint: date, moving friction, breakaway friction, J, gravity, noise. Add the change since the first run, flagged when it exceeds 20 %.
3. Optional: `--plot` saves a PNG per joint (matplotlib, if installed).
4. Unit tests with two small fake report folders.

## Done when
- [ ] It runs on the real `state/readings` and prints the 2026-12-02 runs side by side.
- [ ] Tests pass.
- [ ] One line about it in COMMANDS.md.

## Watch out
- **The report format may change.** Parse defensively and say which file you skipped.
