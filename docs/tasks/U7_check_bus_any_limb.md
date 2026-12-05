# U7: `check_bus.py` for any limb ● 🟡

**Suggested: Abby or Paige (good first code task). Needs: T0. No hardware for the code; one check with JP at the end.**

## Why
`tools/check_bus.py` tells you which motor ids answer on which bus. Today it assumes leg ids 1-16 and names them as leg joints. On the arms Pi it would report the arm motors wrongly.

## Read first
- [`tools/check_bus.py`](../../tools/check_bus.py): look at how ids and names are chosen (around line 33).
- [`tools/read_leg.py`](../../tools/read_leg.py) `load_motors()`: how it reads motors from `NOVA_CONFIG`.

## Steps
1. Read the expected motors (bus, id, name) from `NOVA_CONFIG` (default: the leg config), the way `read_leg.py` does.
2. Replace the hard-coded 1-16 naming with the names from the config. Ids that answer but aren't in the config are reported as **unexpected**.
3. Keep `--expect right|left` working for the legs; add `--expect config` (the default).
4. Put the pure logic (config → expected ids, answers → report) in functions, and test them in `tools/tests/test_tools.py`, with no CAN involved.
5. If the CAN interface is missing, it must fail cleanly with a clear message, not a traceback.

## How to test
- Unit tests with the leg config and with `upper_body.example.yaml`.
- Run it on a machine without CAN: it must print a clear error.
- With JP, on the robot: the leg output is unchanged.

## Done when
- [ ] It reports arm ids correctly from the arm config.
- [ ] New tests pass in `check_all.sh`.
- [ ] The output on the leg looks the same as before.

## Watch out
- It **only sends read frames**. Keep its send gate exactly as strict as it is now.
