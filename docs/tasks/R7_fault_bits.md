# R7: Decode motor fault bits ●● 🔴

**Suggested: anyone after T0. Unit tests; the motor manuals.**

## Why
When a motor reports a fault, we show hex flags (`fault flags 0x04`). The operator has to know what that means right now: over-temperature (let it cool), under-voltage (check the supply), encoder fault (stop, inspect). Clear names save time and mistakes.

## Read first
- The RobStride manuals (local copies, not in git; ask JP): the feedback frame's fault bits (bits 16-21 of the CAN id), and the type-21 fault frame.
- `FAULTS` in [`tools/read_leg.py`](../../tools/read_leg.py), which already names 6 bits: undervoltage, overcurrent, overtemp, encoder, stall/hall, uncalibrated.
- Where `fault_flags` is produced and shown: `controller.cpp`, `novactl`, `nova_health`.

## Steps
1. **One shared table.** A function in `protocol.hpp/.cpp`, `faultText(uint8_t flags)` → "overtemp, encoder", with unit tests for every bit.
2. Use it in the controller's fault events, `/diagnostics` motor status lines and the black box. Add the Python equivalent in `novactl status` and `nova_health` (one Python helper module shared by both, if possible).
3. **Optional:** decode the type-21 detailed fault frame (more causes) into an event.
4. **Playbook:** add each fault name to MANUAL §17 with what to do.

## Done when
- [ ] Every surface shows names instead of hex.
- [ ] Tests for each bit.
- [ ] The playbook entries are in MANUAL §17.

## Watch out
- **Confirm each bit against the manual for each model** (RS00-RS06 may differ). Mark anything unconfirmed as such.
