# R9: Motor bus voltage ● 🟡

**Suggested: anyone after T0. Simulator plus one check on the robot with JP.**

## Why
A sagging battery or supply makes the motors trip on under-voltage, abruptly and one joint at a time. If we see the voltage dropping, we can warn early and stop gracefully. `read_leg.py` already reads the bus voltage (parameter 0x701C); the node doesn't.

## Steps
1. In the controller, read `0x701C` (VBUS) from each motor at a low rate: 1 Hz, round-robin, never more than one read per tick.
2. Publish it per motor in `/diagnostics`, and the minimum in the controller status.
3. In `nova_health`, warn below a threshold (set from the measured supply voltage; ask JP), and ERROR below a lower one.
4. Unit tests with the fake bus answering VBUS. Health tests for the thresholds.

## Done when
- [ ] Voltage visible in `novactl status` / `/diagnostics` on the robot.
- [ ] The health thresholds are tested.
- [ ] The supply voltage is written in MANUAL §15.

## Watch out
- **Parameter reads share the bus with the 200 Hz commands.** Keep them rare, and check the loop timing doesn't change.
