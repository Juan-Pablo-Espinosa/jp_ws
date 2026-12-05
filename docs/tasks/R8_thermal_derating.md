# R8: Thermal derating ●● 🔴

**Suggested: anyone after T0, JP reviews. Unit tests plus the simulator.**

## Why
Today a motor at 70 °C gives a warning, and at 85 °C faults the whole robot into DAMP. During walking that's a fall. Better: as a motor gets hot, **gradually lower its torque cap**, so the policy sees a weaker joint and the operator has minutes to stop gracefully. The motors also protect themselves at a higher temperature; we want to act before they do.

## Read first
- `safety.temperature_warn_c / temperature_fault_c` in `nova_robot.yaml`, and their use in `safetyChecks()`.
- How the torque cap is written into the motor at enable (`limit_torque`, read back), and the limit brake's use of the cap (`brakeDecel()`).

## Design (agree with JP)
- Between warn (70 °C) and fault (85 °C), the effective cap = full cap × a factor going linearly from 1.0 to, say, 0.5.
- **How to apply it:** clamp the MIT feed-forward and the PD torque in our command. Rewriting `limit_torque` in the motor while running is a parameter write, so check with JP whether that's acceptable mid-run.
- The limit brake must use the reduced cap; it already follows the running cap.
- An event every 5 °C: `right_knee_pitch 76 C: torque derated to 80 %`.

## Steps
1. Tests first:
   - a fake motor heating up → the cap goes down as specified;
   - cooling → it comes back, with hysteresis;
   - fault at 85 °C unchanged.
2. Implement it, then show it in the simulator (add a way to set a fake motor's temperature).
3. MANUAL §6 row, plus a playbook line.

## Done when
- [ ] Tests pass, the simulator demo is in the PR, and JP has reviewed it.

## Watch out
- **Derating changes the robot the policy knows.** Tell JP: training may need random torque limits so the policy copes.
