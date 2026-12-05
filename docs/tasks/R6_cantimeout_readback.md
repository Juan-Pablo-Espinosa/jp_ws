# R6: canTimeout read-back ● 🔴

**Suggested: anyone after T0 (a good first core task). Unit tests plus the simulator; one check on the robot with JP.**

## Why
Each motor has its own watchdog: if no command arrives for `canTimeout`, it resets and goes limp. We write 200 ms at enable. If that write is lost, or a motor's firmware ignores it, **a motor with timeout 0 holds its last command forever** when the Pi dies. The torque cap is already written **and read back**; the timeout should be too.

## Read first
- `protocol.hpp`: `kCanTimeout = 0x7028` (uint32, 20000 ticks = 1 s, so 200 ms = 4000; 0 = disabled).
- `Controller::startEnable()` / `stepEnable()` in `controller.cpp`: how `limit_torque` is written and verified. Copy that pattern.
- `test/fake_bus.*`: the simulated motors answer parameter reads. Check how `kLimitTorque` is handled.

## Steps
1. **Test first:**
   - a motor that reports a different `canTimeout` than written → enable refused for that motor with a clear message;
   - one that matches → enabled.
2. Extend the fake motor to store and answer 0x7028.
3. In ENABLING, after writing, read it back and compare (uint32, exact).
4. Show the value in the startup report or in `novactl status` (`can timeout 200 ms ✓`).

## Done when
- [ ] Tests pass, the simulator enables normally, and the robot enables normally with JP.

## Watch out
- **0x7028 is a uint32, not a float.** Check how the parameter-read reply encodes its type (`protocol.cpp`).
