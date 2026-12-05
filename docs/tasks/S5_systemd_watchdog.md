# S5: systemd watchdog for the node ●● 🟡

**Suggested: Skye. Needs: T0. Simulator only (the node and the simulator share the code).**

## Why
If the node hangs (a deadlock, a stuck driver call), the motors go limp after 200 ms by their own timeout. That's safe, but the node stays hung until someone notices. With a systemd watchdog, the node tells systemd "I'm alive" every tick and gets restarted when it stops. It comes back DISABLED: a restart never moves anything.

## Read first
- `man systemd.service` (`WatchdogSec=`) and `man sd_notify`.
- [`src/nova_control/systemd/nova-control.service`](../../src/nova_control/systemd/).
- [`src/nova_control/src/nova_control_node.cpp`](../../src/nova_control/src/nova_control_node.cpp): the control thread and the publish thread.

## Steps
1. **In the node**, after a tick completes, send `sd_notify(0, "WATCHDOG=1")` at most every 100 ms, from the **control thread's** progress: if the control thread stops, the pings stop. Use libsystemd (`sd-daemon.h`) or write to `$NOTIFY_SOCKET` yourself; check what's available on Ubuntu 24.04.
2. Send `READY=1` once the controller has started.
3. **Unit**: `Type=notify`, `WatchdogSec=1s`, `Restart=on-failure`, `RestartSec=2s`, plus a start limit so it can't restart forever.
4. **Do it in the simulator node too**, so it can be tested without motors.

## How to test
- Run the simulator under a test unit (a `systemd-run --user` unit, or a temporary service).
- Stop the control thread with a debug service or signal that you add for testing only (`SIGUSR2` → the control thread sleeps forever).
- Check that systemd restarts it within about 1 s and that the journal says why.

## Done when
- [ ] The hang test in the simulator leads to a restart plus a log line.
- [ ] The restarted node is DISABLED.
- [ ] Documented in MANUAL §6 (safety layers table).

## Watch out
- **Never call `sd_notify` from a thread that keeps running when the control loop is stuck** (the executor or the publisher). That would hide the hang.
