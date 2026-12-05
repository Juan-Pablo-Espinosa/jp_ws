# R10: Stale-action check ● 🔴

**Suggested: anyone after T0. Unit tests plus the simulator.**

## Why
The action watchdog DAMPs when **no** action arrives for 100 ms. But a broken policy process could keep **re-sending the same old action**, or a network buffer could deliver a burst of old ones. Those pass the watchdog. Checking the age (`header.stamp`) and that the action is new catches both.

## Read first
- `onActions()` in [`src/nova_control/src/nova_control_node.cpp`](../../src/nova_control/src/nova_control_node.cpp): the policy copies the observation stamp into `Actions.header.stamp`, and the node already computes `obs_to_action_latency` from it.
- How the action watchdog is refreshed in `controller.cpp`.

## Design
- An action whose stamp is older than `safety.max_action_age_ms` (e.g. 60 ms: 3 control ticks plus the policy budget) → rejected and counted; it does not refresh the watchdog.
- An action with the **same stamp** as the previous one → doesn't refresh the watchdog (the policy is repeating itself).
- Actions with stamp 0 (the bench tools) → accepted as today, so the tools keep working. Make this a config switch: `require_action_stamp: false` on the bench, `true` for policy runs.

## Steps
1. Tests first: old stamp rejected; repeated stamp → DAMP after 100 ms; a good stream stays ACTIVE; stamp 0 accepted when not required.
2. Implement. Show `rejected_old_actions` in `/diagnostics`.
3. Simulator: a small publisher that replays one action forever → DAMP.

## Done when
- [ ] Tests pass, the simulator demo works, and MANUAL §6 is updated.

## Watch out
- **Stamps are compared on the same Pi's clock**, so this is valid while the policy runs on the Pi. From the Jetson it needs time sync (R12).
