# R4: Hardware e-stop documentation ● 🔧

**Suggested: anyone, with JP (who knows the wiring). Hardware: look at it with power off.**

## Why
The e-stop is the last safety layer: it works when every computer has failed. It already cuts motor power independently of the Pi. But nobody except JP knows exactly how it's wired, what it cuts, or how to test it. For walking tests there must be a second way to stop the robot from a distance.

## Steps
1. **With motor power off and the supply unplugged**, trace and photograph the wiring: battery or supply → fuse → e-stop → (contactor?) → motor bus. Note the wire gauge, fuse rating and voltage.
2. **Draw the diagram** (a hand drawing photographed, or draw.io) and add it to [MANUAL §15](../MANUAL.md#15-hardware-setup-from-a-blank-pi). This replaces the **[JP: fill in]** items.
3. **Test procedure.** Write a monthly e-stop test:
   - press it while the leg holds a pose on weak → the leg must go limp, the node goes DISABLED, and nothing restarts on release until `enable`;
   - log the result.
4. **Walking tests.** Propose a wireless stop (a commercial wireless e-stop relay in series with the button), and the stop ladder:
   1. operator release (R3) → DAMP;
   2. supervisor;
   3. button → power cut.

## Done when
- [ ] The diagram and photos are in MANUAL §15.
- [ ] The test procedure is in MANUAL §16, and the first test is logged in NOTEBOOK.
- [ ] The wireless proposal is in TASKS with a price.

## Watch out
- **Never open anything carrying motor power while it's connected.**
