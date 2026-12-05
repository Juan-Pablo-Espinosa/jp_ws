# S7: Kernel CAN driver bug ●● 🔧

**Suggested: Skye. Needs: T0, [MANUAL §11](../MANUAL.md#11-can-and-the-can-watchdog). Hardware: the robot, for the soak test with JP present.**

## Why
The PiCAN's chips (MCP2518FD) use the Linux `mcp251xfd` driver. On the Pi 5 there is an open bug ([raspberrypi/linux#6644](https://github.com/raspberrypi/linux/issues/6644)): under load the driver logs `mcp251xfd_handle_tefif() returned -22` or `echo_skb ... occupied`, and a bus can stop. **Our Pi logged it** on 2026-12-02. Our CAN watchdog recovers by resetting the interface, but during walking a stopped bus means a fall. Reports start near 40 % bus load; our estimate is about 35 % per channel.

## Read first
- The GitHub issue above, the whole thread.
- The research report's CAN section ([`docs/research/reports/`](../research/reports/)).
- `journalctl -k | grep mcp251` on the robot.

## Steps
1. **Measure bus load.**
   - Count frames per second per bus while the node runs, e.g. with `candump -t d can0` for 10 s, or the counter difference in `ip -s link show can0`.
   - Compute load = bits per frame × frames/s ÷ 1 Mbit/s. An extended 8-byte frame is about 130 bits with stuffing.
   - Do it for one leg now, and estimate both legs.
2. **Track the bug upstream.** Note the kernel version (`uname -r`), and check Ubuntu raspi kernel updates for fixes to `mcp251xfd`.
3. **Mitigations to test, one at a time:**
   - **spread the transmits** across the 5 ms period instead of bursting all frames at once (a node change: discuss with JP first);
   - **a lower SPI clock** (a `dtoverlay` parameter, e.g. `spimaxfrequency`);
   - plan B: a USB-CAN adapter (gs_usb) for one bus.
4. **Soak test with JP** (leg moving on the policy level, e-stop in hand): 1 hour, then `journalctl -k -b | grep -iE "mcp251|tefif|echo_skb"`.

## Done when
- [ ] Bus load measured and written in NOTEBOOK.
- [ ] A 1-hour soak with zero tefif/echo_skb lines, with the kernel version and settings noted.
- [ ] If not achieved: a recommendation (kernel pin, SPI clock, or USB-CAN), with the evidence.

## Watch out
- The real-time kernel **does not** fix this bug: it was reported on RT too.
- Changing `/boot/firmware/config.txt` needs JP (sudo) and a reboot. Keep a copy of the old file.
