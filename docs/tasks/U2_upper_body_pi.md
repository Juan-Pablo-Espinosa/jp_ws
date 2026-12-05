# U2: Upper-body Pi setup ●● 🔧

**Suggested: Abby + Paige. Needs: T0, U1. Hardware: the second Pi 5 + PiCAN FD Duo; arm motors powered for the last step.**

## Why
The arms run on their own Pi, with their own CAN buses and their own node. It must be set up exactly like the leg Pi, so the same library, tests and tools work on both.

## Read first
- [README §2 Hardware setup](../../README.md#2-hardware-setup) and [MANUAL §15](../MANUAL.md#15-hardware-setup-from-a-blank-pi).
- [MANUAL §11](../MANUAL.md#11-can-and-the-can-watchdog): CAN and the watchdog.

## Steps
1. **OS.** Flash Ubuntu Server 24.04 64-bit; set the hostname (e.g. `nova-upper`), the user and SSH.
2. **PiCAN.**
   - Add the same three lines as the leg Pi to `/boot/firmware/config.txt` (README §2), then reboot.
   - `ip -br link show type can` must show `can0` and `can1`.
   - `dmesg | grep mcp251xfd` must say `successfully initialized` twice.
3. **Power.** A 5 V / 5 A supply (official 27 W) for the Pi only, separate from the motors. After a day of use, `journalctl -k | grep -ci undervoltage` must be 0.
4. **ROS 2 Jazzy** and the workspace: README §2 steps 2-3. `scripts/check_all.sh --sim` must pass **on this Pi**.
5. **Services and real-time permissions**: README §2 steps 4-5.
6. **Environment** for this Pi's tools, in `~/.bashrc`:
   ```bash
   export NOVA_NS=/nova/upper
   export NOVA_CONFIG=~/jp_ws/src/nova_control/config/upper_body.yaml
   export NOVA_STATE=~/jp_ws/state/upper
   ```
7. **First contact (with JP).** Arm motors powered, e-stop in hand, nothing enabled:
   ```bash
   python3 tools/read_leg.py --once
   ```
   Despite its name, this reads any limb, picking motors by bus from `NOVA_CONFIG`.

## Done when
- [ ] `check_all.sh --sim` passes on the upper-body Pi.
- [ ] `read_leg.py --once` lists every arm motor online, with sane temperatures.
- [ ] Zero under-voltage events after a day.
- [ ] Setup notes (anything that differed from the README) are added to the README or MANUAL.

## Watch out
- Wiring: J1/CAN-A shows up as `can1`, J2/CAN-B as `can0`. Label the cables.
- Each bus needs **120 Ω termination at both ends**.
- Don't install the old `gr0x` services on this Pi.
