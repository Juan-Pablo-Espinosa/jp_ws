# R5: Real-time kernel trial ●● 🔧

**Suggested: Skye or anyone comfortable with Linux, with JP (sudo, reboots). No motors needed for the measurements.**

## Why
The control loop must wake up every 5 ms. On the standard kernel, a 2026 study on a Pi 5 saw a worst-case wake-up delay of 1.8 ms under load; with the real-time (PREEMPT_RT) kernel plus tuning it was 0.22 ms. Our node reports its own worst lateness in `/diagnostics` (`max_wakeup_late_us`).

## Read first
- [`realtime_sensing.md`](../research/research_notes/Humanoid%20control%20stack%20reliability/realtime_sensing.md), the real-time section.
- [README §2 step 5](../../README.md#2-hardware-setup): rtprio and memlock.

## Steps
1. **Baseline on the current kernel** (`uname -r`, 6.8.0-raspi):
   - `sudo apt install rt-tests`, then `sudo cyclictest -m -p 90 -i 1000 -t 1 -a 3 -D 10m` while loaded (`stress-ng --cpu 3 --io 2`, or a build running);
   - the simulator's `max_wakeup_late_us` (in `/diagnostics`) under the same load.
2. **Tuning without a new kernel** (each is a small, reversible change; JP does the sudo):
   - CPU governor `performance`;
   - `isolcpus=2,3 nohz_full=2,3 irqaffinity=0,1` in `/boot/firmware/cmdline.txt`;
   - the SPI/CAN interrupt threads above the control thread (`chrt`).

   Measure again after each change.
3. **RT kernel:** `sudo pro attach` (free personal Ubuntu Pro token), then `sudo pro enable realtime-kernel --variant=raspi`, and reboot. **Only the raspi variant**: the generic RT kernel doesn't boot properly on a Pi. Measure again.
4. **Check that everything still works** on the RT kernel:
   - CAN up;
   - `check_all.sh --sim`;
   - with JP, `read_leg.py --once`.
5. **How to go back:** document how to boot the old kernel (keep it installed).

## Done when
- [ ] A table in NOTEBOOK (worst, p99 and mean wake-up latency) for: baseline, tuned, RT, RT + tuned.
- [ ] A recommendation, and the exact steps in MANUAL §15.

## Watch out
- It doesn't fix the CAN driver bug (S7).
- Keep the `config.txt` and `cmdline.txt` backups. A bad `cmdline.txt` can stop the Pi from booting: know how to edit the SD card from another computer.
