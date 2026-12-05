# R12: Time sync between the Pis ●● 🔧

**Suggested: Abby/Paige (it feeds U6) or Skye. Hardware: both Pis on wired Ethernet. No motors.**

## Why
Messages from the arms Pi carry a measurement stamp. To know how old one is on the leg Pi, both clocks must agree to well under a millisecond. Plain NTP is about 1 ms; chrony with hardware timestamps reaches microseconds. This Pi's Ethernet supports hardware timestamping (`ethtool -T eth0` lists it, and `/dev/ptp0` exists).

## Read first
- [`realtime_sensing.md`](../research/research_notes/Humanoid%20control%20stack%20reliability/realtime_sensing.md), the time-sync section.
- `man chrony.conf` (`hwtimestamp`), and the linuxptp docs (`ptp4l`, `phc2sys`).

## Steps
1. **Wire both Pis** on one cable or a small switch. Give them static IPs on a private subnet.
2. **chrony.** The lower-body Pi is the time server (`local stratum 8`, `allow <subnet>`); the upper-body Pi is a client of it. Use `hwtimestamp eth0` on both.
3. **Measure.** `chronyc tracking` and `chronyc sourcestats` on the client for 1 hour: record the offset (mean, max) and how long sync takes after boot.
4. **If not good enough** (> 50 µs): try linuxptp (`ptp4l -i eth0 -m` on both, then `phc2sys`). Note whether the switch supports it.
5. Write the setup as steps in MANUAL §15 and the numbers in NOTEBOOK.

## Done when
- [ ] Offset < 100 µs held for 1 hour (or a documented reason why not, with the best achieved).
- [ ] The setup is in MANUAL.

## Watch out
- **Don't let either Pi also sync to an internet NTP server once on the robot.** Two masters fight.
