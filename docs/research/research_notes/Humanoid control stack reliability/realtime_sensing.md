# Real-time computing, time sync, IMU integration and state estimation for NOVA's lower body (Raspberry Pi 5)

Researched 2026-12-02. Context: Pi 5, Ubuntu 24.04, kernel 6.8 raspi, ROS 2 Jazzy, 200 Hz C++ control thread, CAN via PiCAN FD Duo (mcp251xfd over SPI), planned BNO085 (SPI1) and ICM-20948 (I2C), 50 Hz ONNX policy, second Pi over Ethernet, Jetson for VLA/LLM.

Local facts checked on this Pi (GR0X-PI) on 2026-12-02, with no URL because they come from running commands here (`uname -a`, `/proc/cmdline`, `ethtool -T eth0`, `scaling_governor`, `/boot/config-*`):
- Kernel `6.8.0-1068-raspi #72-Ubuntu SMP PREEMPT_DYNAMIC`. Config has `CONFIG_PREEMPT=y` and `CONFIG_PREEMPT_DYNAMIC=y` but no `PREEMPT_RT`. This is the ordinary low-latency kernel, not a real-time one.
- The kernel command line has no `isolcpus`, `nohz_full`, `rcu_nocbs` or `irqaffinity`.
- The CPU frequency governor is `ondemand`.
- `/dev/ptp0` exists. `ethtool -T eth0` reports hardware-transmit, hardware-receive and hardware-raw-clock, "PTP Hardware Clock: 0", TX modes off/on/onestep-sync, and RX filter modes none/all. **The Pi 5's built-in Ethernet supports hardware PTP timestamping on this kernel.**

---

## Q1. PREEMPT_RT on the Pi 5, CPU isolation, priorities and memory locking

### Takeaway
A supported PREEMPT_RT kernel exists for exactly this setup: Ubuntu 24.04's `raspi` real-time variant, based on 6.8, installed with `pro enable realtime-kernel --variant=raspi`. One published Pi 5 measurement on that kernel shows the worst-case wake-up latency of a SCHED_FIFO loop falling from about 1.8 ms to about 0.22 ms under stress. That is ample margin for a 5 ms (200 Hz) loop. PREEMPT_RT only helps threads that use a real-time scheduling policy. SCHED_OTHER threads still see spikes of several milliseconds even on an RT kernel.

### Cited Findings
**Availability**
- Canonical released Real-time Ubuntu 24.04 LTS in May 2024. It is based on the 6.8 kernel and has optimised Raspberry Pi support. — [Canonical blog](https://ubuntu.com/blog/real-time-24-04)
- On Pi 4/5 with 24.04, enable it with `sudo pro enable realtime-kernel --variant=raspi` and reboot. Canonical warns that installing the *generic* real-time kernel on a Pi makes the system unusable. Ubuntu Pro is required, and it is free for personal use. — [Ubuntu Pro client docs](https://documentation.ubuntu.com/pro-client/en/docs/howtoguides/enable_realtime_kernel/); [ubuntu.com/real-time](https://ubuntu.com/real-time)
- The HWE real-time kernel (`linux-realtime-hwe-24.04`, 6.17) supports only generic x86/ARM targets, not the Raspberry Pi variant. On 24.04 a Pi therefore stays on the 6.8 `raspi-realtime` line. — [Ubuntu Pro client docs](https://documentation.ubuntu.com/pro-client/en/docs/howtoguides/enable_realtime_kernel/)
- The package is `linux-raspi-realtime` and receives security updates. USN-7719-1 (August 2025) lists 6.8.0-2028.29 for 24.04. — [USN-7719-1](https://lists.ubuntu.com/archives/ubuntu-security-announce/2025-August/009700.html)
- According to the search summary of Canonical material, Ubuntu 26.04 is the first release where the RT kernel is freely installable with `apt install ubuntu-realtime`, because PREEMPT_RT is now in mainline. — [Canonical blog / ubuntu.com real-time pages](https://ubuntu.com/real-time). I have not checked this against the 26.04 release notes.
- PREEMPT_RT was fully merged into mainline Linux 6.12 (September 2024) for x86, x86_64, ARM64 and RISC-V, enabled with `CONFIG_PREEMPT_RT`. Initial mainline Pi 5 support also landed in 6.12. — [Phoronix](https://phoronix.com/news/Linux-6.12-Does-Real-Time); [It's FOSS](https://itsfoss.com/news/linux-kernel-6-12/)
- The ros-realtime working group publishes a ready-made image for Jazzy on Ubuntu 24.04, with PREEMPT_RT for Pi 3/4/5 and kernel `6.8.4-rt11-raspi` (July 2025). Its Pi 5 cyclictest-under-stress results are posted only as chart images. — [ROS Discourse, July 2025](https://discourse.openrobotics.org/t/real-time-raspberry-pi-ros-2-image-updated-for-jazzy-and-24-04/45047); [repo](https://github.com/ros-realtime/ros-realtime-rpi4-image)

**Measured latency on the Pi 5**
- arXiv 2604.19275 (v2, June 2026) ran a 250 Hz control loop on a Pi 5 8 GB with Ubuntu 24.04. It compared `6.8.0-raspi` against `6.8.0-raspi-realtime`, with 10k iterations under stress-ng, the CPU locked at 2.4 GHz with the performance governor and active cooling, `isolcpus=2,3`, the RT task pinned to core 2, `clock_nanosleep(CLOCK_MONOTONIC)`, and `sched_rt_runtime_us=-1`. — [arXiv 2604.19275](https://arxiv.org/html/2604.19275)

  | Kernel | Policy | Max (µs) | P99 (µs) | Mean (µs) |
  |---|---|---|---|---|
  | PREEMPT_RT | SCHED_FIFO 99 | 224 | 130 | 31 |
  | PREEMPT_RT | SCHED_DEADLINE | 197 | 116 | 32 |
  | PREEMPT_RT | SCHED_OTHER nice -19 | 4351 | 669 | 111 |
  | Standard | SCHED_FIFO 99 | 1848 | 156 | 49 |
  | Standard | SCHED_OTHER nice -19 | 9424 | 642 | 137 |

- The same paper attributes the remaining jitter of about 200 µs to shared L3/DRAM contention. It did not measure SPI or I2C I/O. It notes that standard driver stacks can add unbounded latency (spinlocks, non-threaded IRQs) and suggests userspace I/O or DMA. — [arXiv 2604.19275](https://arxiv.org/html/2604.19275)
- For comparison on an older Pi, Emlid measured a cyclictest max of 1247 µs on the stock kernel and 77 µs on PREEMPT_RT. — [Emlid](https://emlid.com/raspberry-pi-real-time-kernel)

**IRQ threading and mcp251xfd**
- On PREEMPT_RT every interrupt is force-threaded except those requested with IRQF_NO_THREAD, IRQF_PERCPU or IRQF_ONESHOT. The priority of the IRQ thread therefore decides how quickly a device is serviced. — [kernel.org "How realtime kernels differ"](https://kernel.org/doc/html/latest/core-api/real-time/differences.html)
- MCP2518FD RX-FIFO overflows (rx errors on can0) have been reported on i.MX8MM. The suggested fixes were PREEMPT_RT to cut IRQ latency, or DMA-driven SPI. The thread does not say which fix worked. — [NXP community thread](https://community.nxp.com/t5/i-MX-Processors/MCP2518FD-Rx-buffer-overflow-on-imx8mm/td-p/1237909)

**ROS 2 / ros2_control real-time practice**
- The ROS 2 Jazzy real-time tutorial locks memory with `mlockall`, prefaults and avoids dynamic allocation, and runs the control loop at SCHED_FIFO priority 98. It warns against priority 99 because it can interfere with system threads such as the watchdog. — [ROS 2 Jazzy Real-Time Programming](https://docs.ros.org/en/jazzy/Tutorials/Demos/Real-Time-Programming.html)
- `realtime_tools` (Jazzy) provides `lock_memory()` (returns `std::pair<bool,std::string>`), `has_realtime_kernel()`, and a `thread_priority.hpp` with `configure_sched_fifo(priority)`. The string-returning `lock_memory` overload is deprecated. — [realtime_tools Jazzy index](https://docs.ros.org/en/jazzy/p/realtime_tools/genindex.html); [realtime_tools API (rolling)](https://control.ros.org/master/doc/api/namespacerealtime__tools.html)

### Inferences
- **Recommendation, in order:**
  1. Install the Ubuntu `raspi` RT kernel with `pro enable realtime-kernel --variant=raspi`. It is the supported path on 24.04 and keeps the same 6.8 base, so mcp251xfd and the device trees behave the same. Do this on a cloned SD card or NVMe first. The ros-realtime image is a fallback.
  2. Add `isolcpus=2,3 nohz_full=2,3 rcu_nocbs=2,3 irqaffinity=0,1` to the kernel command line. Pin the 200 Hz CAN/control thread to core 3 and the 50 Hz ONNX inference to core 2. `isolcpus=2,3` is the configuration the Pi 5 paper used. The `nohz_full`, `rcu_nocbs` and `irqaffinity` flags are standard PREEMPT_RT tuning that I did not source in this session.
  3. Set the governor to `performance` instead of today's `ondemand`, and fit the active cooler. The paper locked the clock at 2.4 GHz with active cooling. The Pi 5 throttles under heat, so watch `vcgencmd get_throttled` during tests.
  4. Use SCHED_FIFO 80–90 for the control thread. Find the `irq/NN-spi*` and `irq/NN-mcp251xfd` (or `can0`) threads with `ps -eLo pid,cls,rtprio,comm` and raise them above the control thread (`chrt -f -p 90+`), with the `spi` kthread at the same priority. Otherwise a CAN RX interrupt can wait behind the loop that needs its data. Pin those IRQs to the core that hosts the control thread, or to a housekeeping core, so the path stays local.
  5. Call `mlockall(MCL_CURRENT|MCL_FUTURE)`, prefault the stack, and do no allocation inside the loop. Add a `/etc/security/limits.d` entry granting `rtprio 95` and `memlock unlimited` to the user's group, so SCHED_FIFO is "permitted" without root.
  6. Measure with `cyclictest -m -Sp90 -i 5000 -h 400` under `stress-ng` before and after. Also log the 200 Hz loop's own overrun histogram, since that captures SPI and CAN I/O time, which cyclictest does not.
- On the standard kernel the paper measured a SCHED_FIFO max of about 1.85 ms, which is 37% of a 5 ms period. That probably works most of the time today but has no guarantee. SCHED_OTHER spikes of 9 ms would miss whole cycles, which matches today's "not RT" situation.
- A 200 Hz loop on a single SPI-attached CAN controller is a modest load. The larger risk is SPI bus contention if the BNO085 shares the same SPI controller. Keep it on SPI1 and the CAN on SPI0, as planned.

### Gaps
- I found no directly readable cyclictest max/avg numbers for the Pi 5 on `6.8.4-rt11` (the ros-realtime charts are images only). The spinics linux-rt-users thread "Raspberry Pi 5 and PREEMPT_RT (6.13.0-rc3)" could not be fetched (connection refused).
- I found no measurements of mcp251xfd IRQ-to-userspace latency, or of SPI transaction time variance, on the Pi 5 RP1/BCM2712 SPI.
- I did not verify whether Raspberry Pi OS now ships an official PREEMPT_RT kernel package.
- I found no source for the Pi 5's throttling temperature thresholds in this session.

---

## Q2. ROS 2 Jazzy middleware latency (intra-host and across Ethernet)

### Takeaway
I found no clean published Jazzy jitter numbers in microseconds for Fast DDS, Cyclone and Zenoh on a Pi 5. iRobot's Jazzy benchmark suite reports that Fast DDS, Cyclone DDS and Zenoh perform "very similar" in the scenarios it evaluated. The practical answer is to keep the 200 Hz loop free of DDS altogether and use ROS topics only at the 50 Hz boundaries, with best-effort QoS and depth 1.

### Cited Findings
- iRobot's ROS 2 benchmarking suite supports Jazzy with Fast DDS, Cyclone DDS and Zenoh. In the scenarios it evaluated, these "show very similar performance results". — [ROS Discourse, iRobot benchmarking suite](https://discourse.openrobotics.org/t/irobots-ros-benchmarking-suite-now-available/51921)
- Apex.AI/`performance_test` is the standard tool and is packaged for Jazzy. — [performance_test Jazzy docs](https://docs.ros.org/en/jazzy/p/performance_test/)
- A non-ROS multi-host study found CycloneDDS beat Zenoh on wired Ethernet, while Zenoh beat DDS on Wi-Fi and 4G. — [arXiv 2309.07496](https://arxiv.org/abs/2309.07496v4)
- A 2025 automotive comparison of Fast DDS, Zenoh and vSomeIP exists, including shared-memory configurations. — [arXiv 2505.02734](https://arxiv.org/html/2505.02734v2)
- In an older (pre-Jazzy) zero-copy comparison, Fast DDS's zero-copy path was the most robust among the open-source DDS implementations. Cyclone with iceoryx struggled above about 1000 msg/s. — [ROS Discourse zero-copy comparison](https://discourse.ros.org/t/zero-copy-dds-performance-comparison-for-rmw-providers-in-ros-2/22696)

### Inferences
- **Architecture recommendation:** keep the 200 Hz loop and the 50 Hz policy in the **same process**, sharing a lock-free buffer (for example `realtime_tools::RealtimeBuffer` or a triple buffer) and not ROS topics. Then intra-Pi DDS latency never enters the control path. Use ROS 2 only for logging, telemetry, commands from the Jetson, and the upper-body joint state.
- For the arm-state topic from Pi 2 to Pi 1 over wired Ethernet at 50 Hz, use best-effort QoS, KEEP_LAST depth 1, and a header stamp. The policy should check how old the message is and fall back to the last value or a nominal pose if it is older than about 2–3 policy periods. Default Fast DDS over a dedicated wired link (no Wi-Fi) is acceptable. Switch RMW only if measurements show a problem. A dedicated point-to-point cable or switch, separate from the Jetson/Wi-Fi traffic, reduces the risk of queuing.
- Pin the DDS and executor threads to the non-isolated cores (0,1) so they cannot steal time from the RT cores.

### Gaps
- I found no published Jazzy latency or jitter numbers in µs for any RMW on a Pi 5, either intra-host or Pi-to-Pi. NOVA should measure this itself with `performance_test` or iRobot's container (for example 50 Hz, about 200 B messages, best effort).
- I could not read the numbers in the Zenoh-on-Pi-4 Jazzy results, which are attached PDFs.

---

## Q3. Time synchronization between Pis and the Jetson

### Takeaway
The Pi 5's Ethernet does hardware timestamping. This Pi reports `/dev/ptp0` and HW TX/RX timestamping. That makes linuxptp (`ptp4l` + `phc2sys`) viable, with roughly 10s of ns agreement shown on Pi CM4-class hardware. Hardware-timestamped chrony gets to about 1 µs and is simpler. Plain software NTP gives about 1 ms. For a 50 Hz policy that observes arm state, even 1 ms of offset is small (5% of 20 ms), so chrony is enough and PTP is an optional upgrade.

### Cited Findings
- Two CM4s running `ptp4l` with hardware timestamping agreed to about 10–15 ns (oscilloscope, July 2022). A 2024 update says PTP works out of the box on the Compute Module 5, which shares the Pi 5's Ethernet design. Commands: `ptp4l -i eth0 --masterOnly 1 -m --tx_timestamp_timeout 200` on the master and `--slaveOnly 1` on the slave. — [Jeff Geerling](https://www.jeffgeerling.com/blog/2022/ptp-and-ieee-1588-hardware-timestamping-on-raspberry-pi-cm4/)
- An IETF L4S mailing-list post confirms Pi 5 hardware PTP via linuxptp, with `ethtool -T eth0` listing hardware transmit. — [IETF l4s-discuss](https://mailarchive.ietf.org/arch/msg/l4s-discuss/0_vtoK0rMDapNUxcptmrYyD2Y9A/)
- Interop caveat: a CM5 acting as gPTP grandmaster on eth0 failed to sync an ADIN6310 switch, while a USB NIC worked. The thread is unresolved. — [Analog Devices EZ forum](https://ez.analog.com/industrial-ethernet/embedded-ethernet-switches/f/q-a/604613/adin6310-fails-to-calculate-mean-link-delay-when-synchronizing-with-raspberry-pi-cm5-eth0/602595)
- When the TX timestamp is late, ptp4l reports a missing TX timestamp. Raise `tx_timestamp_timeout` to work around it. — [Revolution Pi PTP](https://revolutionpi.com/en/knowledge/ptp)
- With hardware timestamping, chrony is stable to tens or hundreds of ns under normal load, and sub-µs is possible under ideal conditions. Its examples show a client stable to about 2 µs. Without HW timestamps, LAN NTP is about 1 ms. Red Hat recommends PTP when switches are PTP-aware and NTP otherwise. Queuing in a non-PTP switch can cause asymmetric-delay errors. — [Red Hat RHEL 10 chrony HW timestamping](https://docs.redhat.com/ko/documentation/Red_Hat_Enterprise_Linux/10/html/configuring_time_synchronization/chrony-with-hw-timestamping); [chrony examples](https://chrony-project.org/examples.html); [Gentoo wiki](https://wiki.gentoo.org/wiki/Chrony_with_hardware_timestamping)

### Inferences
- **Recommendation:** make the lower-body Pi the time master, because it owns the control loop. Run `chrony` with `hwtimestamp eth0` on both Pis, and on the Jetson if its NIC supports it. A direct cable or a small switch keeps asymmetry low. If you later need µs-level alignment (for example for fused logs), switch the Pi-to-Pi link to `ptp4l` + `phc2sys`.
- More important than clock sync: stamp every message at the source with `CLOCK_MONOTONIC`-derived ROS time (or with the synced system time), and have the consumer check the message's age. Clock sync matters mainly for offline log alignment and for latency measurement.

### Gaps
- I found no published PTP accuracy measured on a Pi 5 board itself, only on CM4 and CM5. I did not verify the Jetson Orin's NIC PTP support (one NVIDIA forum hit mentions an nvethernet PTP bug: [NVIDIA forum](https://forums.developer.nvidia.com/t/nvethernet-ptp-bug/258459)).

---

## Q4. IMUs: BNO085 vs ICM-20948 and what RL policies need

### Takeaway
Deployed humanoid locomotion policies typically consume only **base angular velocity (gyro) and projected gravity** (derived from the orientation quaternion), plus joint state, previous action, command and sometimes a gait phase. The BNO085 delivers both directly: its game rotation vector (accel+gyro, no magnetometer) runs at up to 400 Hz and the calibrated gyro at up to about 1 kHz. Berkeley Humanoid Lite uses exactly a BNO085. The ICM-20948 would require running your own fusion on the Pi. Use the BNO085 as the primary IMU and the ICM-20948 as a cross-check or backup.

### Cited Findings
**What policies observe**
- unitree_rl_gym `deploy_real.py` builds this observation: angular velocity ×scale (transformed from torso to pelvis if the IMU sits on the torso), gravity orientation from the IMU quaternion (w,x,y,z), the command, (q − q_default), dq, the previous action, and sin/cos of the gait phase (0.8 s period). **There is no base linear velocity.** — [unitree_rl_gym deploy_real.py](https://github.com/unitreerobotics/unitree_rl_gym/blob/main/deploy/deploy_real/deploy_real.py)
- Berkeley Humanoid Lite (2025): a **BNO085** near the torso centre, connected over USB through an Arduino. The policy observes base angular velocity, the projected gravity vector, joint positions and velocities, the commanded velocity and the previous action. The policy runs at 25 Hz and actuator/IMU communication at 250 Hz, over CAN 2.0 at 1 Mbps on four buses via USB-CAN, on an Intel N95 mini PC. — [arXiv 2504.17249](https://arxiv.org/html/2504.17249)
- Recent sim-to-real humanoid papers likewise restrict the actor to hardware-measurable signals (base angular velocity, projected gravity) and treat base linear velocity as privileged, critic-only information. One paper explicitly removed root linear velocity for hardware deployment. — [arXiv 2603.08619](https://arxiv.org/pdf/2603.08619); [arXiv 2511.15200 (VIRAL)](https://arxiv.org/pdf/2511.15200); [arXiv 2509.14353 (DreamControl)](https://arxiv.org/pdf/2509.14353)
- The Humanoid-Gym paper's observation table lists base linear velocity among its observations. The extracted table is garbled, so I could not confirm whether that velocity goes to the actor or only to the privileged critic. — [arXiv 2404.05695](https://arxiv.org/pdf/2404.05695v2.pdf)

**BNO085**
- Rotation vector and game rotation vector go up to 400 Hz. The game rotation vector uses only accel+gyro, which avoids magnetic disturbances (motors) at the cost of absolute heading. The gyro rotation vector goes up to 1 kHz ("low latency" AR/VR mode) and raw gyro up to about 1 kHz. — [Luxonis BNO08X docs](https://docs.luxonis.com/hardware/platform/sensors/imu/bno08x); [BNO080 datasheet (SparkFun)](https://cdn.sparkfun.com/assets/b/e/e/7/4/BNO080.pdf); [Wolles Elektronikkiste](https://wolles-elektronikkiste.de/en/bno08x-9-dof-imus)
- The Adafruit breakout offers calibrated, uncalibrated and raw reports, "application optimized" rotation vectors, and a UART-RVC mode. — [Adafruit BNO085 guide](https://learn.adafruit.com/adafruit-9-dof-orientation-imu-fusion-breakout-bno085?view=all)
- Reliability reports: two BNO086s on one SPI bus with an ESP32 had one fail to initialise even after a joint reset (unresolved) — [SparkFun community](https://community.sparkfun.com/t/dual-bno086-over-spi-esp32-s3-plus-one-sensor-fails-init-when-both-connected/68651). A BNO086 showed axes intermittently swapping — [SparkFun community](https://community.sparkfun.com/t/bno086-imu-x-y-z-axis-values-intermittently-switch-axises/65564). There are known BNO080 library issues around SPI and the INT/H_INT handshake — [SparkFun BNO080 lib issue #109](https://github.com/sparkfun/SparkFun_BNO080_Arduino_Library/issues/109); [sparkfun_bno08x issue #2](https://github.com/sparkfun/sparkfun_bno08x_arduino_library/issues/2). An I2C clock-stretching / needs-reset claim also circulates on forums, unverified — [Arduino forum](https://forum.arduino.cc/t/bno085-responds-at-i-c-address-0x4a-but-initialization-fails-on-arduino-uno-r4-wifi/1452433).
- Per the search summary of Adafruit material, RST and INT are required for stable SPI operation, and the library exposes `wasReset()` for detecting resets in the loop. — [Adafruit BNO085 guide](https://learn.adafruit.com/adafruit-9-dof-orientation-imu-fusion-breakout-bno085?view=all). The fetched overview page did not show the pinout text itself.

**ICM-20948**
- 9-axis (with an AK09916 magnetometer). TDK lists gyro noise of 0.015 dps/√Hz. It has an on-chip DMP that can generate quaternions, but that requires loading TDK's eMD firmware. — [TDK ICM-20948 product page](https://invensense.tdk.com/en-us/products/9-axis/icm-20948); [DS-000189 datasheet](https://cdn.sparkfun.com/assets/7/f/e/c/d/DS-000189-ICM-20948-v1.3.pdf); [Adafruit ICM-20948 guide](https://learn.adafruit.com/adafruit-tdk-invensense-icm-20948-9-dof-imu?view=all)

### Inferences
- **Recommendation:** the BNO085 on SPI1 should provide game rotation vector at 200–400 Hz and calibrated gyroscope at 200–400 Hz.
  - Wire RST and INT to GPIOs. Read on INT falling edge in a dedicated SCHED_FIFO thread on a non-control core. Publish into a lock-free buffer with a timestamp taken at INT.
  - Watchdog it: if no report arrives within about 3 periods, or a reset or reset-flag is detected, toggle RST, re-enable the reports, and mark the IMU invalid. The policy layer should then go to a safe stand or damping mode.
  - Keep the magnetometer-based rotation vector out of the policy. Motor fields will corrupt it, and yaw is not needed.
- Compute projected gravity as g_b = R(q)ᵀ·[0,0,−1], or the equivalent quaternion formula used in training. Compute angular velocity from the gyro in the **base/pelvis frame matching the sim's IMU placement**. Mount the IMU on the pelvis, because that is the base link the policy was trained on, rigidly and with a known rotation. Calibrate that rotation once with the robot standing still.
- **Noise/bias handling:** add sensor noise and bias during training (domain randomisation). On hardware, average the gyro over 1–2 s while standing still at start-up and subtract the result. Low-pass only lightly, since every filter adds phase lag that the policy did not see in sim. Isolate vibration with a stiff mount and, if needed, a thin damping pad, and validate by logging the gyro while the motors are active. The BNO085's internal fusion already handles gyro bias tracking for the rotation vector.
- The ICM-20948 on I2C (Pi I2C at 400 kHz) can produce raw accel+gyro at hundreds of Hz with a Mahony/Madgwick filter on the Pi. It is useful as a redundant gravity estimate: flag a fault if the two gravity vectors disagree by more than about 10°. Its DMP is optional complexity.
- Latency budget: the BNO085's 400 Hz output plus SPI read time is well under one 20 ms policy period. The sample age at policy time matters more than the sensor's own latency, so timestamp it.

### Gaps
- I found no authoritative SH-2 / CEVA timing or latency numbers for game rotation vector output. I did not obtain the CEVA SH-2 reference manual or the BNO08x datasheet "ready/wake" handling details.
- I did not confirm the ICM-20948 gyro/accel maximum ODR or DMP quaternion rate from the datasheet text. An Adafruit library comment implies a 1125 Hz accel base and 1100 Hz gyro base, but that is unverified.
- I did not confirm humanoid-gym's exact actor observation list.

---

## Q5. State estimation: is base linear velocity needed, and what is the minimal estimator?

### Takeaway
For a 50 Hz blind locomotion policy trained like unitree_rl_gym or Berkeley Humanoid Lite, **no base-velocity estimator is required**. The actor uses only gyro, projected gravity and joint state. The minimal "estimator" is the IMU's own orientation output plus a frame transform. Add a contact-aided invariant EKF (Hartley et al.; open-source code exists) only if a policy is trained with linear velocity, or for odometry and logging.

### Cited Findings
- unitree_rl_gym's real-robot deployment has no linear velocity in the observation. — [unitree_rl_gym deploy_real.py](https://github.com/unitreerobotics/unitree_rl_gym/blob/main/deploy/deploy_real/deploy_real.py)
- Berkeley Humanoid Lite's policy uses angular velocity and projected gravity, with no base linear velocity mentioned. — [arXiv 2504.17249](https://arxiv.org/html/2504.17249)
- Linear velocity is commonly treated as privileged (critic-only) information and removed for hardware. — [arXiv 2509.14353](https://arxiv.org/pdf/2509.14353); [arXiv 2603.08619](https://arxiv.org/pdf/2603.08619)
- The contact-aided invariant EKF (Hartley, Ghaffari, Grizzle, Eustice) fuses IMU propagation with forward-kinematic contact measurements. On Cassie it outperformed a quaternion-based EKF. It supports IMU-bias augmentation and includes an observability analysis. — [arXiv 1805.10410](https://arxiv.org/abs/1805.10410); [arXiv 1904.09251](https://arxiv.org/abs/1904.09251)
- Open-source implementations: [RossHartley/invariant-ekf](https://github.com/RossHartley/invariant-ekf) (C++), [UMich-BipedLab/Contact-Aided-Invariant-EKF](https://github.com/UMich-BipedLab/Contact-Aided-Invariant-EKF), and [UMich-CURLY/drift](https://github.com/UMich-CURLY/drift) (real-time, symmetry-preserving, multi-platform). — sources as linked; [arXiv 1904.09251](https://ar5iv.labs.arxiv.org/html/1904.09251)

### Inferences
- **Recommendation:**
  - (a) Phase 1: the policy uses only BNO085 gravity and gyro, with no estimator.
  - (b) Phase 2: if you want linear velocity (to track velocity commands better, or for a teacher-student / estimator-network policy), either train the policy with a learned velocity-estimator head (common in RL, but not sourced here) or run DRIFT or invariant-ekf at 200 Hz on a non-control core, fed by IMU, joint encoders and contact flags.
  - Either way, train and deploy with the same estimator characteristics.
- Because the arm joint state from Pi 2 enters the leg policy, missing or stale arm data acts like an "estimator dropout". Train with arm-state delay and noise randomisation too.

### Gaps
- I did not fetch the Pronto (Camurri et al.) or legged_control estimator details or their performance numbers in this session.
- I did not verify humanoid-gym's handling of linear velocity in the actor (see Q4).

---

## Q6. Foot contact sensing

### Takeaway
Many RL humanoids (unitree_rl_gym, Berkeley Humanoid Lite) deploy **without** foot contact sensors in the policy input. Contact matters mainly for an InEKF or for safety logic. Contact can be estimated from joint torque or motor current plus kinematics (probabilistic or HMM estimators), which avoids fragile sensors on the feet. FSRs and switches are cheap but add inertia and failure modes.

### Cited Findings
- Hwangbo et al. (2016) fuse dynamics with forward and differential kinematics in a probabilistic contact estimator. They argue force-sensor-only approaches are risky if sensors fail, and that sensors plus protective shells add significant leg inertia. — [arXiv 1709.07472 / ETH](https://research-collection.ethz.ch/bitstream/handle/20.500.11850/119957/1/eth-49681-01.pdf)
- Piperakis et al. estimate humanoid contact probability with an HMM from joint position and torque, without F/T sensors. The code is open source (LCD). — [arXiv 2208.00278](https://arxiv.org/pdf/2208.00278)
- A multi-momentum-observer biped contact estimator (2024) reached up to 98.44% accuracy in low-noise simulation and 77.12% on hybrid humanoid/exoskeleton hardware data. — [arXiv 2412.03462](https://arxiv.org/html/2412.03462v2)
- Camurri et al. infer impacts from internal force sensing with performance comparable to systems with foot sensors (quadruped). — [Camurri RA-L 2017](https://ori.ox.ac.uk/media/5626/2017ral_camurri.pdf)
- A probabilistic contact estimator using inertial information also exists. — [arXiv 2303.00538](https://ar5iv.labs.arxiv.org/html/2303.00538)
- Berkeley Humanoid Lite's paper does not mention foot contact sensing, and unitree_rl_gym's deployment observation has no contact term. — [arXiv 2504.17249](https://arxiv.org/html/2504.17249); [unitree_rl_gym](https://github.com/unitreerobotics/unitree_rl_gym/blob/main/deploy/deploy_real/deploy_real.py)

### Inferences
- **Recommendation:** do not put contact in the policy observation unless it was in training. Implement a simple current-based contact flag first: knee and ankle torque estimated from motor current, combined with foot height from forward kinematics and a hysteresis threshold. Use it for safety (fall detection, "both feet off ground" → damp) and to feed an InEKF later.
- If you add hardware, use a binary switch or 2–4 FSRs per foot read by a small MCU or ADC. Treat the readings as booleans with debouncing. FSR analog values drift and creep, so do not rely on them for force. Protect the cabling, because the feet see the harshest impacts.

### Gaps
- I found no humanoid paper that directly benchmarks FSRs against current-based contact on the same robot. I found no quantitative data on FSR drift or lifetime under walking impacts in this session.
