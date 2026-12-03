# Low-level safety and reliability in mature legged/humanoid control stacks (vs. NOVA)

Research date: 2026-12-02. About 20 tool calls. Source quality is mixed. Vendor SDK behaviour (Unitree especially) is mostly documented by community repos, not official docs. Those claims are marked "community".

## Watchdog hierarchies and heartbeats (Unitree, ANYmal, Digit, BD, MIT, PAL, Fourier, Booster, K-Scale, Berkeley)

### Takeaway
The pattern we could verify has two layers. (1) A motor-side or low-level-board command watchdog that goes passive or unpowered when the host stream stops. (2) Host-side checks that switch to a damping or passive state. Unitree Go2 reportedly uses a very aggressive watchdog, about 20 ms, and cuts power with no automatic recovery. Berkeley Humanoid Lite uses a CANopen-style master heartbeat that resets a per-motor watchdog. We found no public, sourced detail on cross-process or cross-computer health monitoring for ANYmal, Boston Dynamics, PAL, Fourier, Booster, K-Scale or MIT Cheetah.

### Cited Findings
- **Unitree Go2 (community):** Once the motion service is released, the robot "cuts motor power if `rt/lowcmd` goes quiet for more than about 20 ms." Only the motion service can re-energise the motors, so one gap leaves them idle until a restart. The authors' workaround is a keep-alive thread that sends zero-torque commands (kp=kd=tau=0) at 500 Hz. They warn against any logic that pauses publishing. — [idra-lab/go2_hardware_interface](https://github.com/idra-lab/go2_hardware_interface)
- **Unitree, silent CRC failures (community):** Frames with a bad CRC are dropped with no error, so the motors simply don't respond. — [go2_hardware_interface](https://github.com/idra-lab/go2_hardware_interface). In another repo, leftover memory bytes in the LowCmd padding meant the CRC never matched, so every frame was dropped and the motors fell back to idle. Zero-initialise the command struct. — summarised in search results referencing [drtikov/microbrainsforagents#6](https://github.com/drtikov/microbrainsforagents/issues/6) and [g1-lab#1](https://github.com/mawgly/g1-lab/issues/1)
- **Unitree LowState and LowCmd messages** carry a `crc` field (uint32). — [deepwiki unitree_rl_lab DDS types](https://deepwiki.com/unitreerobotics/unitree_rl_lab/5.7-dds-communication-and-types)
- **Unitree G1, stream stop (community):** No Unitree document says what a real G1's motors do when LowCmd stops. Unitree's two simulator versions also behave differently. — [mawgly/g1-lab issue #1](https://github.com/mawgly/g1-lab/issues/1)
- **Unitree G1 error table:** It includes "motor determines that PC connection timeout" and "PC interpretation, motor disconnection timeout" flags. One user's "PC to Motor Timeout" on one leg turned out to be a bad RS485 cable. — [humanoidapplications.com G1 fixes](https://humanoidapplications.com/fix/unitree-g1/); [bootoshi field notes](https://bootoshi.ai/field-notes/how-i-fixed-my-humanoid-robot)
- **Unitree G1 stale-command pitfall:** A fix notes that the G1 LowCmd subscription's default handler overwrites the stored message only when a new one arrives. A stalled stream therefore keeps replaying the last command. That is a host-side watchdog gap worth checking in our own action watchdog. — search summary of [g1-lab#1](https://github.com/mawgly/g1-lab/issues/1) / [MotrixLab#141](https://github.com/Motphys/MotrixLab/issues/141) (exact attribution between these two issues is unverified)
- **Unitree stop states:** The sport-mode enumeration includes "damping" (mode 7). Unitree's RL deploy has a passive state that uses damping. — [mybotshop H1-2 low-level](https://forum.mybotshop.de/t/unitree-h1-2-unitree-sdk-low-level/1460); [deepwiki unitree_rl_lab](https://deepwiki.com/unitreerobotics/unitree_rl_lab/5.7-dds-communication-and-types). Unitree's deploy instructions say "the robot will enter the damping mode and fall down, and the program will exit." — [unitree_rl_lab g1 deploy main.cpp](https://github.com/unitreerobotics/unitree_rl_lab/blob/main/deploy/robots/g1_23dof/main.cpp) (wording via search summary)
- **Unitree low-level mode:** Before low-level motor control you must turn off the high-level `sport_mode` service, so two command sources never conflict. — [unitree_ros2](https://github.com/unitreerobotics/unitree_ros2)
- **Berkeley Humanoid Lite:** The CAN protocol mimics CANopen. "The master sends out a HEARTBEAT frame. Upon receiving the frame, the slave will reset its safety watchdog timer." NMT frames set the requested mode. The docs give no timeout value and no expiry behaviour. — [BHL docs, CAN Communication](https://berkeley-humanoid-lite.gitbook.io/docs/in-depth-contents/can-communication)
- **Berkeley Humanoid Lite timing:** Actuator and IMU communication runs at 250 Hz and the RL policy at 25 Hz. The paper describes no watchdog, e-stop, fall handling or gantry. — [arXiv 2504.17249 (Apr 2025, RSS 2025)](https://arxiv.org/html/2504.17249v1)
- **Berkeley Humanoid (original, 2024)** uses EtherCAT for "accurate communication with minimum latency". — [arXiv 2407.21781](https://arxiv.org/pdf/2407.21781)
- **Agility Digit:** The third-generation robot had only a remote E-stop for functional safety. Agility later added an external safety controller and category 1 stop functionality "so that Digit could come to a controlled stop before power fully cut or if communication with the robot was lost". — [Agility, Built for the Real World](https://agilityrobotics.com/content/built-for-the-real-world). Later features include an on-robot E-stop, a wireless teach pendant with an integrated E-stop, and Functional Safety over EtherCAT (FSoE). — [Robotics 24/7](https://www.robotics247.com/article/agility_robotics_announces_new_features_capabilities_for_digit_humanoid_robot/Agility_Robotics)
- **Other robots on similar hardware:** Upkie's spine reports a distinct "timeout mode" (mode 11) when actuators stop receiving commands. — [upkie discussion #68](https://github.com/upkie/upkie/discussions/68)

### Inferences
- NOVA already has the core two-layer structure: a 100 ms action watchdog leading to DAMP, plus a 200 ms motor-side timeout leading to limp. What it lacks is a **heartbeat from every safety-relevant process** (policy, state estimator, joystick or e-stop bridge, CAN node) into a single supervisor. That supervisor should be able to force DAMP and record why.
- Unitree's 20 ms timeout and BHL's heartbeat both treat **silence as the fault**. NOVA's software e-stop is an event topic. It should become a periodic "OK to run" heartbeat, where missing heartbeats lead to DAMP, so that a dead joystick node or a lost Wi-Fi link stops the robot (dead-man semantics).
- Unitree's CRC and replay pitfalls suggest two checks for us: our action watchdog should check **message age or sequence number** (not just "a callback fired"), and frames with bad or stale content should increment a counter, not be dropped silently.
- A watchdog that cuts power with no recovery path, as on the Go2, is safe but painful to work with. NOVA's choice of DAMP with operator-only exit is the more practical design for a humanoid.

### Gaps
- We found no primary sources on ANYbotics/ANYmal, Boston Dynamics, PAL (TALOS/Kangaroo), Fourier, Booster, K-Scale (KOS) or MIT Cheetah/Humanoid watchdog structure. Searches for the Cheetah-Software SafetyChecker and SPIne timeout returned nothing citable. Reading the code of mit-biomimetics/Cheetah-Software and the K-Scale `kos` repos directly is the next step.
- We found no official Unitree figure for the G1/H1 motor-side timeout. The Go2's 20 ms figure comes from a community README.
- We found no source on what mature stacks monitor besides comm loss: loop-jitter thresholds, temperature-triggered actions, bus-voltage actions.

## E-stop design: hardware vs software, STO, wireless e-stops, standards

### Takeaway
Cutting actuator power (Cat 0 / STO) makes a humanoid fall, so the industry is moving to **Category 1 stops**: a controlled stop under power, then power removal. Digit does this with an external safety controller and FSoE. Research humanoids generally rely on "soft" damping-mode stops plus a harness. ISO 25785-1, the first standard for actively stable robots, is still a committee draft.

### Cited Findings
- **Digit's E-stop is Category 1:** When the emergency stop is pressed, power to the actuators is kept until the robot can stop gently without falling over. — [heise](https://heise.de/-10337270); [Agility](https://agilityrobotics.com/content/built-for-the-real-world)
- **The power-cut hazard:** FORT Robotics argues that "cutting power to the motors will cause a dangerous fall, potentially more dangerous than the hazard that originally required the stop". It advocates multiple levels of safety response and a deterministic wireless heartbeat. — [Machine Design / FORT Robotics](https://www.machinedesign.com/markets/robotics/article/55375922/fort-robotics-beyond-the-collision-why-dynamic-stability-is-the-next-frontier-in-humanoid-safety)
- **Stability is the top concern:** A group working on new humanoid standards ranks physical stability (not tipping over) as the No. 1 safety concern. — [MIT Technology Review, Jun 2025](https://www.technologyreview.com/2025/06/11/1118519/humanoids-safety-rules/amp/)
- **ISO 25785-1 scope:** ISO/CD 25785-1 (ISO/TC 299) covers safety requirements for industrial mobile robots with actively controlled stability, including legged and wheeled robots. It excludes ridden robots, exoskeletons and road vehicles. Part 2 (application integration) will follow. Status is committee draft. — [ISO 91469](https://www.iso.org/standard/91469.html). A secondary blog estimates 18–36 months from the May 2025 working draft to publication. This is unverified. — [i-scoop](https://www.i-scoop.eu/iso-25785-1-explained-and-what-it-means-for-humanoid-robot-safety/)
- **Damping is not a safe standing state:** Damping mode only removes stiffness in place, so a G1 standing without a crane will fall. — search summary of a G1 guide, corroborated by Unitree's deploy text ("enter the damping mode and fall down") — [unitree_rl_lab deploy](https://github.com/unitreerobotics/unitree_rl_lab/blob/main/deploy/robots/g1_23dof/main.cpp)
- **Boston Dynamics** is designing its bipeds to "brace for the inevitable" fall rather than trying to prevent every fall. — [TechCrunch, Apr 2024](https://techcrunch.com/2024/04/28/humanoid-robots-are-learning-to-fall-well/)

### Inferences
- A practical stop ladder for NOVA:
  - **Stop 2:** hold pose, policy paused.
  - **Stop 1:** controlled crouch or sit, then DAMP, then the power relay opens after a fixed delay (for example 1–3 s).
  - **Stop 0:** a hardware button cuts motor power directly, independent of the Pi.

  The hardware path must not depend on the Pi, ROS or CAN, for example a contactor or pre-charge relay on the motor bus driven by a latching mushroom switch plus a wireless receiver. The software e-stop topic then becomes the Stop 1/2 trigger.
- RobStride motors have no STO input that we know of, so a "hardware e-stop" in practice means opening the DC bus. On a QDD humanoid that leads to an uncontrolled fall plus back-EMF from the falling joints into the bus. Use it only with a gantry, or as a last resort.
- Wireless e-stops (FORT, HRI and similar) give the heartbeat or dead-man behaviour we lack: losing the link trips the stop.

### Gaps
- We did not fetch primary summaries of ISO 13849-1 (PL/Category), IEC 61508/62061 (SIL), or ISO 10218-1/2:2025, nor the IEC 60204-1 stop categories 0/1/2. The definition of Cat 1 above comes via Agility's wording.
- We found no FORT or HRI product specs (latency, heartbeat period, range). We found no sourced example of a university humanoid lab's e-stop wiring.

## Fall detection and safe-fall strategies

### Takeaway
Deployed stacks detect falls with simple thresholds: projected-gravity tilt, base or pelvis height, and non-foot contact, with hysteresis. The common response is an immediate damping mode (kp≈0, moderate kd). Recent research (SafeFall, Boston Dynamics) moves toward learned or protective falling. Gantry or crane use is standard during testing because damping alone means the robot falls.

### Cited Findings
- **SafeFall baseline:** When a fall is detected, the robot switches to damping mode (Kp≈0, Kd=10) with a constant target position and zero target velocity. SafeFall itself learns protective control. The paper notes that threshold-based detection (IMU readings against preset limits) was among the earliest approaches. — [SafeFall, arXiv 2511.18509 (Nov 2025)](https://arxiv.org/pdf/2511.18509)
- **RIPPLE fall definition:** A fall is excessive tilt (Rzz < 0.7, about 45.6° from upright), pelvis clearance below 0.35 m, or non-foot load-bearing contact above 1 N. — [arXiv 2611.34569](https://arxiv.org/pdf/2611.34569v1) (values from search snippet, not verified in full text)
- **HULKs humanoid (NAO):** A detected fall triggers Damping ahead of every other motion. Tilt detection uses hysteresis and debouncing. — [HULKs PR #2985](https://github.com/HULKs/hulk/pull/2985), [#2990](https://github.com/HULKs/hulk/pull/2990)
- **Go2 sim2real example:** Base roll and pitch from projected gravity beyond 60° is treated as an emergency stop, which switches to soft damping. — [GaganBhusal/unitree-go2-sim2real](https://github.com/GaganBhusal/unitree-go2-sim2real)
- **ROBOTIS AI SAPIENS** uses Damping at startup and as its failsafe state. — [ROBOTIS sim2real docs](https://docs.robotis.com/docs/systems/aisapiens/development_guide/sim2real/)
- **Legged mobile manipulator:** The baselines are "freezing" and "damping" the drives. The learned arm-assisted fall policy reduces damage. — [arXiv 2303.05486](https://arxiv.org/pdf/2303.05486)
- **Boston Dynamics:** The company is building in fall bracing rather than trying to avoid all falls. — [TechCrunch 2024](https://techcrunch.com/2024/04/28/humanoid-robots-are-learning-to-fall-well/); [IEEE Spectrum, falling robots](https://spectrum.ieee.org/falling-robots)
- **Unitree:** Testing stop paths without a harness or crane is discouraged because damping means a fall. — [unitree_rl_lab deploy](https://github.com/unitreerobotics/unitree_rl_lab/blob/main/deploy/robots/g1_23dof/main.cpp)

### Inferences
- NOVA's simplest first step is a fall detector in the 200 Hz node. Inputs:
  - projected-gravity z below about 0.7 (about 45°), or tilt rate above a threshold;
  - estimated pelvis height (from leg kinematics) below a threshold;
  - optionally, unexpected contact or torque saturation.

  Debounce over 2–5 cycles, then latch into DAMP. It reuses the existing DAMP machinery and black-box trigger.
- A later step: a scripted "protective pose" (knees flex, arms forward or tucked) before DAMP, or a learned fall policy. Both need sim validation first.
- Gantry tests should include deliberately triggering each fault path: watchdog, lost feedback, fall detector, e-stop.

### Gaps
- We found no sourced tilt or height thresholds from Unitree, Agility, Booster, K-Scale or ToddlerBot deployments.

## CAN bus reliability for actuators (RobStride, mcp251xfd on Pi)

### Takeaway
The verifiable practices are: one bus per limb at 1 Mbps (Berkeley Humanoid Lite uses 4 buses), attention to noise (split termination, common-mode chokes), and the motor-side `canTimeout` watchdog. On a **Pi 5 with mcp251xfd there is a known open regression**. Under heavy periodic traffic the driver logs "IRQ handler mcp251xfd_handle_tefif() returned -22", followed by TX/RX overruns and sometimes a bus that stops passing traffic. One reporter used a PiCAN FD at 1 Mbit. This is directly relevant to NOVA's TX-stuck detection.

### Cited Findings
- **Berkeley Humanoid Lite bus layout:** Each limb's actuators sit on their own 1 Mbps CAN 2.0 bus (4 buses), connected through USB-CAN adapters. The paper says each bus "allows up to 64 devices". — [arXiv 2504.17249](https://arxiv.org/html/2504.17249v1). Its troubleshooting shows can2 and can3 at 1 Mbit/s with sample point 0.750. Its docs link to guidance on decoupling, common-mode chokes and split termination for noise reduction. — [BHL CAN docs](https://berkeley-humanoid-lite.gitbook.io/docs/in-depth-contents/can-communication)
- **RobStride `canTimeout` (0x7028):** uint32, read/write, default 20000 (= 1 s, so units are 50 µs ticks / 20 kHz). 0 disables the watchdog. If it is non-zero and no commands arrive within the window, the motor enters reset mode. — search summary of RobStride manuals ([RS02 manual](https://www.scribd.com/document/932254889/ROBSTRIDE-02-Motor-Instruction-Manual), [RS01 manual PDF](https://cdn.shopify.com/s/files/1/0673/6848/5000/files/ROBSTRIDE_01_User_Manual.pdf?v=1775299640)). The griswaldbrooks interface notes that with 0, a motor keeps holding its last target when the bus dies. Team-ROBIT's interface arms CAN_TIMEOUT from `error_timeout_ms` (default 4000). — [griswaldbrooks/robstride_hardware_interface](https://github.com/griswaldbrooks/robstride_hardware_interface); [Team-ROBIT/robstride_hardware_interface](https://github.com/Team-ROBIT/robstride_hardware_interface)
- **RobStride fault feedback frame (comm type 21):** The fault word is in bytes 0–3, and non-zero means a fault. Bits include bit0 motor over-temperature, bit1 driver IC fault, bit2 undervoltage, bit3 overvoltage, and bit14 stall/I²t overload. RS00 thresholds: undervoltage below 12 V, overtemperature above 145 °C. Faults are cleared with a type-4 stop frame with Byte[0]=1. — search summary of RobStride manuals ([RS04](https://www.scribd.com/document/932254882/ROBSTRIDE-04-Motor-Instruction-Manual), [RS00](https://device.report/m/2e42a909a1575b641836a027c2f4a7f8a4841e2f2b37898548c87a4c67028947)). **Conflict:** RS02 extracts give 145 °C for the fault and 103 °C as a separate default threshold. The warning levels differ across models and firmware.
- **Seeed's "RobStride Control Library" page** lists MIT frame IDs (0x200+id) and error codes (0x01 timeout … 0x05 over-temp) that do not match RobStride's 29-bit private protocol. **Do not trust it.** — [Seeed wiki](https://wiki.seeedstudio.com/robstride_control/)
- **CubeMars (comparison):** "In MIT Mode, the motor does not actively send messages", so feedback is request/response. Lost replies are the only sign of a dead motor. — [CubeMars FAQ](https://www.cubemars.com/faq)
- **Pi 5 mcp251xfd regression ([raspberrypi/linux#6644](https://github.com/raspberrypi/linux/issues/6644)):**
  - **Trigger:** heavy periodic traffic, about 40% bus load with 128 periodic messages.
  - **Symptoms:** "IRQ handler mcp251xfd_handle_tefif() returned -22", then TX/RX overruns and sometimes a bus that stops passing traffic.
  - **Hardware:** a second reporter used a Pi 5 with a PiCAN FD at classic 1 Mbit (`dtoverlay=mcp251xfd,spi0-0,interrupt=25`).
  - **Kernels affected:** 6.6.74, 6.13 PREEMPT_RT and 6.12.75 (Apr 2026). The issue is still open.
  - **Workaround:** rolling back firmware/kernel (`rpi-update 1969fd7d6`) stopped the overruns.
  - **Suspected cause:** a later change, possibly the erratum DS80000789E workaround. The maintainer suspected a Pi 5-specific race from the different (Synopsys) SPI controller.
- **mcp251xfd TX FIFO erratum:** The maintainer has seen "Transmit Event FIFO buffer not empty" under high TX load. — [linux-can, Dec 2022](https://lore.kernel.org/linux-can/20221222130219.xrfnm54g6lfjozvs@pengutronix.de/T/)
- **Older mcp25xxfd TEF-interrupt errors on PiCAN FD Duo:** The driver blames SPI signal quality and suggests lowering the SPI clock. — [msperl/linux-rpi#6](https://github.com/msperl/linux-rpi/issues/6)
- **RT kernels and shared SPI interrupts:** SPI transfer timeouts occurred when the MCP2518FD shared SPI with other devices. A downstream fix for shared SPI interrupts landed. — [raspberrypi/linux#5096](https://github.com/raspberrypi/linux/issues/5096)
- **Dual-channel HAT on a Pi 4:** One channel went error-passive or bus-off when transmitting. The two channels worked wired to each other, which pointed to wiring or termination. — [Victron community](https://community.victronenergy.com/t/rpi-4-venusos-3-73-waveshare-can-hat-mcp251xfd-not-working/59426)

### Inferences
- **Check NOVA's kernel against #6644.** If NOVA's TX-stuck events correlate with "tefif() returned -22" or overruns in dmesg, it is likely this driver regression, not wiring. Mitigations:
  - lower per-bus load by splitting legs across the two Duo channels (already natural);
  - avoid bursts by spreading TX across the 5 ms period;
  - pin the kernel or firmware;
  - log `ip -details -statistics link` error counters (berr, restarts, bus-off) in the health monitor.
- **Bus load estimate.** A classic 1 Mbit extended frame (29-bit ID, 8 bytes) is about 130–160 bits with stuffing. At 200 Hz, 6 motors per bus, one command plus one reply each, that is about 2,400 frames/s, roughly 35% load. That sits near the #6644 trigger level. FD with BRS or fewer motors per bus lowers it. (Our own calculation, not sourced.)
- **Confirm canTimeout is actually set on every motor.** Read it back like the torque caps; 0 means "hold last target forever". RobStride's "reset mode" on timeout matches our "limp" assumption, but verify per model and firmware.
- **Decode the type-2 and type-21 fault bits** (undervoltage, over-temp, driver fault, I²t) into the black box and the health monitor, not just "fault -> DAMP".

### Gaps
- We could not extract text from the official RS03 manual PDF (no PDF tools on the Pi). The canTimeout units and fault bits come from search summaries of the manuals, so verify them in the PDF before relying on them.
- We found no sourced guidance on bus-load limits, ground isolation or error-counter policy from humanoid vendors. We found no RobStride-specific forum reports of MIT-mode issues.

## Thermal and power monitoring

### Takeaway
Thin public evidence. RobStride motors protect themselves (over-temp fault at 145 °C on RS00, undervoltage below 12 V, I²t stall bit), but these are trip points, not derating. None of the research humanoids we checked documents host-side thermal derating or brown-out handling. BHL explicitly lists thermal effects as understudied.

### Cited Findings
- **RobStride self-protection:** over-temperature fault bit (RS00 145 °C), undervoltage below 12 V, overvoltage bit, stall/I²t overload bit. — search summary of [RS00 manual](https://device.report/m/2e42a909a1575b641836a027c2f4a7f8a4841e2f2b37898548c87a4c67028947) / [RS04 manual](https://www.scribd.com/document/932254882/ROBSTRIDE-04-Motor-Instruction-Manual)
- **Berkeley Humanoid Lite:** 6S 4000 mAh LiPo for about 30 min, with a tethered supply for long sessions. The authors cite "insufficient study of thermal effects … during prolonged operation". — [arXiv 2504.17249](https://arxiv.org/html/2504.17249v1)

### Inferences
- **Host-side thermal derating.** Scale the torque cap or policy action limit linearly from a warning temperature (for example about 80% of the trip point) down to a floor. Trigger a controlled stop (crouch then DAMP) before the motor trips itself mid-stance, because a self-trip is effectively an uncontrolled Cat 0 on one joint.
- **Bus-voltage monitoring.**
  - **Warning:** low battery leads to a controlled stop.
  - **Fault:** sag below threshold leads to DAMP.
  - **Overvoltage:** watch for regen during falls or hard braking on a battery near full charge. Consider a brake resistor or TVS on the motor bus.
- **Brown-out.** The Pi and the motors should be on separate supplies, or the Pi on a hold-up supply. Then a motor-bus sag doesn't reboot the controller, which would leave motors running on canTimeout alone.

### Gaps
- We found no sourced temperature-derating curves or brown-out strategies from Unitree, ANYbotics, Agility or MIT. We found no data on regen overvoltage events in QDD humanoids during falls.
