# NOVA control

Real-time motor control and safety for the **NOVA humanoid**. It runs on a Raspberry Pi 5 with ROS 2 Jazzy and drives RobStride motors over CAN.

One library, any limb:
- the **lower-body Pi** drives both legs (namespace `/nova`);
- the **upper-body Pi** drives both arms (namespace `/nova/upper`).

Each node:
- runs a 200 Hz loop in RobStride MIT mode;
- owns every safety decision;
- publishes every joint and motor reading;
- follows joint targets from a policy or a bench tool.

[![ci](https://github.com/Juan-Pablo-Espinosa/jp_ws/actions/workflows/ci.yml/badge.svg)](https://github.com/Juan-Pablo-Espinosa/jp_ws/actions)

| read this | for |
|---|---|
| **this README** | getting started: hardware, install, first run |
| [`docs/MANUAL.md`](docs/MANUAL.md) | **the handbook**: how everything works, and what to do in every situation |
| [`docs/COMMANDS.md`](docs/COMMANDS.md) | every command, its options and the usual combinations |
| [`learning/`](learning/README.md) | a course with exercises and a simulator; no robot needed |
| [`CONTRIBUTING.md`](CONTRIBUTING.md) · [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) · [`docs/TASKS.md`](docs/TASKS.md) | team workflow, interfaces and invariants, open tasks |
| [`docs/NOTEBOOK.md`](docs/NOTEBOOK.md) | the diary: current state, what is left |
| [`docs/RL_TRAINING_NOTES.md`](docs/RL_TRAINING_NOTES.md) | for policy training: signs, real limits, gains, actuator data, what to randomize |
| [`docs/REFERENCE.md`](docs/REFERENCE.md) | every detail of the node: safety behaviour, topics, policy interface, ros2_control |

> **Safety first.**
> - Only one program may talk to a CAN bus.
> - Keep the e-stop in hand and the limb supported.
> - Use the simulator first, then the weak level.
> - Never use full strength on the bench.
>
> Read the [golden rules](docs/MANUAL.md#golden-rules) before powering anything.

---

## 1. System overview

```mermaid
flowchart TB
  J["Jetson<br/>vision, language: NOT real-time"]
  subgraph LP["Lower-body Pi 5 · namespace /nova"]
    S["sensors node<br/>IMU, foot contacts (planned, S1)"]
    P["leg policy .onnx<br/>50 Hz (planned)"]
    C["nova_control<br/>200 Hz, owns the legs' safety"]
  end
  subgraph UP["Upper-body Pi 5 · namespace /nova/upper"]
    CU["nova_control<br/>200 Hz, owns the arms' safety"]
  end
  J -- "walk velocity, mode" --> P
  J -- "arm goals" --> CU
  S -- "IMU" --> P
  S -- "IMU (fall detection)" --> C
  C -- "joints, mode" --> P
  P -- "joint targets" --> C
  C -- "can0: right leg, ids 9-16<br/>can1: left leg, ids 1-8" --> LM[("16 leg motors")]
  CU -- "can0 / can1: arms, ids 17+" --> AM[("arm motors")]
```

**Who can stop the robot, fastest first** (details: [MANUAL §6](docs/MANUAL.md#6-every-safety-layer)):

```mermaid
flowchart LR
  subgraph fast["inside nova_control · checked every 5 ms"]
    W1["no new targets for 100 ms<br/>(ACTIVE)"]
    W2["motor silent 50 ms, fault bits,<br/>too hot, out of range, over-speed"]
    W3["fall: base tilt over 60° for 0.1 s"]
  end
  subgraph slow["outside · about 1 s"]
    H["nova_health<br/>reports only"] --> SV["nova_supervisor<br/>can only call damp"]
    HB["heartbeats: operator OK,<br/>Jetson, policy ..."] --> SV
  end
  OP["operator: novactl damp / estop"]
  W1 & W2 & W3 --> D(["DAMP<br/>motors soft, leg sinks slowly,<br/>only the operator leaves it"])
  SV --> D
  OP --> D
  M["each motor: no CAN frame for 200 ms"] --> L(["that motor goes limp by itself"])
  E["hardware e-stop button"] --> PC(["motor power cut,<br/>no software involved"])
```

**Modes** ([MANUAL §5](docs/MANUAL.md#5-modes-the-state-machine)):

```mermaid
stateDiagram-v2
  direction LR
  [*] --> DISABLED
  DISABLED --> ENABLING: enable
  DAMP --> ENABLING: enable
  ENABLING --> SOFT_START: caps written and read back
  SOFT_START --> STANDBY: default pose reached
  STANDBY --> ACTIVE: arm
  ACTIVE --> STANDBY: disarm
  ENABLING --> DAMP: fault
  SOFT_START --> DAMP: fault, damp, e-stop
  STANDBY --> DAMP: fault, damp, e-stop
  ACTIVE --> DAMP: fault, no actions 100 ms, fall, e-stop
  DAMP --> DISABLED: disable, or 3 s after an e-stop
  STANDBY --> DISABLED: disable
  ACTIVE --> DISABLED: disable
```
Any mode → DISABLED on `disable`, and when **all** motors go silent (power cut / hardware e-stop).

| package | what |
|---|---|
| `nova_motor_core` | ROS-free C++ core: RobStride protocol, CAN, config, **the controller and all its safety**, unit tests with simulated motors |
| `nova_control` | the ROS 2 node, configs, `novactl`, the `nova_health` monitor, systemd services |
| `nova_sim` | simulator: the real controller driving simulated motors |
| `nova_ros2_control` | optional ros2_control front-end over the same core |
| `nova_msgs` | messages and services |
| `tools/` | bench tools: move, check, characterize, trajectory tests |

## 2. Hardware setup

### What you need (per Pi)

| part | notes |
|---|---|
| Raspberry Pi 5 (8 GB) + active cooler | |
| PiCAN FD Duo (2 × MCP2518FD, 40 MHz) | `can0` = J2/CAN-B, `can1` = J1/CAN-A |
| **5 V / 5 A supply for the Pi** | official 27 W supply, or a 5 V / 5 A DC-DC from the battery. Keep it **separate from the motor supply**: an under-powered Pi glitches. |
| motor supply through a **hardware e-stop** | the e-stop cuts motor power. **[JP: voltage, fuse, wiring]** |
| CAN cable: twisted pair CAN-H / CAN-L + GND | **120 Ω termination at both ends** of each bus |
| RobStride motors with unique CAN ids | legs 1-16, arms 17+ |

### Wiring map (right leg, `can0`)

| id | joint | motor |
|---|---|---|
| 9 | `right_hip_pitch` | RS04 |
| 10 | `right_hip_roll` | RS03 |
| 11 | `right_hip_yaw` | RS06 |
| 12 | `right_upperleg_prismatic` (leadscrew) | RS00 |
| 13 | `right_knee_pitch` | RS04 |
| 14 | `right_lowerleg_prismatic` (leadscrew) | RS00 |
| 15, 16 | right ankle (2-motor linkage) | RS02 |

The left leg uses ids 1-8 on `can1`, in the same order. The bus runs at 1 Mbit/s with host id 0xFD.

### Pi setup (once)

**1. OS and CAN HAT.**
- Flash **Ubuntu Server 24.04 64-bit**.
- Add these lines to `/boot/firmware/config.txt`:
  ```
  dtparam=spi=on
  dtoverlay=mcp251xfd,spi0-0,oscillator=40000000,interrupt=25
  dtoverlay=mcp251xfd,spi0-1,oscillator=40000000,interrupt=05
  ```
- Reboot. `ip -br link show type can` must list `can0` and `can1`.

**2. ROS 2 Jazzy** (ros-base), installed from packages.ros.org. Then install:
```bash
sudo apt install python3-colcon-common-extensions python3-numpy python3-yaml
```

**3. Workspace.**
```bash
git clone https://github.com/Juan-Pablo-Espinosa/jp_ws.git ~/jp_ws
cd ~/jp_ws && source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
scripts/check_all.sh --sim            # build + all tests + simulator: must end "ALL CHECKS PASSED"
```

**4. Services.**
- `nova-can` brings the CAN interfaces up at boot, with automatic bus-off recovery.
- `nova-can-watchdog` resets a hung CAN interface when the node asks for it.

```bash
sudo src/nova_control/systemd/install_services.sh
sudo systemctl enable --now nova-can.service nova-can-watchdog.service
```

**5. Real-time setup.** This lets the 200 Hz loop run at real-time priority. Log out and back in afterwards.
```bash
echo "$USER - rtprio 95"         | sudo tee    /etc/security/limits.d/nova-rt.conf
echo "$USER - memlock unlimited" | sudo tee -a /etc/security/limits.d/nova-rt.conf
```

**6. Shell.** Add these lines to `~/.bashrc`:
```bash
source /opt/ros/jazzy/setup.bash && source ~/jp_ws/install/setup.bash
alias novactl=~/jp_ws/install/nova_control/lib/nova_control/novactl
```

## 3. First run

**Without a robot (anyone, any time).** Run the simulator in an isolated ROS domain:
```bash
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch nova_sim nova_sim.launch.py
novactl status                       # in a second terminal, same exports
```

**On the robot.** Power the motors with the e-stop in hand. Nothing moves until the step marked "first motion".
```bash
python3 tools/check_bus.py --skip-power        # every motor answers?
python3 tools/read_leg.py --once               # positions, temperatures
python3 tools/move.py make-config --leadscrews --ankle   # bench configs: weak / medium / strong / policy
ros2 launch nova_control nova_control.launch.py config_file:=$HOME/jp_ws/state/move_weak.yaml
ros2 run nova_control nova_health --print      # another terminal: robot health
python3 tools/move.py                          # another terminal: first motion, weak level
```

Which config each tool needs (and every argument): [`docs/COMMANDS.md` §0](docs/COMMANDS.md#0-which-config-for-which-tool-read-this-first).

A new limb or joint must be brought up step by step before any motion: zero, direction, range, slow test. Follow [MANUAL §18](docs/MANUAL.md#18-bringing-up-a-new-joint-or-a-new-limb).

## 4. Day to day

| task | command |
|---|---|
| build + test everything | `scripts/check_all.sh` (add `--sim` for the simulator scenarios) |
| status of every motor | `novactl status` |
| enable / arm / damp / off | `novactl enable` · `arm` · `damp` · `disable` |
| robot health | `ros2 run nova_control nova_health --print` or `ros2 topic echo /nova/health` |
| move the leg by hand | node on `move_weak.yaml`, then `python3 tools/move.py` |
| show it off (photos / video) | node on `move_policy.yaml`, then `python3 tools/showcase.py` |
| something went wrong | e-stop, then `novactl blackbox`, then [MANUAL playbooks](docs/MANUAL.md#17-situation-playbooks-if-x-happens-do-y) |

The full list is in [`docs/COMMANDS.md`](docs/COMMANDS.md).

## 5. Status (2026-12-06)

**Right leg, on the bench: every motor working.**
- Hips, knee and both leadscrews: characterized, limit-brake tests pass at the policy level.
- Ankle: mapped, signs checked, per-motor limits, enabled; sweep and demo pass on the leg.
- `tools/showcase.py` runs the whole leg (walking in the air, growing, poses) for photos / video.

**Not done yet:**
- **Left leg:** not built.
- **Exact zeros:** set by eye; a zeroing tool is coming.
- **Real-time setup** on the Pi, **IMU**, **foot contacts**, **fall detection**.
- **Policy:** not deployed. **Arms:** not brought up.

The details and the ordered to-do list are in [`docs/NOTEBOOK.md`](docs/NOTEBOOK.md).

The workspace is independent from the older `gr0x` stack; do not modify that one.
