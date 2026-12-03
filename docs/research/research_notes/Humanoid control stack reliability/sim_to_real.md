# Sim-to-real deployment of RL locomotion policies on QDD humanoids (NOVA context)

Scope: RobStride QDD motors in MIT mode (motor-side PD, host targets at 200 Hz), IsaacLab-trained ONNX policy at 50 Hz on a Raspberry Pi 5. Measured on NOVA: strong stiction (breakaway 1.5-2.2x moving friction, e.g. knee 1.39 vs 0.78 N*m), near-zero viscous damping, gravity sag of several degrees, and 85-140 ms tracking lag on fast moves. The legs also have non-backdrivable leadscrews and a parallel-linkage ankle, and arm state arrives with a delay. Research date: 2026-12-02.

Note on method: I tried to benchmark ONNX Runtime on this Pi 5, but the host has no pip, venv or onnxruntime, so I took no local latency numbers (see the runtime Gaps).

---

## Q1. PD gains: must the deployed gains match training? How do teams choose them? Action scale and default pose

### Takeaway
The gains are part of the plant the policy learned. Groups deploy the same kp/kd, action scale and default pose as in training, and they write them into one shared config. If you retune gains on hardware, retrain, or at least fine-tune, with the new gains. A principled way to choose gains is from reflected inertia (armature) and a target natural frequency, as mjlab does for the G1. NOVA's hip-pitch kd (18) is far more damped than that rule gives.

### Cited Findings
- **Unitree G1 (unitree_rl_gym) training gains**, in N*m/rad and N*m*s/rad:
  - Stiffness: hip yaw/roll/pitch 100, knee 150, ankle 40.
  - Damping: hip 2, knee 4, ankle 2.
  - action_scale 0.25 (target = 0.25*action + default angle), decimation 4.
  - Default pose: hip pitch -0.1, knee 0.3, ankle pitch -0.2 rad.
  - Source: [unitree_rl_gym g1_config.py](https://raw.githubusercontent.com/unitreerobotics/unitree_rl_gym/main/legged_gym/envs/g1/g1_config.py)
- **The real-robot deploy config for the same G1 repeats those numbers exactly**: kps [100,100,100,150,40,40,...], kds [2,2,2,4,2,2,...], default_angles [-0.1,0,0,0.3,-0.2,0,...], action_scale 0.25, control_dt 0.02 (50 Hz). It also repeats the obs scales: ang_vel 0.25, dof_vel 0.05. This shows the practice of copying training gains, scales and default pose 1:1 to hardware — [unitree_rl_gym deploy_real/configs/g1.yaml](https://raw.githubusercontent.com/unitreerobotics/unitree_rl_gym/main/deploy/deploy_real/configs/g1.yaml)
- **legged_gym base defaults (Rudin et al., ETH/NVIDIA, 2021-22)**: action_scale 0.5, decimation 4, sim dt 0.005 s (so the policy runs at 50 Hz), clip_actions 100, clip_observations 100. Obs scales: lin_vel 2.0, ang_vel 0.25, dof_pos 1.0, dof_vel 0.05 — [legged_gym legged_robot_config.py](https://raw.githubusercontent.com/leggedrobotics/legged_gym/master/legged_gym/envs/base/legged_robot_config.py)
- **mjlab G1 (2025) derives gains from armature**:
  - `NATURAL_FREQ = 10 Hz * 2π`, `DAMPING_RATIO = 2.0`.
  - `STIFFNESS = ARMATURE * NATURAL_FREQ**2`, `DAMPING = 2 * DAMPING_RATIO * ARMATURE * NATURAL_FREQ`.
  - Armature is the reflected inertia of a two-stage planetary gearbox, computed from rotor inertias and gear ratios.
  - Per-joint action scale = `0.25 * effort_limit / stiffness`, which normalizes actions to a fraction of torque authority.
  - Effort limits: 25 / 88 / 139 / 5 N*m for the 5020 / 7520-14 / 7520-22 / 4010 actuators.
  - Source: [mjlab g1_constants.py](https://raw.githubusercontent.com/mujocolab/mjlab/main/src/mjlab/asset_zoo/robots/unitree_g1/g1_constants.py)
- **Berkeley Humanoid (2024) does not report its gains.** Actions are joint position targets, and the motor driver turns them into torque with a 25 kHz PD loop. Their main gain-related point is that randomizing "motor strength" or PD gains is a "lazy approach" that can lead to unnecessarily large ranges, so they avoid it and model the actuators instead — [Berkeley Humanoid, arXiv 2407.21781](https://arxiv.org/html/2407.21781)
- **Berkeley Humanoid Lite (2025)** ran its actuator tests with "identical position PD gains" to the robot but does not publish the values — [arXiv 2504.17249](https://arxiv.org/html/2504.17249)
- **Digit (Radosavovic et al., 2024) makes the gains part of the action.** The policy outputs PD setpoints for 16 joints plus PD gains for 8 leg joints; toe motors use fixed gains. Policy runs at 50 Hz, joint PD at 1 kHz — [arXiv 2303.03381](https://arxiv.org/html/2303.03381)
- **Gain mismatch is a real sim-to-real error source.** ASAP's SysID baseline searched per-joint kp and kd ratios for all 23 G1 joints, plus base CoM and mass offsets — [ASAP, arXiv 2502.01143](https://arxiv.org/html/2502.01143)
- **The same gains can behave differently in sim.** IsaacLab notes that implicit (solver-side) and explicit (model-side) PD can respond differently with identical gains, and that "policies trained with implicit actuators may need adjustment for explicit ones" — [IsaacLab actuators docs](https://isaac-sim.github.io/IsaacLab/main/source/concepts/actuators.html)
- **Fallback damping values in practice.** rl_sar's "passive mode" uses kp=0, kd=8 — [rl_sar README](https://github.com/fan-ziqi/rl_sar)

### Inferences
- **The gains must match.** The policy outputs position targets, and the tracking response (stiffness, sag, lag) is what it learned to compensate. Changing kp or kd on hardware changes the closed-loop plant, which is just as out-of-distribution as changing link masses.
- **A safe hardware-tuning loop:**
  1. Change the gains in one shared YAML/URDF-derived config.
  2. Retrain or fine-tune from the checkpoint.
  3. Re-export.
  4. Have the deploy code read gains, action scale, default pose and obs scales from the ONNX metadata or from the same YAML. Never hand-copy them.
- **NOVA's current gains, checked against the mjlab rule.** That rule gives kd/kp = 2ζ/ω ≈ 4/62.8 ≈ 0.064.

  | Joint | kp | kd | kd/kp | Compared with the rule |
  |---|---|---|---|---|
  | Hip yaw | 35 | 2.17 | 0.062 | Matches |
  | Knee | 75 | 7 | 0.093 | Somewhat higher |
  | Hip pitch | 75 | 18 | 0.24 | About 4x more damped |

  High kd plus motor-side velocity noise and a 200 Hz zero-order hold can explain part of the 85-140 ms lag on fast moves. Before training the final policy, compare kd values against the armature-based rule. Pick the gains once, then train with them.
- **Gravity sag of several degrees is expected** with kp around 75 on loaded joints: about 4 N*m of load at kp 75 gives about 3 degrees. The sag is not a problem if the simulation has the same masses and gains, because the policy learns the offset. It becomes a problem when sim masses or gains differ. One test: put the robot in a hanging or standing pose and check that the sim's static sag matches the real sag to within about 1 degree.
- **Action scale.** A larger action scale gives more authority but noisier targets. The mjlab rule (0.25*effort_limit/kp) keeps a unit action at about 25% of peak torque. The default pose sets the zero of the action space and the working point for the sag. Use the same default pose in training, in the deploy config, and in the "stand-up" interpolation target, and randomize it slightly (Berkeley randomized default joint position by ±0.05).

### Gaps
- Gain values for Berkeley Humanoid, Berkeley Humanoid Lite and ToddlerBot are not published in the papers I read.
- I found no published RobStride-specific gain recommendations.
- I did not verify the IsaacLab default G1 or H1 gains from the IsaacLab repo itself.

---

## Q2. Actuator modeling: what is enough for QDD (RobStride / CubeMars / Unitree)?

### Takeaway
For QDD actuators, recent humanoid work gets by without actuator networks. They use an explicit PD model with armature (reflected inertia), static/Coulomb plus viscous joint friction, torque-speed limits and a command delay, all identified with simple bench tests. Actuator networks (Hwangbo 2019) were needed for ANYmal's series-elastic actuators. NOVA's strong stiction and 85-140 ms lag argue for an explicit model (DCMotor or DelayedPD-style plus friction), not IsaacLab's default implicit PD with no friction.

### Cited Findings
- **Hwangbo et al. 2019 (ANYmal, SEA actuators): actuator network.**
  - An MLP with 3 hidden layers of 32 units maps a history of position errors and velocities to torque.
  - Training data was logged at 400 Hz, giving more than a million samples; validation error averaged 0.740 N*m.
  - The history length should be "sufficiently longer than the sum of all communication delays and the mechanical response time."
  - Source: [arXiv 1901.08652](https://arxiv.org/pdf/1901.08652) (via search snippets of the paper; I could not parse the PDF text in this session)
- **IsaacLab actuator models:**
  - ImplicitActuator (solver PD; the default).
  - IdealPDActuator: τ = kp(q_des-q) + kd(v_des-v) + τ_ff, clipped to ±τ_max.
  - DCMotor: the same PD, clipped to a four-quadrant torque-speed envelope set by `saturation_effort` (stall) and `actuator_velocity_limit` (no-load speed).
  - DelayedPDActuator: commands pass through a circular buffer, with the delay sampled from [min_delay, max_delay] physics steps at reset.
  - DelayedImplicitActuator.
  - RemotizedPDActuator: torque limit is a function of joint angle via a lookup table, which is relevant to linkages and leadscrews.
  - ActuatorNetMLP / ActuatorNetLSTM: output clipped by the DC-motor envelope.
  - Source: [IsaacLab actuators docs](https://isaac-sim.github.io/IsaacLab/main/source/concepts/actuators.html)
- **Friction and armature in IsaacLab:**
  - Joint friction acts independently of the PD command, as static `friction`, `dynamic_friction` and `viscous_friction`.
  - Armature is added to the joint-space inertia. More armature slows the response and widens the stability margin.
  - Set `joint_effort_limit` ≥ `actuator_effort_limit` on explicit groups, or torque is clipped twice. Implicit drives can go unstable with contacts, joint limits or large target jumps.
  - Source: [IsaacLab actuators docs](https://isaac-sim.github.io/IsaacLab/main/source/concepts/actuators.html)
- **IsaacLab actuator-net implementation.** The MLP variant keeps rolling buffers of joint position error and velocity. The LSTM variant keeps the history in its hidden state — [IsaacLab actuator_net source](https://isaac-sim.github.io/IsaacLab/develop/_modules/isaaclab/actuators/actuator_net.html)
- **Berkeley Humanoid (2024), QDD planetary actuators:**
  - Rotor inertia comes from CAD and is added as armature; table values span 6.1e-6 to 1.5e-4 kg*m².
  - The QDD ratio "introduces only minor friction uncertainties which are easy to model in joint space". Friction was characterized per actuator with "simple experiments."
  - Communication latency is 0.5-2 ms and was not simulated.
  - Open gaps they list: torque-current nonlinearity near saturation, and motor thermal protection.
  - Source: [arXiv 2407.21781](https://arxiv.org/html/2407.21781)
- **ToddlerBot (2025), Dynamixel servos:**
  - Uses MuJoCo's passive joint force τ = τ_f + d*q̇ (friction loss plus damping) with armature.
  - Friction and damping came from constant-speed backdrive tests. Armature came from spin-down energy, I = 2E/ω².
  - Nine parameters were fit jointly against real tracking, reaching 1.3° average tracking error. Same-model motors had nearly identical parameters.
  - Known gap: temperature effects near the performance limit caused falls in endurance tests.
  - Source: [arXiv 2502.00893](https://arxiv.org/html/2502.00893)
- **Data-driven residual (ASAP, 2025).** A learned delta-action model, trained in sim on real rollouts, beat SysID and residual-dynamics baselines. On real G1 motions the tracking error dropped from 61.2 to 50.2 (kick) and from 159 to 112 (out-of-distribution motion). The ankle showed the largest sim-to-real gap; they trained only a 4-DoF ankle delta model on 100 clips, because the full 23-DoF model needed 400+ clips — [arXiv 2502.01143](https://arxiv.org/html/2502.01143)
- **Static friction matters, per 2025 papers:**
  - A 2025 hexapod RMA paper found high friction-to-torque ratios and needed static-friction-aware randomization — [arXiv 2503.01255](https://arxiv.org/pdf/2503.01255)
  - A 2025 humanoid paper randomized joint static friction from 2 to 8 N*m, noting MuJoCo models only dry/Coulomb friction — [arXiv 2504.13619](https://arxiv.org/pdf/2504.13619)
  - On Bolt, the robot collapsed immediately on deployment without accurate joint friction modeling — [arXiv 2508.02194](https://arxiv.org/pdf/2508.02194)
  - (These three are from search-result summaries; I did not read the full papers.)
- **Duke Humanoid** tuned damping, friction and armature by system identification and then randomized around them — [arXiv 2409.19795](https://arxiv.org/pdf/2409.19795) (search summary)
- **Transmissions:** ToddlerBot models gears and linkages in MuJoCo with equality constraints and tendons, with a small reported gap — [arXiv 2502.00893](https://arxiv.org/html/2502.00893). Isaac Gym did not accurately simulate Digit's under-actuated closed chains; the authors used a stiff "virtual spring" instead — [arXiv 2303.03381](https://arxiv.org/html/2303.03381)

### Inferences
- **Minimum sufficient model for RobStride on NOVA**, per joint:
  - Armature: rotor inertia × gear ratio², from the datasheet or a spin-down test.
  - Static friction set to the measured breakaway torque (knee 1.39 N*m) and dynamic friction set to the measured moving friction (knee 0.78 N*m), via IsaacLab's `friction` / `dynamic_friction`.
  - Viscous friction about 0, as measured.
  - A DCMotor torque-speed envelope from RobStride datasheet stall torque and no-load speed.
  - Command delay matched to measured transport delay. Use DelayedPDActuator, or randomize with DelayedImplicitActuator.
  - Fitting to logged chirp and step responses, ToddlerBot-style, is a cheap way to tune all of these together.
- **Actuator network: probably not needed.** RobStride is a QDD with no series spring. Start with the explicit model and validate with replay (Q6). Consider an MLP actuator net or an ASAP-style delta model only if per-joint replay error stays large, which is most likely at the parallel ankle.
- **The measured 85-140 ms lag is probably not pure transport delay.** CAN round trips are a few ms (Berkeley measured 0.5-2 ms on EtherCAT; Booster measured 9-12 ms round trip). The lag on fast moves is more likely PD bandwidth, the high kd, stiction and saturation. If sim with matched gains, armature and friction reproduces the lag, the model is good enough. If sim responds much faster, find out whether the cause is delay or friction before randomizing it away.
- **Leadscrew prismatic joints are non-backdrivable**, so they behave like stiff position sources with low velocity limits. Model them as high-stiffness, high-friction joints with an accurate velocity limit, possibly via RemotizedPD if force varies with position. Alternatively, keep them out of the policy action space if they mostly set posture.
- **The parallel-linkage ankle:** either model the closed chain in sim (equality constraints), or map policy ankle pitch/roll targets to motor targets with exact kinematics in deploy code. With the mapping approach, the sim must apply joint-space torque limits that reflect the linkage, which vary with pose.

### Gaps
- I could not read Hwangbo 2019 in full to confirm the history timing details (the PDF text could not be parsed).
- I found no RobStride-specific friction or armature datasets.
- IsaacLab's docs say friction units are "backend-dependent", and I did not confirm the exact PhysX static/dynamic friction semantics.

---

## Q3. Domain randomization: what and how much

### Takeaway
Typical humanoid ranges:
- Floor friction about 0.1-2.0.
- Payload or base mass about ±1-5 kg.
- Motor strength ±5%.
- Latency 0-10 or 0-20 ms.
- Observation noise: joint position 0.01-0.05 rad, joint velocity 0.5-1.5 rad/s, angular velocity 0.1-0.2 rad/s, gravity/orientation 0.03-0.05.

The Berkeley group argues for identifying actuators and randomizing narrowly, instead of wide gain or strength randomization. For NOVA, randomize static and dynamic friction around the measured values, and randomize delay to cover the measured transport delay plus jitter.

### Cited Findings
- **humanoid-gym (2024), Table III:**
  - Noise (1σ): joint position 0.05 rad, joint velocity 0.5 rad/s, angular velocity 0.1 rad/s, Euler angles 0.03 rad.
  - System delay 0-10 ms (uniform).
  - Friction 0.1-2.0, motor strength 95-105%, payload ±5 kg.
  - Policy at 100 Hz, PD at 1000 Hz. Observations are stacked over 15 frames and include a gait clock (sin/cos of 2πt/C_T) and last actions.
  - Source: [arXiv 2404.05695](https://arxiv.org/html/2404.05695)
- **Berkeley Humanoid (2024), Table 6:**
  - Friction 0.2-1.25, restitution 0-0.1, base mass ±1.0.
  - Linkage mass ×0.9-1.1, joint friction ×0.9-1.1, joint armature ×1.0-1.05, default joint position ±0.05.
  - Noise: lin vel 0.1, ang vel 0.2, IMU 0.05; joint position 0.03 (hip), 0.05 (knee), 0.08 (foot flexion), 0.03 (foot abduction); joint velocity 1.5.
  - No latency simulated.
  - Sim vs real velocity tracking error: 0.051 vs 0.058 m/s (sagittal).
  - Source: [arXiv 2407.21781](https://arxiv.org/html/2407.21781)
- **legged_gym defaults:** noise dof_pos 0.01, dof_vel 1.5, lin_vel 0.1, ang_vel 0.2, gravity 0.05; friction 0.5-1.25; pushes every 15 s up to 1 m/s — [legged_gym config](https://raw.githubusercontent.com/leggedrobotics/legged_gym/master/legged_gym/envs/base/legged_robot_config.py)
- **unitree_rl_gym G1:** friction 0.1-1.25, added base mass -1 to +3 kg, pushes every 5 s up to 1.5 m/s — [g1_config.py](https://raw.githubusercontent.com/unitreerobotics/unitree_rl_gym/main/legged_gym/envs/g1/g1_config.py)
- **Booster Gym (2025):**
  - Sensor-to-actuator latency randomized over 0-20 ms; the measured robot round trip was 9-12 ms.
  - Joint stiffness, damping and friction are randomized, as are link mass and CoM (ranges not given).
  - Policy at 50 Hz.
  - Source: [arXiv 2506.15132](https://arxiv.org/html/2506.15132)
- **Digit (2024)** randomized dynamics, control parameters, physics, observation noise and observation delay, and found "a combination of dynamics, terrain, and delay randomization" key to transfer. The ranges are in the supplement — [arXiv 2303.03381](https://arxiv.org/html/2303.03381)
- **Over-randomizing hurts.** Excessive randomization "may hinder successful policy learning or lead to exceedingly conservative policies" — [Berkeley Humanoid](https://arxiv.org/html/2407.21781). Domain randomization can make policies overly conservative — [ASAP](https://arxiv.org/html/2502.01143)
- **Joint static friction** randomized 2-8 N*m on one humanoid — [arXiv 2504.13619](https://arxiv.org/pdf/2504.13619) (search summary)

### Inferences
- **Suggested starting ranges for NOVA** (my synthesis, not taken from a single source):
  - Static joint friction ×0.7-1.3 around the measured breakaway; dynamic friction ×0.7-1.3 around the measured moving value.
  - Armature ×0.9-1.1.
  - kp/kd ×0.9-1.1, only if the motors' internal gain scaling is uncertain.
  - Motor strength 0.9-1.0 (only downward, to cover heat and voltage sag).
  - Link mass ×0.9-1.1, base CoM ±2-3 cm.
  - Action/obs latency uniform 0 to (measured p99 latency + one 5 ms host period). With 200 Hz targets and a 50 Hz policy, about 0-25 ms is a defensible start.
  - Obs noise as in humanoid-gym or Berkeley.
- **Randomize the policy-step phase relative to the 200 Hz command clock.** A 50 Hz policy feeding a 200 Hz writer has up to 5 ms of extra phase jitter.

### Gaps
- Digit and ASAP randomization tables are in supplements or appendices I could not read.
- I found no published ranges specific to RobStride.

---

## Q4. Policy runtime on an embedded CPU (Raspberry Pi 5), observation building, safety wrappers

### Takeaway
Small locomotion MLPs run in well under 1 ms on embedded CPUs (Booster reports under 1 ms on the onboard CPU; Berkeley Humanoid Lite runs its MLP at 25 Hz on an Intel N95). At 50 Hz, compute on a Pi 5 is very unlikely to be the bottleneck, but I found no measured Pi 5 number for an MLP policy. Most deployment failures come from observation-building mismatches and missing safety logic, not inference speed.

### Cited Findings
- **Booster Gym:** JIT-compiled policies run on the robot's onboard CPU in "less than 1 ms" — [arXiv 2506.15132](https://arxiv.org/html/2506.15132)
- **Berkeley Humanoid Lite:** an Intel N95 mini PC runs the MLP policy at 25 Hz; actuators and IMU communicate at 250 Hz over 4 CAN buses at 1 Mbps — [arXiv 2504.17249](https://arxiv.org/html/2504.17249)
- **ToddlerBot:** the RL walking policy runs at 50 Hz on the Jetson Orin NX CPU — [arXiv 2502.00893](https://arxiv.org/html/2502.00893)
- **Berkeley Humanoid:** onboard Intel i7-1255U, policy at 50 Hz — [arXiv 2407.21781](https://arxiv.org/html/2407.21781)
- **The only Pi 5 number found is for a much larger network:** MobileNetV2 at about 52 ms FP32 and about 38 ms INT8 (informal blog) — [dev.to Pi 5 vs Jetson](https://dev.to/tildalice/raspberry-pi-5-vs-jetson-nano-mobilenet-inference-38ms-gap-1hb5)
- **ONNX Runtime threading:**
  - intra_op threads default to one per physical core, with affinity.
  - ORT_SEQUENTIAL is the default execution mode; parallel mode only helps branchy models.
  - Spinning is on by default (lower latency, more CPU). It can be disabled with `session.intra_op.allow_spinning=0` or bounded with `spin_duration_us` / `spin_backoff_max`.
  - Affinity can be set with `session.intra_op_thread_affinities`.
  - Source: [ONNX Runtime threading docs](https://onnxruntime.ai/docs/performance/tune-performance/threading.html)
- **ONNX Runtime's profiler** reports per-operator execution time in microseconds — [STM32MPU wiki on ORT profiling](https://wiki.st.com/stm32mpu/wiki/How_to_measure_the_performance_of_your_models_using_ONNX_Runtime)
- **rl_sar** (an open humanoid/quadruped deploy framework):
  - Backends: libtorch (.pt) or onnxruntime (.onnx).
  - `base.yaml` must match the physical joint order. Joint ordering must also match between the training repo (robot_lab) and the deploy config; on one robot the sim2sim and real mappings differ.
  - Per-robot FSM: interpolate to default pose, passive mode (kp=0, kd=8), enable/disable, e-stop.
  - Source: [rl_sar README](https://github.com/fan-ziqi/rl_sar)
- **Observation-building conventions that must be reproduced exactly:**
  - unitree G1 deploy: num_obs 47, ang_vel_scale 0.25, dof_vel_scale 0.05, cmd_scale [2.0, 2.0, 0.25], separate leg and arm motor-index maps — [g1.yaml](https://raw.githubusercontent.com/unitreerobotics/unitree_rl_gym/main/deploy/deploy_real/configs/g1.yaml)
  - humanoid-gym: sin/cos gait clock, last actions, and a 15-frame stack — [arXiv 2404.05695](https://arxiv.org/html/2404.05695)
  - legged_gym: obs clip 100, action clip 100 — [legged_gym config](https://raw.githubusercontent.com/leggedrobotics/legged_gym/master/legged_gym/envs/base/legged_robot_config.py)

### Inferences
- **Runtime recommendations for the Pi 5:**
  - Use ONNX Runtime in C++ or Python with `intra_op_num_threads=1` and sequential mode. A small MLP gains nothing from threads, and extra threads add jitter.
  - Pin the policy thread to one isolated core (e.g. `isolcpus` or taskset) with SCHED_FIFO. Keep the 200 Hz CAN writer on another core.
  - Disable spinning, or bound it, if it competes with the CAN thread.
  - Preallocate input and output tensors and reuse them; avoid per-step allocations and Python lists.
  - Alternative: export the MLP weights and run a hand-written C++ GEMV (Eigen). For a 3x256 MLP that is about 200k multiply-adds, so well under 1 ms. This removes the ORT dependency, though ORT is fine.
  - Measure p50/p99/max latency on the Pi over at least 100k calls before trusting it.
- **Observation pitfalls to guard against with unit tests (recorded sim obs vs deploy obs):**
  - Joint order: IsaacLab orders joints by breadth-first traversal of the asset tree, not by URDF order, so print `robot.joint_names` and store the order in the export.
  - Default-pose subtraction.
  - Scale factors.
  - Projected gravity sign and frame (IMU mounting rotation).
  - Base angular velocity frame.
  - "Last action" must be the raw, unclipped, unscaled policy output if that is what the training env stored.
  - Gait-clock period and phase reset.
  - Command scaling.
  - History stacking order (oldest-first vs newest-first).
  - Gravity sag and default-pose differences go into dof_pos.
- **Safety wrapper:**
  - Check for NaN/Inf in observations and actions, and switch to damping mode (kp=0, kd about 2-8) on any failure.
  - Clip actions to the training clip range, then clip the joint targets to joint limits minus a margin.
  - Rate-limit the change in targets per 5 ms writer tick.
  - Watchdog: hold position, then go to damping, if no new action arrives within 2 policy periods.
  - Tilt or roll check: go to damping if projected gravity z exceeds a threshold.
  - Torque or temperature checks from motor feedback (ToddlerBot and Berkeley flag thermal effects).
  - Soft start: interpolate from the current pose to the default pose over 2-3 s before enabling the policy.
  - Keep the rate limits loose enough that they do not change the closed-loop behavior the policy expects. Verify them in sim2sim with the wrapper in the loop.

### Gaps
- **No measured ONNX Runtime MLP or LSTM latency on a Pi 5 or Pi 4 was found.** A local benchmark was not possible: the Pi lacks pip/venv, and onnxruntime is not installed. This is an action item: install onnxruntime (aarch64 wheels exist on PyPI) and time the actual exported policy.
- I did not verify TFLite or plain-C++ comparisons with sources.

---

## Q5. Teacher-student or morphology-agnostic policies, and delayed observations from another computer (arm state)

### Takeaway
The common recipe is teacher-student or asymmetric actor-critic: a privileged critic or teacher sees friction, mass, pushes and contacts, while the student or actor uses only proprioceptive history. Delayed observations are handled by putting that delay, with jitter, into training.

### Cited Findings
- **humanoid-gym** uses an asymmetric actor-critic. The privileged state adds friction, body mass, base linear velocity, push force and torque, tracking difference, stance mask and foot contacts. The actor uses 15 stacked frames — [arXiv 2404.05695](https://arxiv.org/html/2404.05695)
- **Digit (2024)** distills a teacher MLP [512,512,256,128] into a 1.4M-parameter transformer student with a context of 16 observation-action pairs. Training combines RL with a KL term whose weight is annealed to zero by mid-training. Observation delay was among the randomized quantities — [arXiv 2303.03381](https://arxiv.org/html/2303.03381)
- **Booster Gym** randomizes sensor-to-actuator latency over 0-20 ms — [arXiv 2506.15132](https://arxiv.org/html/2506.15132)
- **ToddlerBot**, for its 10 Hz diffusion policy with about 100 ms latency, discards the first 3 of 16 predicted actions to compensate — [arXiv 2502.00893](https://arxiv.org/html/2502.00893)

### Inferences
- **Arm state from another computer.** Three options, in increasing cost:
  - (a) Do not observe arm joints in the leg policy. Treat arm motion as a disturbance, randomized in training (random arm targets, payload or CoM shifts). This is the most robust.
  - (b) Observe them, but in training delay those observation channels by a per-episode random delay covering the measured inter-computer latency plus jitter (e.g. 10-60 ms). Also drop or hold values randomly to imitate packet loss.
  - (c) Observe the arm's commanded targets instead of measured states, since those are known earlier.
  - With any of these, timestamp the arm packets and use a deterministic hold-last-value rule. Feed a stale-data flag, or zero the channels, after a timeout, and train with the same behavior.
- **Morphology-agnostic or cross-embodiment policies** add complexity with no clear benefit for one custom robot. A single-robot policy with a well-identified model and moderate randomization is the standard path in all the humanoid papers reviewed.

### Gaps
- I found no paper that specifically studies leg policies fed by delayed arm state from a separate computer. The recommendations above are inferences.
- I did not survey morphology-agnostic policies in depth (out of scope for the call budget).

---

## Q6. Validation workflow before hardware

### Takeaway
The standard ladder is:
1. Sim2sim: IsaacLab policy into MuJoCo, run by the actual deploy code.
2. Open-loop replay: compare sim and real joint tracking on identical command sequences.
3. Hanging or gantry tests with the policy in the loop and safety wrappers on.
4. Supported ground tests.

The deploy binary should be the same in sim2sim and on hardware.

### Cited Findings
- **humanoid-gym** calibrates MuJoCo to match the real robot by comparing sine-wave leg-swing trajectories and knee/ankle phase portraits across real, Isaac Gym and MuJoCo — [arXiv 2404.05695](https://arxiv.org/html/2404.05695)
- **Booster Gym** tests policies in MuJoCo (and Webots) before the robot — [arXiv 2506.15132](https://arxiv.org/html/2506.15132)
- **rl_sar** provides MuJoCo and Gazebo sim2sim with the same controller binary and FSM used on real robots, and warns that the sim and real joint mappings can differ — [rl_sar README](https://github.com/fan-ziqi/rl_sar)
- **ASAP** demonstrates sim2sim (IsaacGym to IsaacSim/Genesis) as a stand-in for sim2real. Open-loop replay error at a 1 s horizon was 80.8 for raw replay vs 37.9 with the delta model in IsaacSim — [arXiv 2502.01143](https://arxiv.org/html/2502.01143)
- **ToddlerBot** fits its actuator parameters by matching real vs sim tracking, reaching 1.3° average error — [arXiv 2502.00893](https://arxiv.org/html/2502.00893)
- **Digit** used Agility's simulator only to filter out unsafe policies before hardware — [arXiv 2303.03381](https://arxiv.org/html/2303.03381)

### Inferences
- **Concrete NOVA workflow:**
  1. **Actuator replay.** Log real joint responses to steps and chirps at the deploy gains (already partly done: friction, lag, sag). Replay the same target streams in IsaacLab and MuJoCo with the explicit actuator model. Target RMS error within a few degrees and similar lag (±20 ms).
  2. **Static sag check.** Hold a default pose and compare sim vs real joint offsets.
  3. **Observation parity test.** Run the deploy observation builder on sim state and compare element by element with IsaacLab's observation tensor.
  4. **Sim2sim.** Run the full deploy stack (ONNX, safety wrapper, 200 Hz writer, delays) against MuJoCo with the friction model and randomized latency.
  5. **Hanging test.** Run the policy with the robot suspended. Expect stepping-in-place without oscillation. Check NaN, watchdog and damping fallbacks deliberately.
  6. **Gantry or harness walking** with slack, then reduced slack.
  7. **Log everything** (obs, actions, targets, motor feedback, timing) for ASAP-style residual fitting if gaps remain.

### Gaps
- I found no published quantitative pass/fail thresholds for hanging or gantry tests.
- I did not read the humanoid-gym sim2sim script in full to quote its specific settings.
