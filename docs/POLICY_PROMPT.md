# Prompt for the Claude Code working on the policy (IsaacLab)

Copy everything below the line.

---

I'm building the Raspberry Pi low-level controller for NOVA (ROS 2 Jazzy, 200 Hz, RobStride
MIT mode). The Pi follows joint position targets from the Jetson and publishes observations.
Please extract the values below from ~/IsaacLab (walking/config/nova: walking_env_cfg.py,
morph_payload_env_cfg.py, the NOVA articulation/actuator cfg and the URDF/USD it loads).
Reply with **exact values and the file:line each came from**. Mark anything not found as
NOT FOUND, and do not guess.

**Interface the Pi already implements**
- Actions: topic `/nova/actions`, `nova_msgs/Actions {header, name[], position[]}`. These are
  joint-space targets AFTER `default + action * scale` (the Jetson applies the scale).
  Revolute in rad (the ankle as pitch + roll), prismatic in **mm** (0 = shortest, 85 max).
- Observations: `/nova/observations`, `nova_msgs/Observation` at 200 Hz. Per joint it carries
  position/velocity/effort/applied target; prismatic in mm. The IMU comes from a separate
  sensors node on the same topic (`source` field).
- The Pi applies, per tick: clamp to the joint range, then a cap on target speed (default
  5 rad/s), then PD with **zero target velocity**. No other filtering.

**What I need**
1. JOINT NAMES AND ORDER: exact names and order of the action vector and of the joint_pos /
   joint_vel observations (all 16), and the order of prismatic_targets.
2. ACTIONS: action term type, action_scale (per joint?), use_default_offset, raw-action
   clipping, any filtering/EMA, any action-delay randomization (range). Is last_action raw or
   processed? **What is the fastest rate at which processed targets change in practice
   (rad/s, per joint)?** I need it to set the Pi's rate cap above it.
3. DEFAULT POSE: init_state.joint_pos for all 16 joints, prismatics included (units!).
4. ACTUATORS per joint/group: actuator class, stiffness, damping, effort_limit, velocity_limit,
   armature, friction, and any randomization ranges.
5. LIMITS: joint position limits (URDF and any soft limits), prismatic range in metres, the
   prismatic rate limit, and how growth targets are generated in training.
6. CONVENTIONS: for every joint, the URDF axis and the physical meaning of positive motion
   (e.g. +hip_pitch = thigh forward?), and any left/right axis mirroring. Ankle: two serial
   revolute joints? Which one is the parent (roll then pitch?), axis directions. Prismatic: is
   0 the shortest and positive growing?
7. TIMING: sim dt, decimation, policy rate.
8. OBSERVATIONS: scaling/noise on each term; is joint_pos relative to the default; which bodies
   are used for foot contact and with what threshold.
9. REFERENCE TORQUES: per-joint torques while standing still at the default pose (lower body
   only, agnostic policy), to compare with the hardware.

**IMPORTANT: possible sim-to-real gap.** The real ankle is a parallel four-bar (crank 29.2 mm,
rod 197.3 mm, follower 63.2 mm, ground 213.96 mm; roll arm 62.17 mm). Geometrically it can
only swing about 0.96 rad of pitch IN TOTAL (shared with roll), and the gear ratio grows
toward the ends. The sim uses feet pitch +-0.87 and roll +-0.44. Please report how much of
that range the trained policy actually uses (e.g. percentiles of the feet_pitch / feet_roll
targets during walking). If it exceeds roughly +-0.4 pitch, the policy must be retrained with
the real limits.
