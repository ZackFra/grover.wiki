# SO-101 teleop tuning — `joint_jog` vs `joint_position`, jitter and lag fixes

This page documents the SO-101 leader teleop pipeline as it is **currently tuned** in `grover_ws` and how to adjust it when the follower jitters, lags, hunts on a single joint, or refuses to move. It assumes the bringup architecture from **[Architecture.md](Architecture.md)** and the hardware launch from **[SO101-Hardware-Follower.md](SO101-Hardware-Follower.md)**.

---

## 1. Pick a teleop path

| Path | Script | `action_type` | Pros | Cons |
|------|--------|---------------|------|------|
| **MoveIt Servo `joint_jog`** *(default)* | `./scripts/lerobot-teleop.sh` or `./scripts/lerobot-teleop.py` | `joint_jog` | Collision-aware (via MoveIt scene), acceleration-limited smoothing, joint-limit aware | Slightly more latency than direct write; needs `servo_node` from bringup |
| **Direct `joint_position`** | `lerobot-teleop.sh --robot.action_type=joint_position`, or edit `ActionType.JOINT_JOG` → `JOINT_POSITION` in `lerobot-teleop.py` | `joint_position` | Snappiest tracking through `ros2_control`; no Servo loop | No collision checking on the arm path; goal clamping only via `SO101ROSConfig` |
| **Native LeRobot bypass** *(baseline)* | `./scripts/lerobot-teleop-baseline.sh` | n/a (native `so101_follower`) | Direct Feetech writes; reference for "best feel possible" | No ROS, no RViz, no collision, no recording integration |

The `.sh` script just calls the `lerobot-teleoperate` CLI; the `.py` script builds the same configs in Python and calls `lerobot.scripts.lerobot_teleoperate.teleop_loop` directly. Use the Python entry point when you want to add custom observation processors, attach a debugger, or temporarily change `SO101ROSConfig` values without editing the package.

The default is `joint_jog`. Drop to `joint_position` only when you need maximum snap and accept no in-loop collision checking. Use the baseline for A/B comparing whether a slow / jittery problem is intrinsic to the hardware or introduced by the ROS pipeline.

Both ROS scripts honor `DISPLAY_DATA`. To reduce per-frame camera overhead:

```bash
DISPLAY_DATA=false ./scripts/lerobot-teleop.sh
```

---

## 2. How `joint_jog` actually drives the follower

```
leader pose (rad, absolute)
  → SO101ROSConfig clip to [min,max]_joint_positions
  → ros_interface: compute unitless velocity per joint
        cmd_i = clip(err_i / (jog_err * per_joint_err_scale_i),  -1, +1)
        where err_i = goal_i - present_i (from /joint_states)
  → optional EMA: cmd_i = alpha*cmd_i + (1-alpha)*prev_cmd_i
  → JointJog msg on /servo_node/delta_joint_cmds
  → Servo multiplies by scale.joint  →  rad/s velocity
  → AccelerationLimitedPlugin caps |Δv|/Δt by joint_limits.yaml max_acceleration
  → Float64MultiArray on /arm_controller/commands at controller_manager.update_rate (100 Hz HW)
```

Key takeaway: `joint_jog` is a **proportional feedback loop**. There is no integral term. Jitter comes from too-hot proportional gain or insufficient acceleration smoothing; lag comes from too-low gain or too-low acceleration cap.

The bridge also enforces a small **edge-stop epsilon**: if the follower is within `limit_eps` of a URDF limit (3 mrad default, 6 mrad for `shoulder_lift`) and the command would push further into the wall, the per-joint error is zeroed. This is what keeps `wrist_flex` from generating endless `Joint position limit reached` warnings when the leader hovers near the edge.

---

## 3. Tuning knobs (where they live)

| Knob | File | Effect |
|------|------|--------|
| `scale.joint` | `src/lerobot_moveit/config/so101_servo.yaml` | Servo's rad/s at unitless `cmd = 1.0`. Higher = faster top speed. Currently `10.0`; URDF velocity limit is also 10 rad/s so this is the ceiling. |
| `max_acceleration` (per joint) | `src/lerobot_moveit/config/joint_limits.yaml` | Limits how fast Servo's smoother can change velocity. Currently `100 rad/s²` (≈ 0 → 10 rad/s in 100 ms). Drop if joints overshoot or "kick"; raise if motion ramps too slowly. |
| `joint_jog_unitless_error_rad` | `SO101ROSConfig.ros2_interface` (in `lerobot-ros/lerobot_robot_ros/config.py`) | Error (rad) needed to command `|cmd| = 1.0`. **Smaller = snappier** (full speed for tiny errors), larger = softer / more damped. Currently `0.035` on HW. |
| `joint_jog_joint_error_scale` | same file | Per-joint multiplier on the band above. **>1 = softer for that joint** (good for hunting). Currently: `shoulder_pan 1.6`, `shoulder_lift 1.5`, `elbow_flex 1.3`, `wrist_flex 2.0`, `wrist_roll 2.0`. |
| `joint_jog_velocity_filter_alpha` | same file | EMA on outgoing unitless cmd; `1.0` = off. Leave at `1.0` and let the Servo smoother do the work. |
| `use_smoothing` + `smoothing_filter_plugin_name` | `so101_servo.yaml` | `true` + `AccelerationLimitedPlugin` is the current configuration. Butterworth was tried and reverted. |
| `incoming_command_timeout` | `so101_servo.yaml` | `0.5 s`. Long enough for low display-data teleop rates without zeroing between frames. |
| `joint_limit_margins` | `so101_servo.yaml` | `[0.0]`. Goal clipping already happens in the teleop bridge; a Servo margin only spams warnings at edges. |
| `check_collisions` | `so101_servo.yaml` | `false` by default. Flip to `true` only after motion is tuned; collisions can HALT Servo at rest if the SRDF disable list is incomplete. |
| `controller_manager.update_rate` | `src/lerobot_controller/config/so101_controllers_hw.yaml` | `100 Hz`. Drop to 50 Hz if the Feetech bus gets saturated; raise no further (forward command at 100 Hz already pushes the bus). |

`joint_limits.yaml` velocity / acceleration values are **also** used by MoveIt's plan-and-execute (RViz drag/plan). Raising them affects both Servo's smoother *and* planning speed.

---

## 4. Symptom → fix cheatsheet

### "Barely moves" or "really slow"

1. Confirm `servo_node` is running and receiving jog: `./scripts/check_servo_teleop.sh`. Both topics should show ~10–30 Hz.
2. `scale.joint` — should be `10.0` (URDF max). Lower values cap top speed.
3. `joint_jog_unitless_error_rad` — too large means the leader has to outrun the follower by a lot before Servo runs at full speed. Try `0.03` ↔ `0.04`.
4. `max_acceleration` in `joint_limits.yaml` — at low values (e.g. `5–30 rad/s²`) the smoother holds the follower's velocity well below `scale.joint` even when `cmd = 1.0`. `100 rad/s²` is the current sweet spot.
5. Compare against `lerobot-teleop-baseline.sh`. If baseline is also slow, it's the leader/follower hardware (bus rate, calibration); if baseline is fast, the difference is the ROS / Servo overhead.

### Single joint jitters or hunts back-and-forth

Most common cause: gain on that joint is too hot for the error band.

1. Bump that joint's entry in `joint_jog_joint_error_scale` by 0.2–0.5 (`1.5 → 1.8 → 2.0`). Higher = softer / wider proportional band on that joint only.
2. Optionally raise `joint_jog_velocity_filter_alpha` away from `1.0` (e.g. `0.6`) only for that joint via `joint_jog_joint_velocity_filter_alpha`. Prefer step 1 first.
3. If acceleration ringing is the cause (joint clicks in/out of saturation), reduce that joint's `max_acceleration` in `joint_limits.yaml`.

### Whole arm jitters

1. Reduce **global** `joint_jog_unitless_error_rad` is the wrong direction — that makes it *more* aggressive. Increase it slightly (`0.035 → 0.05`) and observe.
2. Check `use_smoothing: true` and that `AccelerationLimitedPlugin` is loaded.
3. Confirm Servo is actually publishing: `ros2 topic hz /arm_controller/commands` should be steady at ~100 Hz.

### Lags the leader by a constant offset

1. Decrease `joint_jog_unitless_error_rad` (`0.04 → 0.03 → 0.025`) — but watch for jitter creeping back in.
2. Increase `max_acceleration` so Servo can ramp velocity up faster.
3. Final possibility: leader frame rate. Run with `DISPLAY_DATA=false` and confirm jog input rate climbs in `check_servo_teleop.sh`.

### `Joint position limit reached on joints: <name>`

The follower is at/past the URDF limit on that joint, and the leader is still telling Servo to push further. Fix in this order:

1. **Widen the URDF limit** in `src/lerobot_description/urdf/so101_base.xacro` *and* `src/lerobot_description/urdf/so101_ros2_control.xacro` (`command_interface` `min`/`max`).
2. Mirror the new range in `SO101ROSConfig.{min,max}_joint_positions`.
3. Keep `joint_limit_margins: [0.0]` so Servo's own margin doesn't reintroduce spam.
4. Rebuild `lerobot_description` + `lerobot_moveit`, restart bringup *and* teleop.

The bridge has a per-joint `limit_eps` that already prevents the bridge from generating positive commands once the follower has parked at the wall — so this warning means *Servo's own copy* of the URDF limit is being hit. Both the limit and the bridge clip need to be widened together.

### Gripper instantly opens / can't close

`max_relative_target` was historically applied to the gripper joint, which would clamp the per-frame delta and force the gripper open. It is now `None` by default in `SO101ROSConfig`, and `max_relative_target` is only applied to arm joints. If you re-enable it, leave the gripper out.

### Servo silently does nothing

1. `ros2 node list | grep servo` — confirm `servo_node` exists.
2. `ros2 topic echo /servo_node/status --once` — `0` = OK, `5` = `HALT_FOR_COLLISION`. If `5`, your SRDF disable list is incomplete or `check_collisions` is true and the rest pose is in self-collision.
3. `ros2 topic hz /servo_node/delta_joint_cmds` — must be > 0 while teleop is running.
4. `ros2 topic hz /arm_controller/commands` — must be ≈ `controller_manager.update_rate`.

---

## 5. Current tuned values (reference)

These are the values committed in the workspace as of this writing. Use them as your "known good" starting point before tuning.

`src/lerobot_moveit/config/so101_servo.yaml` (hardware):

- `scale.joint: 10.0`
- `incoming_command_timeout: 0.5`
- `use_smoothing: true`
- `smoothing_filter_plugin_name: online_signal_smoothing::AccelerationLimitedPlugin`
- `joint_limit_margins: [0.0]`
- `check_collisions: false`

`src/lerobot_moveit/config/joint_limits.yaml`:

- `default_velocity_scaling_factor: 0.5`, `default_acceleration_scaling_factor: 0.5`
- `max_velocity: 10.0`, `max_acceleration: 100.0` (all joints)

`src/lerobot_controller/config/so101_controllers_hw.yaml`:

- `controller_manager.update_rate: 100 Hz`
- arm + gripper: `forward_command_controller/ForwardCommandController` with `interface_name: position`

`SO101ROSConfig.ros2_interface` (in `src/lerobot-ros/lerobot_robot_ros/lerobot_robot_ros/config.py`):

- `joint_jog_unitless_error_rad: 0.035`
- `joint_jog_velocity_filter_alpha: 1.0`
- `joint_jog_joint_error_scale: {shoulder_pan: 1.6, shoulder_lift: 1.5, elbow_flex: 1.3, wrist_flex: 2.0, wrist_roll: 2.0}`
- `min_joint_positions: [-1.91986, -2.35, -1.74533, -1.74533, -2.79253]`
- `max_joint_positions: [1.91986, 1.74533, 1.85, 1.74533, 2.79253]`

`SO101ROSConfig` (top-level):

- `mirror_leader_delta: False` — follower tracks leader absolute pose (not deltas from start)
- `convert_so101_leader_units: True` — leader degrees → radians for arm; leader 0–100 → `[0,1]` for gripper
- `max_relative_target: None`, `command_goal_filter_alpha: None`

---

## 6. Verifying changes

After editing any of these files:

```bash
# config.py is in lerobot-ros (Python install -e, no colcon rebuild needed)

# URDF / Servo / joint_limits / controller YAML changes require rebuild + relaunch:
colcon build --packages-select lerobot_description lerobot_moveit lerobot_controller
source install/setup.bash
pkill -f "ros2_control_node|so101_bringup|move_group|rviz2|servo_node"
ros2 launch launch/so101_bringup.launch.py is_sim:=False
# (other terminal)
./scripts/lerobot-teleop.sh
```

Then check rates and Servo status with `./scripts/check_servo_teleop.sh`.

---

## 7. Related docs

- [Architecture.md](Architecture.md) — pipeline diagram, `action_type` summary
- [SO101-Hardware-Follower.md](SO101-Hardware-Follower.md) — calibration + bringup
- [SO101-Hardware-Troubleshooting.md](SO101-Hardware-Troubleshooting.md) — segfault / dead arm / zombie processes
- [SO101-Gripper-and-Torque.md](SO101-Gripper-and-Torque.md) — gripper mapping (separate from arm tuning)
