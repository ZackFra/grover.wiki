# SO-101 simulation — Gazebo + ros2_control + MoveIt Servo teleop

How the SO-101 stack runs in **Gazebo Harmonic** under ROS 2 **Jazzy**, with the hardware leader still in the loop. Captures the configuration shape and pitfalls discovered while bringing sim teleop to parity with hardware.

For hardware bringup see **[SO101-Hardware-Follower.md](SO101-Hardware-Follower.md)**. For Servo gain tuning shared across sim/HW see **[SO101-Teleop-Tuning.md](SO101-Teleop-Tuning.md)**. For dead-arm / crash recovery see **[SO101-Hardware-Troubleshooting.md](SO101-Hardware-Troubleshooting.md)**.

---

## 1. End-to-end run

Same leader arm, same teleop script — only the bringup flag changes:

```bash
conda activate grover
source /opt/ros/jazzy/setup.bash
source ~/GitHub/grover_ws/install/setup.bash

# Terminal 1
ros2 launch launch/so101_bringup.launch.py is_sim:=True

# Terminal 2 (leader arm must be on /dev/so101_leader)
./scripts/lerobot-teleop.sh
```

`is_sim:=True` is the default. The bringup composes:

```
launch/so101_bringup.launch.py (is_sim:=True)
├── lerobot_description so101_gazebo.launch.py  → Gazebo + robot_state_publisher + gz spawn
├── lerobot_controller so101_controller.launch.py → arm_controller + gripper_controller + joint_state_broadcaster
└── lerobot_moveit so101_moveit.launch.py        → move_group + servo_node (so101_servo_sim.yaml) + RViz
```

You should see, in this order:

1. Gazebo window opens with the arm at the leader safe-pose (folded shoulder, elbow up — **not** flat at zero — see §3).
2. `[gripper_controller]: activate successful`
3. `[joint_state_broadcaster]` activated
4. `[arm_controller]: activate successful` (FCC, not JTC — see §2)
5. `[servo_node] Servo initialized successfully`
6. Teleop in terminal 2: `MoveIt Servo enabled (joint_jog).`, then per-frame `Teleop loop time: …`

If any of those don't appear, jump to §6.

---

## 2. Controllers: sim is now FCC, not JTC

Originally `arm_controller` in sim was `JointTrajectoryController` (JTC). On ROS 2 Jazzy, JTC `on_activate` **segfaults** with a null-pointer dereference at offset `+0x10` regardless of:

- `open_loop_control: true` (now-deprecated)
- `interpolate_from_desired_state: true` + zero PID gains
- Any single-joint vs multi-joint configuration

The crash signature in the launch log:

```
joint_trajectory_controller::JointTrajectoryController::on_activate(...)
Segmentation fault (Address not mapped to object [0x10])
```

This is the **same** bug as on the Feetech hardware path. The workaround in both places is the same: drop JTC for `forward_command_controller/ForwardCommandController`, and have MoveIt Servo emit `Float64MultiArray` directly.

`src/lerobot_controller/config/so101_controllers.yaml`:

```yaml
controller_manager:
  ros__parameters:
    update_rate: 50 # Hz
    arm_controller:     { type: forward_command_controller/ForwardCommandController }
    gripper_controller: { type: forward_command_controller/ForwardCommandController }
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster

arm_controller:
  ros__parameters:
    joints: [shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll]
    interface_name: position

gripper_controller:
  ros__parameters:
    joints: [gripper_joint]
    interface_name: position
```

`src/lerobot_moveit/config/so101_servo_sim.yaml` (mirror of `so101_servo.yaml` for HW):

```yaml
command_out_type: std_msgs/Float64MultiArray
command_out_topic: /arm_controller/commands
publish_joint_positions: true
publish_joint_velocities: false
publish_joint_accelerations: false
```

**Side effect:** MoveIt's `simple_controller_manager` (`config/moveit_controllers.yaml`) still describes both controllers as `FollowJointTrajectory`. That's correct for what MoveIt **wants** for `move_group` plan-and-execute, but the running controllers are FCC. RViz's *Motion Planning → Plan & Execute* will hang waiting for `/arm_controller/follow_joint_trajectory` — same trade-off as on HW. Teleop via `joint_jog` is unaffected.

If you want RViz planning back, the unblock path is a small JTC→FCC bridge node that consumes `JointTrajectory` and republishes per-cycle `Float64MultiArray` to `/arm_controller/commands`. Not currently in the workspace.

---

## 3. Initial joint positions in Gazebo

`gz_ros2_control` reads `<param name="initial_value">` on each `<state_interface>` to set Gazebo's starting joint pose. Without it, all joints start at `0.0`. The leader in real life rests near the safe-close pose (`shoulder_lift ≈ -100°`, `elbow_flex ≈ +90°`), so on cycle 1 Servo would see a ~1.8 rad position error on multiple joints simultaneously and the smoothing filter would NaN out (§4).

`src/lerobot_description/urdf/so101_ros2_control.xacro` (sim block) sets initial values matching `lerobot_moveit/config/initial_positions.yaml`:

```xml
<joint name="shoulder_lift">
  <command_interface name="position">
    <param name="min">-2.35</param>
    <param name="max">1.74533</param>
  </command_interface>
  <state_interface name="position">
    <param name="initial_value">-1.74524</param>
  </state_interface>
</joint>
<!-- ...same for the other five joints... -->
```

Verify with:

```bash
ros2 topic echo /joint_states --once
```

The `position` array should match `initial_positions.yaml`, not all zeros.

---

## 4. Servo smoothing is disabled in sim

Jazzy's `online_signal_smoothing::AccelerationLimitedPlugin` emits `NaN` on the first joint_jog cycle in sim, even with initial positions aligned. The downstream `arm_controller` (FCC) then prints:

```
[arm_controller]: Non-finite value received. Dropping message
```

…and drops every command. So `so101_servo_sim.yaml` runs with smoothing off:

```yaml
use_smoothing: false
# smoothing_filter_plugin_name: "online_signal_smoothing::AccelerationLimitedPlugin"
```

This is **sim-only**. The HW config (`so101_servo.yaml`) keeps `AccelerationLimitedPlugin` on — the bug only manifests in the sim path. Gazebo's own position controller (`position_proportional_gain: 0.1`, set by `gz_ros_control`) plus the `joint_jog_velocity_filter_alpha` knob in `SO101ROSConfig` provide enough damping that the arm doesn't ring without the smoother.

If you re-enable smoothing for some reason (e.g. testing a Servo update), be ready to revert.

---

## 5. What's the same as hardware

The rest of the teleop pipeline is identical to HW and tuned exactly the same way:

- **Servo `command_in_type`**, `scale.joint`, `joint_limit_margins`, `check_collisions` — see [SO101-Teleop-Tuning.md §3](SO101-Teleop-Tuning.md#3-tuning-knobs-where-they-live).
- **`SO101ROSConfig`** values for `joint_jog_unitless_error_rad`, per-joint `joint_jog_joint_error_scale`, `min/max_joint_positions` — same file for both, no sim override.
- **Lerobot-ros action_type:** `joint_jog` is the default. `joint_position` also works in sim (bypasses Servo, publishes `Float64MultiArray` straight to `/arm_controller/commands`).
- **Gripper:** `ForwardCommandController` on `/gripper_controller/commands` in both sim and HW. `gripper_action_type: trajectory` in `SO101ROSConfig` is **not** used on this code path; the bridge sees `gripper_use_forward_commands: True` and publishes `Float64MultiArray`.

---

## 6. Diagnostics when sim looks wrong

Run these in a fresh terminal while bringup + teleop are alive:

```bash
source ~/GitHub/grover_ws/install/setup.bash

ros2 control list_controllers
# expect: arm_controller, gripper_controller, joint_state_broadcaster, all active and FCC for the first two

ros2 topic echo /joint_states --once
# expect: 6 joints at the initial_positions.yaml pose, not all zeros

ros2 topic hz /servo_node/delta_joint_cmds
# expect: ~60 Hz while moving the leader

ros2 topic hz /arm_controller/commands
# expect: roughly matches Servo publish_period (100 Hz); 0 Hz means Servo didn't publish

ros2 topic echo /arm_controller/commands --once
# expect: Float64MultiArray with 5 finite floats; NaN/Inf means a smoothing/state issue

ros2 topic echo /servo_node/status --once
# expect: code=0 (NO_WARNING). Nonzero = halted (singularity, collision)
```

Common failures:

| Output | Diagnosis |
|---|---|
| `arm_controller` loaded as `joint_trajectory_controller/JointTrajectoryController` in the launch log | YAML cache stale. Confirm `install/lerobot_controller/share/lerobot_controller/config/so101_controllers.yaml` is a symlink to `src/`, rebuild with `--symlink-install` if not. |
| `[arm_controller]: Segmentation fault (Address not mapped to object [0x10])` | JTC again. Re-check that the controllers YAML actually shows `forward_command_controller/ForwardCommandController` for arm. |
| `/joint_states` shows all zeros | Initial values not applied — check the `<state_interface>` blocks in `so101_ros2_control.xacro`. Rebuild **`lerobot_description`** with `--symlink-install` and respawn the entity (full pkill + relaunch). |
| `[arm_controller]: Non-finite value received. Dropping message` | Smoother emitting NaN. `use_smoothing: false` in `so101_servo_sim.yaml`. |
| `[servo_node]: Waiting to receive robot state update.` repeats forever | `joint_state_broadcaster` not active. Usually means `arm_controller` crashed and took the controller_manager loop with it. Look earlier in the log for a segfault. |
| Teleop logs `MoveIt Servo enabled (joint_jog).` but arm in Gazebo doesn't move | `/arm_controller/commands` likely empty. `ros2 topic hz /arm_controller/commands` should be > 0. If 0, Servo isn't publishing — check `/servo_node/status` for halt codes. |
| Gripper moves but arm doesn't | Gripper bypasses Servo entirely (direct publish from lerobot-ros), so it works as long as the controller_manager is healthy. Arm-only failure usually means a problem in the Servo computation: check `/arm_controller/commands` for NaN or missing publish rate. |

---

## 7. Where to clean up before relaunch

After a crash or stale launch:

```bash
pkill -KILL -f 'ros2 launch' ; \
pkill -KILL -f 'gz sim' ; \
pkill -KILL -f 'gz_sim' ; \
pkill -KILL -f move_group ; \
pkill -KILL -f servo_node ; \
pkill -KILL -f rviz2 ; \
pkill -KILL -f spawner ; \
pkill -KILL -f ruby ; \
pkill -KILL -f parameter_bridge ; \
pkill -KILL -f robot_state_publisher
sleep 2
```

Gazebo's `ruby gz sim` workers can persist past the parent launch's SIGINT and silently bind controllers from the previous run; the broad pattern above clears them. Sandbox `permission denied` lines are harmless — those are root-owned watchdogs you can't touch from your user.

---

## 8. Pending items in sim

- **D405 camera sensor in Gazebo** — RViz shows the camera *frame* via `realsense2_description`, but Gazebo isn't generating fake depth/image streams yet. Would need a `<gazebo>` block with the `gz::sensors::DepthCameraSensor` and a corresponding `ros_gz_image` bridge. See [SO101-D405-Camera.md](SO101-D405-Camera.md) for the URDF side already in place.
- **MoveIt Plan & Execute in sim** — broken since the arm controller is FCC. A small JTC→FCC bridge node would restore it without going back to the crashing JTC.
- **`compute_link_inertia.py` payload-xyz** — the D405 payload position in the gripper inertial block is still a placeholder; see [SO101-D405-Camera.md §4](SO101-D405-Camera.md#4-mass-and-inertia-recalibration).

---

## 9. Related docs

- [Architecture.md](Architecture.md) — full stack and `action_type` summary
- [SO101-Hardware-Follower.md](SO101-Hardware-Follower.md) — HW bringup, calibration YAML
- [SO101-Teleop-Tuning.md](SO101-Teleop-Tuning.md) — Servo gains shared across sim and HW
- [SO101-Hardware-Troubleshooting.md](SO101-Hardware-Troubleshooting.md) — JTC crash details (HW), `pkill` recovery
- [SO101-D405-Camera.md](SO101-D405-Camera.md) — wrist camera URDF integration
