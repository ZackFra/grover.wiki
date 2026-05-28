# SO-101 — troubleshooting (segfault, dead arm, stale processes)

Notes from bringing up the **real Feetech follower** *and* **the Gazebo simulation** on ROS 2 Jazzy with LeRobot leader teleop. Use this when the arm looks dead in RViz / Gazebo, controllers crash on start, or teleop does nothing after a previous crash. Most failures here are common to both targets.

For sim-specific bringup (initial positions, Servo smoothing off, sim diagnostics) see **[SO101-Simulation.md](SO101-Simulation.md)**.

---

## Symptoms we hit

| What you see | Likely cause |
|--------------|----------------|
| RViz / `robot_state_publisher` look fine, **arm does not move** | Stale `ros2_control_node` (or related) still running after a crash; and/or teleop publishing to the wrong interface |
| `ros2_control_node` **segfault** when spawning `arm_controller` (HW **or** sim) | `JointTrajectoryController::on_activate` null-deref at `+0x10` on Jazzy. Reproduces with Feetech driver and with `gz_ros2_control` regardless of `open_loop_control` / `interpolate_from_desired_state` / gains. Sim and HW both run `forward_command_controller/ForwardCommandController` as the workaround. |
| `[arm_controller]: Non-finite value received. Dropping message` in sim | `online_signal_smoothing::AccelerationLimitedPlugin` emits NaN on cycle 1 of joint_jog in sim. `use_smoothing: false` in `so101_servo_sim.yaml` — see [SO101-Simulation.md §4](SO101-Simulation.md#4-servo-smoothing-is-disabled-in-sim). |
| Sim arm starts at all zeros (flat, not folded) | `<param name="initial_value">` missing on `<state_interface>` blocks in `so101_ros2_control.xacro` sim section. See [SO101-Simulation.md §3](SO101-Simulation.md#3-initial-joint-positions-in-gazebo). |
| Teleop runs but follower is stiff / frozen / wrong | Old controllers still holding the USB serial port, or configure step never ran |
| `No module named 'lerobot'` when launching | `lerobot` imported inside a `.launch.py` — `ros2 launch` uses **system** `/usr/bin/python3`, not conda |
| `servo_node` repeatedly logs `Joint position limit reached on joints: <name>` | Follower is parked at/past URDF limit on that joint and Servo is being told to push further; widen the limit in `so101_base.xacro` + `so101_ros2_control.xacro` and keep `joint_limit_margins: [0.0]` in `so101_servo.yaml`. Re-check `min_joint_positions` / `max_joint_positions` in `SO101ROSConfig`. |
| `joint_jog` teleop "barely moves" or feels laggy | `max_acceleration` in `lerobot_moveit/config/joint_limits.yaml` too low, or `scale.joint` in `so101_servo.yaml` too low. See [SO101-Teleop-Tuning.md](SO101-Teleop-Tuning.md). |
| `joint_jog` teleop is jittery, oscillates on a single joint | Per-joint feedback gain too hot. Bump that joint's entry in `joint_jog_joint_error_scale` in `SO101ROSConfig` (higher = softer). |
| `servo_node` never publishes; teleop publishes but follower idle | Servo not started (only the `joint_position` path works without it). Confirm with `scripts/check_servo_teleop.sh` or `ros2 node list \| grep servo`. |
| RViz **Plan** works, **Execute** fails: `Action client not connected … arm_controller/follow_joint_trajectory` | FCC has no FollowJointTrajectory action. Confirm **`fcc_trajectory_adapter`** is running: `ros2 action list \| grep follow_joint_trajectory`. Rebuild `lerobot_controller` and relaunch bringup. See [SO101-MoveIt-Planning.md §3](SO101-MoveIt-Planning.md#3-fcc-trajectory-adapter-plan--execute-bridge). |
| RealSense `Incomplete video frame` / `Frame Corrupted` (~24% of frame) | USB bandwidth — D405 + Feetech on one extender. Plug camera direct to USB 3; profiles already at `424×240@15` in bringup. See [SO101-MoveIt-Planning.md §4.4](SO101-MoveIt-Planning.md#44-realsense-frame-drops-usb). |
| Octomap voxels / desk appear too high in RViz | Desk mapped in `base` frame; may be correct vs grid. Tune mount TF or crop desk from octomap — [SO101-MoveIt-Planning.md §4.3](SO101-MoveIt-Planning.md#43-ground--desk-height). |
| MoveIt launch crash: `Failed to handle type {'sensor_plugin': …}` | `sensors_3d.yaml` must use named sensor blocks (not inline dicts under `sensors:`). See `lerobot_moveit/config/sensors_3d.yaml`. |

Shutdown noise (MoveIt `move_group` segfault on Ctrl+C, `pal_statistics` “invalid context”) is usually **harmless** — see end of doc.

---

## Root causes (short)

1. **Controller type, both targets** — Both HW and sim originally used `JointTrajectoryController`. Activating `arm_controller` segfaults inside JTC on Jazzy regardless of driver (verified with Feetech and `gz_ros2_control`). HW uses **`so101_controllers_hw.yaml`** (`ForwardCommandController`, 100 Hz); sim now uses **`so101_controllers.yaml`** (`ForwardCommandController`, 50 Hz). See **[SO101-Simulation.md §2](SO101-Simulation.md#2-controllers-sim-is-now-fcc-not-jtc)**.
2. **Teleop must match controllers** — HW expects `Float64MultiArray` on `/arm_controller/commands` and `/gripper_controller/commands`, not `/joint_trajectory`. The `joint_jog` action type routes through `servo_node` (which then publishes `Float64MultiArray`); `joint_position` publishes directly. Use `scripts/lerobot-teleop.sh` or set `--robot.action_type=` accordingly.
3. **Zombie processes** — After a segfault or forced kill, `ros2_control_node`, bringup, MoveIt, `servo_node`, or RViz can keep running, block `/dev/so101_follower`, and make a **new** launch look broken even when the new config is correct.
4. **Feetech configure before `ros2_control`** — Native `so101_follower` runs `SOFollower.configure()` on the bus; the ROS stack does not. A one-shot configure must run **before** `ros2_control_node` opens the port. That runs via `scripts/configure_so101_follower_bus.py` from `launch/so101_bringup.launch.py` (`python3` subprocess with conda on `PATH`).
5. **URDF / `SO101ROSConfig` limits mismatch** — Servo loads limits from the URDF via MoveIt; `SO101ROSConfig.{min,max}_joint_positions` clip in the teleop bridge **before** publishing. If these disagree (e.g. wider URDF, narrower config), the follower will park early and Servo will warn whenever the leader pushes past the config edge.

---

## What we changed (fix summary)

| Piece | Change |
|-------|--------|
| `src/lerobot_controller/config/so101_controllers_hw.yaml` | **ForwardCommandController** for arm + gripper on HW, `update_rate: 100 Hz` |
| `so101_controller_hw.launch.py` | Loads HW yaml; passes `robot_description` into `ros2_control_node` |
| `lerobot-ros` | `action_type=joint_jog` publishes `JointJog` velocities to `/servo_node/delta_joint_cmds`; `joint_position` publishes `Float64MultiArray` directly |
| `scripts/lerobot-teleop.sh` | `gi_jane`, `--robot.action_type=joint_jog` (default), `convert_so101_leader_units=true`, optional `DISPLAY_DATA=false` |
| `scripts/lerobot-teleop-baseline.sh` | Native LeRobot bypass (no ROS, no Servo) for A/B comparison |
| `launch/so101_bringup.launch.py` | HW path: configure → HW controllers + **fcc_trajectory_adapter** → D405 → MoveIt |
| `lerobot_controller/lerobot_controller/fcc_trajectory_adapter.py` | FollowJointTrajectory → `/arm_controller/commands` bridge for Plan & Execute |
| `lerobot_moveit/config/sensors_3d.yaml` | D405 point cloud → octomap |
| `lerobot_description/worlds/so101_empty.sdf` + `config/d405_wrist_bridge.yaml` | Sim camera + topic remap |
| `lerobot_moveit/config/so101_servo.yaml` | `scale.joint`, `use_smoothing: true` + `AccelerationLimitedPlugin`, `joint_limit_margins: [0.0]`, `check_collisions: false` (default; flip on once tuned) |
| `lerobot_description/urdf/so101_base.xacro` + `so101_ros2_control.xacro` | Widened `shoulder_lift` lower to `-2.35`, `wrist_flex` to `±1.74533` |
| Recovery | Kill stale processes before relaunch (below) |

**Run sequence (hardware):**

```bash
conda activate grover
source /opt/ros/jazzy/setup.bash
source ~/GitHub/grover_ws/install/setup.bash

# If anything acted weird after a crash:
pkill -f "ros2_control_node|so101_bringup|move_group|rviz2"

ros2 launch launch/so101_bringup.launch.py is_sim:=false
# other terminal:
./scripts/lerobot-teleop.sh
```

Rebuild after controller package changes:

```bash
colcon build --packages-select lerobot_controller
source install/setup.bash
```

---

## Manual recovery — `pkill` when it happens again

Use this when you suspect **leftover processes** from a segfault, stuck launch, or “RViz OK but arm dead”:

```bash
pkill -f "ros2_control_node|so101_bringup|move_group|rviz2"
```

Optional: confirm nothing is still listening on the follower port:

```bash
lsof /dev/so101_follower   # or your `follower_serial_port:=` device
```

Then relaunch bringup and teleop (commands above).

**Do not** use `pkill` on unrelated ROS workspaces unless you intend to stop all of them; narrow the pattern if you run multiple robots.

---

## Quick checks

```bash
ros2 control list_controllers

ros2 topic echo /arm_controller/commands --once

ros2 topic hz /servo_node/delta_joint_cmds

ros2 node list | grep servo

./scripts/check_servo_teleop.sh
```

If configure failed, bringup logs will show the `configure_so101_follower_bus.py` step before `ros2_control_node` starts. Run the script by hand to debug:

```bash
conda activate grover
python3 scripts/configure_so101_follower_bus.py /dev/so101_follower
```

---

## Shutdown log spam (usually ignore)

Stopping the full stack (`Ctrl+C`) may print:

- `controller_manager.pal_statistics`: *context cannot be slept with because it's invalid*
- `move_group`: segfault in destructor (exit code -11)
- `rviz2`: *node's context is invalid*

If the arm and teleop worked **before** shutdown, this is teardown ordering on MoveIt/rclcpp, not a reason to change HW controllers. Use `pkill` only when **restarting** after a bad session, not because of these lines alone.

---

## Related docs

- [Architecture — SO-101 leader teleop and how to run](Architecture.md)
- [SO-101 simulation — Gazebo + ros2_control + Servo](SO101-Simulation.md)
- [SO-101 hardware follower — calibration and launches](SO101-Hardware-Follower.md)
- [SO-101 teleop tuning — Servo gains and jitter/lag fixes](SO101-Teleop-Tuning.md)
- [SO-101 gripper and torque — expected behavior](SO101-Gripper-and-Torque.md)
- [Intel RealSense D405 — wrist camera URDF integration](SO101-D405-Camera.md)

---

## Why `lerobot` is not imported in `.launch.py`

`ros2 launch` parses launch files with **system** `/usr/bin/python3`. Conda’s `(grover)` env does not apply to that interpreter. Feetech configure therefore runs as **`ExecuteProcess(cmd=["python3", "scripts/configure_so101_follower_bus.py", port])`** from `so101_bringup.launch.py` so the child process uses **`python3` on your shell `PATH`** (conda when activated).
