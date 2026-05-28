# Grover — SO-101 leader teleoperation architecture

This workspace is set up for **bilateral-style teleop**: a **physical SO-101 leader arm** (Feetech bus over USB) drives a **follower** in **ROS 2** — either the **simulated SO-101** in Gazebo or a **real follower** on the Feetech bus via **`feetech_ros2_driver`** and shared calibration YAML. **Xacro** selects sim vs hardware; calibration lives in **`lerobot_description`**; launches support optional **torque-off / passive** posing and **MoveIt `use_sim_time`** so RViz matches Gazebo when simulating (originating diff: `feature-real-hw` vs `main`).

**Stack:** ROS 2 **Jazzy**, LeRobot (Python **3.12**), Hugging Face `so101_leader` teleop + this repo’s `so101_ros` robot bridge.

### Credits (read this stack in order)

| Piece | Role | Repository |
|--------|------|------------|
| **SO-101 ROS accelerator** | SO-ARM101 in **ROS 2 Jazzy**: **Gazebo Harmonic**, **ros2_control**, **MoveIt 2**, RViz, package layout (`lerobot_description`, `lerobot_controller`, `lerobot_moveit`) | [Pavankv92/lerobot_ws](https://github.com/Pavankv92/lerobot_ws) |
| **LeRobot ↔ ROS bridge** | Python **`so101_ros`** / `ROS2Interface`: `JointTrajectory` to controllers, `joint_states` feedback, optional MoveIt-style configs in docs | This workspace vendors **[ZackFra/lerobot-ros](https://github.com/ZackFra/lerobot-ros)** (`grover.repos`). The same pattern is documented in upstream **[ycheng517/lerobot-ros](https://github.com/ycheng517/lerobot-ros)**. |
| **LeRobot core** | `so101_leader`, datasets, `lerobot-teleoperate` | [huggingface/lerobot](https://github.com/huggingface/lerobot) |

Grover’s **description / controller / MoveIt** packages may be forked or evolved from the **lerobot_ws** layout; the **Python bridge** is **lerobot-ros**, not part of lerobot_ws.

---

## 1. What you are running (leader → follower)

LeRobot owns **both sides of the bridge** in one process:

1. **`so101_leader`** reads the **leader** over **`--teleop.port`** (e.g. `/dev/so101_leader`), using motor calibration for your **`--teleop.id`**.
2. **`so101_ros`** maps leader pose to follower commands and reads **`joint_states`**:
   - **`action_type=joint_jog`** (default in **`scripts/lerobot-teleop.sh`**, HW + sim): publishes unitless joint velocity commands on **`/servo_node/delta_joint_cmds`**. **MoveIt Servo** integrates with acceleration-limited smoothing (HW) / passthrough (sim) + joint-limit / collision checks, then emits to the active arm controller. Best balance of safety and feel for SO-101 teleop.
   - **`action_type=joint_position`** (HW + sim): publishes **`Float64MultiArray`** directly to **`/arm_controller/commands`** on the **ForwardCommandController**. No Servo loop, no collision checking. Snappiest tracking; matches **`scripts/lerobot-teleop-baseline.sh`** (which uses native LeRobot **`so101_follower`** and skips ROS entirely).
   - **`action_type=joint_trajectory`** — no longer wired in this workspace. Both sim and HW use **`ForwardCommandController`** because `JointTrajectoryController::on_activate` segfaults on Jazzy in both paths. See **[SO101-Simulation.md §2](SO101-Simulation.md#2-controllers-sim-is-now-fcc-not-jtc)** and **[SO101-Hardware-Troubleshooting.md](SO101-Hardware-Troubleshooting.md)**.

Gripper always uses **`Float64MultiArray`** on `/gripper_controller/commands` (`ForwardCommandController`) in both sim and HW.

```mermaid
flowchart LR
  subgraph leader_hw [SO-101 leader hardware]
    USB[USB serial]
    BUS[Feetech bus]
    USB --> BUS
  end

  subgraph lerobot [lerobot-teleoperate]
    TL[so101_leader]
    RF[so101_ros / SO101ROS]
    TL --> RF
  end

  subgraph servo [MoveIt Servo &lpar;joint_jog only&rpar;]
    SV[servo_node]
    SV -->|Float64MultiArray| JTC_A
  end

  subgraph ros [ROS 2 follower]
    JTC_A[arm_controller]
    JTC_G[gripper_controller]
    JS[joint_states]
    JTC_A --> JS
    JTC_G --> JS
  end

  BUS --> TL
  RF -->|joint_jog: JointJog velocities| SV
  RF -->|joint_position: Float64MultiArray| JTC_A
  RF --> JTC_G
  JS -->|subscribe| RF
  JS -->|subscribe| SV
```

**Plan-and-execute MoveIt** (RViz Motion Planning → Plan & Execute) uses `move_group` + OMPL. Because JTC segfaults on Jazzy, execution goes through **`fcc_trajectory_adapter`**, which exposes `FollowJointTrajectory` actions and streams to FCC command topics. Planning-only (**Plan** button) works without Execute. See **[SO101-MoveIt-Planning.md](SO101-MoveIt-Planning.md)**.

Teleop via Servo is independent — do not run teleop during Plan & Execute.

For tuning the Servo path (gain, acceleration, per-joint softening, when to fall back to direct `joint_position`), see **[SO101-Teleop-Tuning.md](SO101-Teleop-Tuning.md)**.

**Jazzy note:** Do not use **`joint_trajectory_controller`** anywhere in this stack — its `on_activate` segfaults on both the Feetech follower and `gz_ros2_control` in sim, even with the deprecated `open_loop_control: true` removed. See **[SO101-Hardware-Troubleshooting.md](SO101-Hardware-Troubleshooting.md)** and **[SO101-Simulation.md §2](SO101-Simulation.md#2-controllers-sim-is-now-fcc-not-jtc)**.

**Sim note:** The `arm_controller`, `gripper_controller`, and Servo path in sim now mirror HW: both controllers are `ForwardCommandController`, and `so101_servo_sim.yaml` publishes `Float64MultiArray`. The full sim bringup, why Servo smoothing is disabled in sim, and how Gazebo initial positions are wired live in **[SO101-Simulation.md](SO101-Simulation.md)**.

**Wrist camera:** RealSense D405 on `Wrist_Roll_D405_Holder`. URDF, driver, and MoveIt octomap in **[SO101-D405-Camera.md](SO101-D405-Camera.md)**.

---

## 2. How to run (your usual flow)

### 2.1 Build and source ROS

```bash
cd /path/to/grover_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 2.2 Follower in simulation — two terminals

**Terminal 1 — Gazebo**

```bash
source /opt/ros/jazzy/setup.bash
source /path/to/grover_ws/install/setup.bash
ros2 launch lerobot_description so101_gazebo.launch.py
```

**Terminal 2 — Controllers** (required for `so101_ros`)

```bash
source /opt/ros/jazzy/setup.bash
source /path/to/grover_ws/install/setup.bash
ros2 launch lerobot_controller so101_controller.launch.py
```

For **real hardware** (`is_sim:=False`), prefer workspace bringup: it runs **`scripts/configure_so101_follower_bus.py`** (conda `python3` on `PATH`), then **`so101_controller_hw.launch.py`** with **`so101_controllers_hw.yaml`** (`ForwardCommandController`). The HW launch passes **`usb_port`** and **`hardware_passive`** into `so101.urdf.xacro` (see §2.4).

```bash
ros2 launch launch/so101_bringup.launch.py is_sim:=False follower_serial_port:=/dev/so101_follower
```

Direct controller launch (configure **not** run — only if you already configured the bus):

```bash
ros2 launch lerobot_controller so101_controller_hw.launch.py follower_serial_port:=/dev/so101_follower
```

**Optional launch flags (hardware):**

| Argument | Default | Purpose |
|----------|---------|---------|
| `start_trajectory_controllers` | `true` | If `false`, only **`joint_state_broadcaster`** starts — no arm/gripper holding torque (handy while checking offsets or RViz). |
| `disable_servo_torque` | `false` | If `true`, xacro builds **passive** Feetech joints (no position `command_interface`); driver disables servo torque on init; trajectory controllers are not started. |

Optional: `ros2 launch lerobot_moveit so101_moveit.launch.py` (RViz / planning only; not required for leader teleop). On hardware, pass the **same** `follower_serial_port` and `disable_servo_torque` as the controller launch so the URDF matches.

**Combined bringup** (sim or HW controllers + MoveIt + RViz):

```bash
ros2 launch launch/so101_bringup.launch.py
ros2 launch launch/so101_bringup.launch.py is_sim:=False
```

**Hardware timing** (after Feetech configure): `ros2_control` starts immediately, **D405 at +2 s**, **MoveIt + RViz at +8 s** so joint TF exists before the octomap subscribes to `/d405_wrist/depth/color/points`. D405 driver settings (IR off, `424×240@15`, `pointcloud.stream_filter:=2`, octomap MessageFilter behavior) are documented in **[SO101-D405-Camera.md](SO101-D405-Camera.md)** §7–§8.

After a crash or “dead arm,” kill stale processes before relaunch — see **[SO101-Hardware-Troubleshooting.md](SO101-Hardware-Troubleshooting.md)**.

Debug examples:

```bash
ros2 launch launch/so101_bringup.launch.py is_sim:=False follower_serial_port:=/dev/ttyUSB0 start_trajectory_controllers:=false
ros2 launch launch/so101_bringup.launch.py is_sim:=False follower_serial_port:=/dev/ttyUSB0 disable_servo_torque:=true
```

### 2.3 Python env + leader teleop — Terminal 3

```bash
source /opt/ros/jazzy/setup.bash
source /path/to/grover_ws/install/setup.bash
cd /path/to/grover_ws/src/lerobot-ros
pip install -e lerobot_robot_ros lerobot_teleoperator_devices
```

**SO-101 leader + ROS follower** — pick a path:

```bash
# Default: MoveIt Servo joint_jog (collision-aware, smooth)
./scripts/lerobot-teleop.sh

# Same defaults, but builds the lerobot configs in Python — easier to edit / debug.
./scripts/lerobot-teleop.py

# Native LeRobot bypass: direct Feetech writes, no ROS, no MoveIt (snappiest baseline)
./scripts/lerobot-teleop-baseline.sh
```

For a lower-overhead teleop frame rate, set `DISPLAY_DATA=false` before any script. The `.py` and `.sh` versions share identical defaults; edit the constants at the top of `lerobot-teleop.py` (or pass flags to `lerobot-teleop.sh`) if you need to deviate.

Raw CLI for ROS teleop (recommended: `joint_jog`):

```bash
lerobot-teleoperate \
  --robot.type=so101_ros \
  --robot.id=gi_jane \
  --robot.action_type=joint_jog \
  --robot.convert_so101_leader_units=true \
  --teleop.type=so101_leader \
  --teleop.id=gi_joe \
  --teleop.port=/dev/so101_leader \
  --display_data=true
```

Swap `--robot.action_type=joint_position` if you need maximum snap and don't want MoveIt Servo in the loop (no collision checking on the arm; gripper unchanged).

**You must set `convert_so101_leader_units=true` with the hardware leader.** Otherwise arm numbers are treated as **radians** and get clamped badly; joints can look "dead."

---

## 2.4 URDF / xacro: simulation vs hardware

`lerobot_description/urdf/so101.urdf.xacro` declares xacro arguments:

- **`use_sim`** — `true`: include Gazebo plugins block; **`ros2_control`** uses **`gz_ros2_control/GazeboSimSystem`**. `false`: no Gazebo snippet; hardware uses **`feetech_ros2_driver/FeetechHardwareInterface`**.
- **`usb_port`** — Feetech USB device path on the follower bus (e.g. `/dev/so101_follower`). Wired through hardware launch and MoveIt xacro mappings.
- **`hardware_passive`** — When true, Feetech joint blocks omit **`command_interface`** for position; the driver disables torque on init (manual posing / calibration). Must stay consistent with `disable_servo_torque` in launch files.

`so101_gazebo.launch.py` passes **`use_sim:=true`** explicitly so the model matches simulation.

**Kinematics / RViz:** `so101_base.xacro` base-link and related transforms were aligned with the **SO-ARM100 / SO101 reference URDF** so the arm does not appear twisted in RViz relative to meshes. Legacy **`<transmission>`** tags were removed; **`ros2_control`** owns the actuator interfaces.

---

## 2.5 Follower calibration (hardware)

Hardware motor IDs, homing offsets, ranges, PID, and gripper torque limits live in **`src/lerobot_description/config/so101_follower_calibration.yaml`**. The xacro **`so101_ros2_control.xacro`** loads this file with **`xacro.load_yaml`** (single source of truth).

`src/lerobot_controller/config/hardware/follower_joints.yaml` is a **symlink** to that YAML so the pre-configure step and driver agree.

To refresh LeRobot **`config/robots/so_follower/gi_jane.json`** after editing the YAML, run the installed export script (see YAML header or **[SO101-Hardware-Follower.md](SO101-Hardware-Follower.md)**).

---

## 3. Leader-specific configuration

### 3.1 Calibration (`--teleop.id`)

Leader motors need LeRobot calibration (JSON per motor: `id`, `homing_offset`, `range_min` / `range_max`, `drive_mode`). You may keep copies under workspace `config/teleoperators/so_leader/<id>.json`; install them where LeRobot expects for that id (see upstream LeRobot docs for cache layout).

### 3.2 Unit conversion (`convert_so101_leader_units`)

When enabled, **`SO101ROS.send_action`**:

- Converts **arm** joint commands from **degrees** (LeRobot leader convention) to **radians** for ROS.
- Maps **gripper** from the leader’s **0–100-style** normalized reading to ROS **`gripper.pos` ∈ [0, 1]** (open → closed), using:
  - **`gripper_leader_safe_close_raw`** — leader reading at your **visually safe** full close; **≤ this value** maps to **fully closed** in sim (`gripper_close_position`).
  - **`gripper_leader_open_raw`** — typically **100**; interpolates open vs closed between the two.

Defaults live in `lerobot-ros/lerobot_robot_ros/config.py` (`SO101ROSConfig`). Override on the CLI if your install supports it, e.g. `--robot.gripper_leader_safe_close_raw=…`.

### 3.3 Follower gripper limit vs mesh

**Expected behavior (leader torque, follower squeeze, motor limits):** see **[SO101-Gripper-and-Torque.md](SO101-Gripper-and-Torque.md)**.

**`gripper_close_position`** (radians) should match a **measured** safe close from the follower:

```bash
ros2 topic echo /joint_states --once
```

Use the **`gripper_joint`** entry in **`position[]`** (radians). Align **`ros2_interface.gripper_close_position`** with that; URDF / `ros2_control` **`lower`** can be slightly more negative for controller margin. The teleop **NORM** column for gripper is **not** the same as `joint_states` (different normalization).

### 3.4 URDF joint names (follower)

The ROS model uses LeRobot semantic names: `shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_roll`, **`gripper_joint`**. They must match **`so101_controllers.yaml`** (sim) or **`so101_controllers_hw.yaml`** (HW) and `SO101ROSConfig.arm_joint_names` / `gripper_joint_name`.

### 3.5 Arm limits vs leader range

`SO101ROSConfig` **`min_joint_positions` / `max_joint_positions`** clip commands before sending to ROS. They are kept in sync with URDF `<limit>` values in `so101_base.xacro` and the `command_interface` `min`/`max` in `so101_ros2_control.xacro` (sim block). Joints widened past stock CAD to fit hardware leader range:

| Joint | Lower (rad) | Upper (rad) | Notes |
|-------|-------------|-------------|-------|
| shoulder_pan | -1.91986 | 1.91986 | stock |
| shoulder_lift | **-2.35** | 1.74533 | widened lower; leader reaches farther "back" than stock CAD |
| elbow_flex | -1.74533 | 1.85 | widened both sides for leader poses |
| wrist_flex | **-1.74533** | **1.74533** | widened from ±1.658 to avoid Servo "joint position limit reached" spam |
| wrist_roll | -2.79253 | 2.79253 | stock |

If the leader reaches past these after deg→rad, the command is clipped at the URDF limit and the follower parks at the edge — Servo will only warn if the follower physically holds at the limit and is told to push further. **`joint_limit_margins: [0.0]`** in `so101_servo.yaml` so Servo respects URDF exactly without adding spam-prone safety buffer.

---

## 4. Repository layout (reference)

| Path | Role |
|------|------|
| `src/lerobot_description` | SO-101 URDF/xacro (sim vs hw), **`so101_follower_calibration.yaml`**, Gazebo launch, export script **`so101_calibration_export_gi_jane.py`**, meshes |
| `src/lerobot_controller` | **`so101_controllers.yaml`** (sim FCC; JTC segfaults on Jazzy), **`so101_controllers_hw.yaml`** (HW forward command); sim + HW launches; **`hardware/follower_joints.yaml`** → symlink to description calibration |
| `src/lerobot_moveit` | MoveIt SRDF, RViz, **`config/sensors_3d.yaml`** (D405 → octomap), OMPL-only launch; resolves **`use_sim_time`** and xacro **`usb_port` / `hardware_passive`** |
| `src/lerobot-ros` | `so101_ros`, `ROS2Interface` (`joint_trajectory` vs **`joint_position`**) |
| `launch/` | **`so101_bringup.launch.py`** — sim/HW selection, Feetech pre-configure on HW, staggered D405 (+2 s) and MoveIt (+8 s) on HW, includes MoveIt + Servo |
| `config/` | LeRobot calibration JSON (e.g. **`robots/so_follower/gi_jane.json`**, leader ids) |
| `scripts/` | **`lerobot-teleop.sh`** / **`lerobot-teleop.py`** (joint_jog via Servo; bash and Python entry points), **`lerobot-teleop-baseline.sh`** (native LeRobot, no ROS), **`check_servo_teleop.sh`** (sanity check Servo topics), **`configure_so101_follower_bus.py`** (Feetech register setup) |
| `grover.repos` | `vcs` imports (e.g. `lerobot-ros`, wiki) |

---

## 5. Alternatives (not the main focus)

- **Keyboard / gamepad** teleop: `--teleop.type=keyboard_joint` or gamepad types; **do not** use `convert_so101_leader_units` for those (commands are already in the right space for the bridge).
- **Native USB follower** (`so101_follower` in pure LeRobot): different stack; this doc is for **ROS follower** + **hardware leader**. `scripts/lerobot-teleop-baseline.sh` invokes this path for A/B comparison against the ROS Servo teleop pipeline.

---

## 6. Related docs and links

- **Simulation: Gazebo bringup, controller / Servo specifics, sim diagnostics:** [SO101-Simulation.md](SO101-Simulation.md).
- **Hardware follower: calibration YAML, torque-off mode, exporting `gi_jane.json`:** [SO101-Hardware-Follower.md](SO101-Hardware-Follower.md).
- **D405 wrist camera (URDF, driver params, octomap, MessageFilter / troubleshooting):** [SO101-D405-Camera.md](SO101-D405-Camera.md).
- **Segfault, dead arm, stale `ros2_control`, `pkill` recovery:** [SO101-Hardware-Troubleshooting.md](SO101-Hardware-Troubleshooting.md).
- **Gripper behavior, torque, and why we mirror `SOFollower.configure()`:** [SO101-Gripper-and-Torque.md](SO101-Gripper-and-Torque.md).
- **SO-101 in ROS 2 (Gazebo + MoveIt + ros2_control):** [Pavankv92/lerobot_ws](https://github.com/Pavankv92/lerobot_ws) — install, `rosdep`, launch commands for sim and MoveIt.
- **LeRobot ROS bridge (`so101_ros`, teleop helpers):** [ZackFra/lerobot-ros](https://github.com/ZackFra/lerobot-ros) (this workspace via `grover.repos`); reference upstream [ycheng517/lerobot-ros](https://github.com/ycheng517/lerobot-ros).
- Local: `src/lerobot-ros/README.md`.
- **LeRobot (leader, training, CLI):** [huggingface/lerobot](https://github.com/huggingface/lerobot).

---

*Focused on SO-101 **hardware leader** + ROS 2 **so101_ros** follower (sim or **Feetech hardware follower**); grover_ws semantic joint naming. ROS follower stack aligns with [lerobot_ws](https://github.com/Pavankv92/lerobot_ws); Python bridge from [lerobot-ros](https://github.com/ZackFra/lerobot-ros).*
