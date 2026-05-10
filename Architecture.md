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
2. **`so101_ros`** sends **follower** commands as **`JointTrajectory`** messages to `ros2_control`, and reads **`joint_states`** from the follower (sim or hardware).

There is **no ROS topic** that republishes the leader as `JointStates`; the **Python app** maps leader pose → follower commands every control cycle.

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

  subgraph ros [ROS 2 follower]
    JTC_A[arm_controller]
    JTC_G[gripper_controller]
    JS[joint_states]
    JTC_A --> JS
    JTC_G --> JS
  end

  BUS --> TL
  RF -->|/arm_controller/joint_trajectory| JTC_A
  RF -->|/gripper_controller/joint_trajectory| JTC_G
  JS -->|subscribe| RF
```

**MoveIt** is **not** on this path. `move_group` does not see leader commands; teleop talks **straight to** `joint_trajectory_controller`. MoveIt is optional for planning, RViz, or servo experiments.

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

For **real hardware** (`is_sim:=False`), `so101_controller_hw.launch.py` runs follower Feetech configure automatically **before** `ros2_control_node`, passes **`usb_port`** and **`hardware_passive`** into `so101.urdf.xacro`, and can skip trajectory controllers or run **torque-off** mode (see §2.4).

```bash
ros2 launch lerobot_controller so101_controller_hw.launch.py follower_serial_port:=/dev/ttyUSB0
```

**Optional launch flags (hardware):**

| Argument | Default | Purpose |
|----------|---------|---------|
| `start_trajectory_controllers` | `true` | If `false`, only **`joint_state_broadcaster`** starts — no arm/gripper holding torque (handy while checking offsets or RViz). |
| `disable_servo_torque` | `false` | If `true`, xacro builds **passive** Feetech joints (no position `command_interface`); driver disables servo torque on init; trajectory controllers are not started. |

Optional: `ros2 launch lerobot_moveit so101_moveit.launch.py` (RViz / planning only; not required for leader teleop). On hardware, pass the **same** `follower_serial_port` and `disable_servo_torque` as the controller launch so the URDF matches.

Or use one combined launch for controllers + MoveIt:

```bash
ros2 launch launch/so101_bringup.launch.py
```

For real hardware:

```bash
ros2 launch launch/so101_bringup.launch.py is_sim:=False follower_serial_port:=/dev/ttyUSB0
```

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

**SO-101 leader + ROS follower** (replace port and teleop id to match your machine and calibration):

```bash
lerobot-teleoperate \
  --robot.type=so101_ros \
  --robot.id=my_follower \
  --robot.convert_so101_leader_units=true \
  --teleop.type=so101_leader \
  --teleop.id=gi_joe \
  --teleop.port=/dev/so101_leader \
  --display_data=true
```

A copy-paste wrapper lives at workspace root: **`scripts/lerobot-teleop.sh`** (adjust `--teleop.id` / ports to match your machines).

**You must set `convert_so101_leader_units=true` with the hardware leader.** Otherwise arm numbers are treated as **radians** and get clamped badly; joints can look “dead.”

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

The ROS model uses LeRobot semantic names: `shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_roll`, **`gripper_joint`**. They must match `so101_controllers.yaml` and `SO101ROSConfig.arm_joint_names` / `gripper_joint_name`.

### 3.5 Arm limits vs leader range

`SO101ROSConfig` **`min_joint_positions` / `max_joint_positions`** clip commands before sending to ROS. They were widened for leader poses (e.g. shoulder/elbow) so teleop is not stuck on the rail. If a joint still saturates, compare leader degrees (after `radians()`) to URDF limits in `so101_base.xacro` / `so101_ros2_control.xacro`.

---

## 4. Repository layout (reference)

| Path | Role |
|------|------|
| `src/lerobot_description` | SO-101 URDF/xacro (sim vs hw), **`so101_follower_calibration.yaml`**, Gazebo launch, export script **`so101_calibration_export_gi_jane.py`**, meshes |
| `src/lerobot_controller` | `so101_controllers.yaml`, sim + **HW** controller launches; **`hardware/follower_joints.yaml`** → symlink to description calibration |
| `src/lerobot_moveit` | MoveIt SRDF, RViz; resolves **real `use_sim_time`** and xacro **`usb_port` / `hardware_passive`** |
| `src/lerobot-ros` | `so101_ros`, `ROS2Interface`, leader unit handling |
| `config/` | LeRobot calibration JSON (e.g. **`robots/so_follower/gi_jane.json`**, leader ids) |
| `scripts/` | **`lerobot-teleop.sh`** helper |
| `grover.repos` | `vcs` imports (e.g. `lerobot-ros`, wiki) |

---

## 5. Alternatives (not the main focus)

- **Keyboard / gamepad** teleop: `--teleop.type=keyboard_joint` or gamepad types; **do not** use `convert_so101_leader_units` for those (commands are already in the right space for the bridge).
- **Native USB follower** (`so101_follower` in pure LeRobot): different stack; this doc is for **ROS follower** + **hardware leader**.

---

## 6. Related docs and links

- **Hardware follower: calibration YAML, torque-off mode, exporting `gi_jane.json`:** [SO101-Hardware-Follower.md](SO101-Hardware-Follower.md).
- **Gripper behavior, torque, and why we mirror `SOFollower.configure()`:** [SO101-Gripper-and-Torque.md](SO101-Gripper-and-Torque.md).
- **SO-101 in ROS 2 (Gazebo + MoveIt + ros2_control):** [Pavankv92/lerobot_ws](https://github.com/Pavankv92/lerobot_ws) — install, `rosdep`, launch commands for sim and MoveIt.
- **LeRobot ROS bridge (`so101_ros`, teleop helpers):** [ZackFra/lerobot-ros](https://github.com/ZackFra/lerobot-ros) (this workspace via `grover.repos`); reference upstream [ycheng517/lerobot-ros](https://github.com/ycheng517/lerobot-ros).
- Local: `src/lerobot-ros/README.md`.
- **LeRobot (leader, training, CLI):** [huggingface/lerobot](https://github.com/huggingface/lerobot).

---

*Focused on SO-101 **hardware leader** + ROS 2 **so101_ros** follower (sim or **Feetech hardware follower**); grover_ws semantic joint naming. ROS follower stack aligns with [lerobot_ws](https://github.com/Pavankv92/lerobot_ws); Python bridge from [lerobot-ros](https://github.com/ZackFra/lerobot-ros).*
