# SO-101 hardware follower — calibration, launches, and LeRobot export

This note complements **[Architecture.md](Architecture.md)** for the **real follower** path: Feetech bus, **`feetech_ros2_driver`**, and one YAML file that feeds both ROS and (via export) LeRobot JSON. (Originating commits: `feature-real-hw` vs `main` in **grover_ws**.)

---

## 1. Single source of truth: `so101_follower_calibration.yaml`

**Path:** `src/lerobot_description/config/so101_follower_calibration.yaml`

- Loaded by **`urdf/so101_ros2_control.xacro`** with **`xacro.load_yaml`** when **`use_sim`** is false.
- **`src/lerobot_controller/config/hardware/follower_joints.yaml`** is a **symlink** to this file so the mandatory **Feetech configure** step (before `ros2_control_node`) uses the same IDs, offsets, ranges, and PID as the live URDF.

Per-joint fields mirror the usual Feetech / SO-101 tooling (see YAML comments): `id`, `homing_offset`, `range_min` / `range_max`, `p_coefficient`, `i_coefficient`, `d_coefficient`, `return_delay_time`, `acceleration`. The **gripper** entry may also set `max_torque_limit`, `protection_current`, and `overload_torque`.

After **any** edit to this file, rebuild or ensure share-space is updated, then restart hardware launches.

---

## 2. Export LeRobot `gi_jane.json` from the YAML

LeRobot expects per-motor JSON under your follower id (e.g. **`gi_jane`**). The workspace ships:

**`src/lerobot_description/scripts/so101_calibration_export_gi_jane.py`**

It maps **`gripper_joint`** → LeRobot key **`gripper`** and emits `drive_mode: 0` plus offset/range fields.

Example (after `colcon build` and `source install/setup.bash`):

```bash
python3 $(ros2 pkg prefix lerobot_description)/lib/lerobot_description/so101_calibration_export_gi_jane.py \
  -i $(ros2 pkg prefix lerobot_description)/share/lerobot_description/config/so101_follower_calibration.yaml \
  -o /path/to/grover_ws/config/robots/so_follower/gi_jane.json
```

Requires **PyYAML** (`pip install pyyaml`) if not already available.

---

## 3. Launch flags (hardware debugging)

These apply to **`launch/so101_bringup.launch.py`** and **`so101_controller_hw.launch.py`**:

| Argument | When to use |
|----------|-------------|
| **`start_trajectory_controllers:=false`** | Only **`joint_state_broadcaster`** runs — no stiff position hold from arm/gripper trajectory controllers. Useful while checking URDF offsets or MoveIt display. |
| **`disable_servo_torque:=true`** | URDF uses **passive** Feetech joints (no position command interfaces). Driver turns torque off on init; pose the arm by hand (calibration, mechanical checks). Implies trajectory controllers stay off. |

**MoveIt:** pass the **same** `follower_serial_port` and `disable_servo_torque` as the controller stack so **`move_group`** and RViz load the identical robot description.

---

## 4. MoveIt, RViz, and simulation time

For **Gazebo**, **`use_sim_time`** must be a real boolean on **`move_group`** and **RViz**, not a launch substitution string. Otherwise TF and `/joint_states` (sim time) disagree with RViz (wall time) and the model can look collapsed or wrongly oriented — easy to mistake for a bad URDF.

`so101_moveit.launch.py` resolves `is_sim` at runtime and sets **`use_sim_time`** accordingly; hardware uses wall time.

---

## 5. Xacro arguments (quick reference)

| Argument | Typical sim | Typical hardware |
|----------|-------------|------------------|
| `use_sim` | `true` | `false` |
| `usb_port` | ignored | follower serial device, e.g. `/dev/so101_follower` |
| `hardware_passive` | `false` | `true` only with `disable_servo_torque:=true` |

Gazebo launch passes **`use_sim:=true`** explicitly on the xacro command line.

---

## 6. Related

- **Architecture and teleop flow:** [Architecture.md](Architecture.md).
- **Gripper torque and leader vs follower behavior:** [SO101-Gripper-and-Torque.md](SO101-Gripper-and-Torque.md).
