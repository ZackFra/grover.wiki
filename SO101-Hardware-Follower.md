# SO-101 hardware follower — calibration and launches

Real follower on the Feetech USB bus (`feetech_ros2_driver`), shared calibration YAML, and how bringup differs from simulation. For **segfault / dead arm / `pkill`**, see **[SO101-Hardware-Troubleshooting.md](SO101-Hardware-Troubleshooting.md)**.

---

## Bringup (recommended)

```bash
conda activate grover
source /opt/ros/jazzy/setup.bash
source ~/GitHub/grover_ws/install/setup.bash

# after a bad crash:
# pkill -f "ros2_control_node|so101_bringup|move_group|rviz2"

ros2 launch launch/so101_bringup.launch.py is_sim:=False
```

HW path:

1. `scripts/configure_so101_follower_bus.py` — `SOFollower.configure()` parity on the serial bus
2. `so101_controller_hw.launch.py` — `so101_controllers_hw.yaml` (**ForwardCommandController**, not JTC; `update_rate: 100 Hz`)
3. `so101_moveit.launch.py` — `move_group`, RViz, and **`servo_node`** (loads `so101_servo.yaml`). Teleop's `joint_jog` path requires Servo; plan-and-execute via `move_group` is optional.

Teleop (second terminal):

```bash
./scripts/lerobot-teleop.sh
```

Defaults to **`--robot.action_type=joint_jog`** (MoveIt Servo). Pass `--robot.action_type=joint_position` for direct `ForwardCommandController` writes when you want maximum snap and don't need collision checking — see [SO101-Teleop-Tuning.md](SO101-Teleop-Tuning.md).

---

## Launch arguments (hardware)

| Argument | Default | Purpose |
|----------|---------|---------|
| `follower_serial_port` | `/dev/so101_follower` | USB device for xacro `usb_port` and Feetech configure |
| `start_trajectory_controllers` | `true` | If `false`, only `joint_state_broadcaster` (no arm/gripper holding) |
| `disable_servo_torque` | `false` | Passive Feetech joints; no position commands; torque off on init |

Examples:

```bash
ros2 launch launch/so101_bringup.launch.py is_sim:=False start_trajectory_controllers:=false
ros2 launch launch/so101_bringup.launch.py is_sim:=False disable_servo_torque:=true
```

---

## Calibration YAML

Motor IDs, homing, ranges, and related data:

- **`src/lerobot_description/config/so101_follower_calibration.yaml`**
- Loaded in xacro via **`so101_ros2_control.xacro`**
- `src/lerobot_controller/config/hardware/follower_joints.yaml` is a **symlink** to that file

Export LeRobot **`gi_jane.json`** after YAML edits using the script named in the YAML header (see **`lerobot_description`** package).

---

## Controllers: sim vs hardware

| Mode | Config file | Arm / gripper type | Update rate | Default teleop `action_type` |
|------|-------------|--------------------|-------------|------------------------------|
| Sim | `so101_controllers.yaml` | `ForwardCommandController` (both) | 50 Hz | `joint_jog` via Servo (also accepts `joint_position`) |
| HW | `so101_controllers_hw.yaml` | `ForwardCommandController` (both) | 100 Hz | `joint_jog` via Servo (also accepts `joint_position`) |

Sim and HW controllers are now structurally identical — both arm and gripper are `ForwardCommandController` with `interface_name: position`. JTC on Jazzy segfaults in both paths; see **[SO101-Simulation.md §2](SO101-Simulation.md#2-controllers-sim-is-now-fcc-not-jtc)** and [SO101-Hardware-Troubleshooting.md](SO101-Hardware-Troubleshooting.md). `update_rate` differs because the Feetech bus is faster than Gazebo physics at the moment.

MoveIt's `moveit_controllers.yaml` still references `FollowJointTrajectory` actions for **plan-and-execute** through `move_group`. Those actions are not provided by FCC, so RViz's *Motion Planning → Plan & Execute* hangs in both sim and HW. Teleop with `joint_jog` flows through **`servo_node`** which talks to `ros2_control` via the same `Float64MultiArray` topics as direct `joint_position`, so this is not a regression for teleop.

---

## Related

- [Architecture.md](Architecture.md) — full stack and repo layout
- [SO101-Simulation.md](SO101-Simulation.md) — Gazebo bringup, sim-only Servo / URDF tweaks
- [SO101-Teleop-Tuning.md](SO101-Teleop-Tuning.md) — Servo gains, jog band, jitter/lag fixes
- [SO101-Gripper-and-Torque.md](SO101-Gripper-and-Torque.md) — gripper squeeze and motor limits
- [SO101-D405-Camera.md](SO101-D405-Camera.md) — wrist RealSense D405 URDF integration
- [SO101-Hardware-Troubleshooting.md](SO101-Hardware-Troubleshooting.md) — failures and recovery
