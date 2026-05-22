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
2. `so101_controller_hw.launch.py` — `so101_controllers_hw.yaml` (**ForwardCommandController**, not JTC)  
3. MoveIt + RViz (optional for teleop; teleop does not go through `move_group`)

Teleop (second terminal):

```bash
./scripts/lerobot-teleop.sh
```

Requires **`--robot.action_type=joint_position`** on hardware (included in that script).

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

| Mode | Config file | Arm / gripper type | Teleop `action_type` |
|------|-------------|--------------------|----------------------|
| Sim | `so101_controllers.yaml` | `JointTrajectoryController` | `joint_trajectory` (default) |
| HW | `so101_controllers_hw.yaml` | `ForwardCommandController` | **`joint_position`** |

MoveIt’s `moveit_controllers.yaml` may still reference trajectory actions; leader teleop bypasses MoveIt and talks to `ros2_control` directly.

---

## Related

- [Architecture.md](Architecture.md) — full stack and repo layout  
- [SO101-Gripper-and-Torque.md](SO101-Gripper-and-Torque.md) — gripper squeeze and motor limits  
- [SO101-Hardware-Troubleshooting.md](SO101-Hardware-Troubleshooting.md) — failures and recovery  
