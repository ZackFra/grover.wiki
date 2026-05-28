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
2. `so101_controller_hw.launch.py` — `so101_controllers_hw.yaml` (**ForwardCommandController**, not JTC; `update_rate: 100 Hz`) + **`fcc_trajectory_adapter`** after controllers load
3. `realsense2_camera_node` — D405 wrist camera (`424×240@15`, `publish_tf: false`) — same topic names as sim
4. `so101_moveit.launch.py` — `move_group`, RViz, **`servo_node`**, octomap from D405 point cloud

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

**Plan & Execute:** MoveIt's `moveit_controllers.yaml` declares `FollowJointTrajectory`, but FCC only exposes command topics. **`fcc_trajectory_adapter`** bridges the gap so RViz Plan & Execute works without JTC. See **[SO101-MoveIt-Planning.md](SO101-MoveIt-Planning.md)**.

Do not run teleop and Plan & Execute at the same time — both publish to `/arm_controller/commands`.

---

## Related

- [Architecture.md](Architecture.md) — full stack and repo layout
- [SO101-Simulation.md](SO101-Simulation.md) — Gazebo bringup, sim-only Servo / URDF tweaks
- [SO101-Teleop-Tuning.md](SO101-Teleop-Tuning.md) — Servo gains, jog band, jitter/lag fixes
- [SO101-Gripper-and-Torque.md](SO101-Gripper-and-Torque.md) — gripper squeeze and motor limits
- [SO101-D405-Camera.md](SO101-D405-Camera.md) — wrist RealSense D405 URDF integration
- [SO101-MoveIt-Planning.md](SO101-MoveIt-Planning.md) — planner, octomap, FCC adapter
- [SO101-Hardware-Troubleshooting.md](SO101-Hardware-Troubleshooting.md) — failures and recovery
