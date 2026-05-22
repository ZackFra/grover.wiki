# SO-101 hardware — troubleshooting (segfault, dead arm, stale processes)

Notes from bringing up the **real Feetech follower** on ROS 2 Jazzy with LeRobot leader teleop. Use this when the arm looks dead in RViz, controllers crash on start, or teleop does nothing after a previous crash.

---

## Symptoms we hit

| What you see | Likely cause |
|--------------|----------------|
| RViz / `robot_state_publisher` look fine, **arm does not move** | Stale `ros2_control_node` (or related) still running after a crash; and/or teleop publishing to the wrong interface |
| `ros2_control_node` **segfault** when spawning `arm_controller` | `JointTrajectoryController` `on_activate` with **Feetech** driver on Jazzy (known bad combo) |
| Teleop runs but follower is stiff / frozen / wrong | Old controllers still holding the USB serial port, or configure step never ran |
| `No module named 'lerobot'` when launching | `lerobot` imported inside a `.launch.py` — `ros2 launch` uses **system** `/usr/bin/python3`, not conda |

Shutdown noise (MoveIt `move_group` segfault on Ctrl+C, `pal_statistics` “invalid context”) is usually **harmless** — see end of doc.

---

## Root causes (short)

1. **Controller type on hardware** — HW launch originally used `so101_controllers.yaml` (**JointTrajectoryController**). Activating `arm_controller` could crash inside JTC. Simulation can keep JTC; hardware uses **`so101_controllers_hw.yaml`** with **`forward_command_controller/ForwardCommandController`**.
2. **Teleop must match controllers** — HW expects **`joint_position`** commands on `/arm_controller/commands` and `/gripper_controller/commands`, not `/joint_trajectory`. Use `scripts/lerobot-teleop.sh` (includes `--robot.action_type=joint_position`) or the equivalent CLI flag.
3. **Zombie processes** — After a segfault or forced kill, `ros2_control_node`, bringup, MoveIt, or RViz can keep running, block `/dev/so101_follower`, and make a **new** launch look broken even when the new config is correct.
4. **Feetech configure before `ros2_control`** — Native `so101_follower` runs `SOFollower.configure()` on the bus; the ROS stack does not. A one-shot configure must run **before** `ros2_control_node` opens the port. That runs via `scripts/configure_so101_follower_bus.py` from `launch/so101_bringup.launch.py` (`python3` subprocess with conda on `PATH`).

---

## What we changed (fix summary)

| Piece | Change |
|-------|--------|
| `src/lerobot_controller/config/so101_controllers_hw.yaml` | **ForwardCommandController** for arm + gripper on HW |
| `so101_controller_hw.launch.py` | Loads HW yaml; passes `robot_description` into `ros2_control_node` |
| `lerobot-ros` | `action_type=joint_position` publishes `Float64MultiArray` to `/commands` topics |
| `scripts/lerobot-teleop.sh` | `gi_jane`, `--robot.action_type=joint_position`, `convert_so101_leader_units=true` |
| `launch/so101_bringup.launch.py` | HW path: `python3 scripts/configure_so101_follower_bus.py` → then HW controller launch |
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
# Controllers active?
ros2 control list_controllers

# HW should show forward_command_controller (not joint_trajectory_controller) for arm/gripper
# Teleop publishing?
ros2 topic echo /arm_controller/commands --once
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
- [SO-101 hardware follower — calibration and launches](SO101-Hardware-Follower.md)
- [SO-101 gripper and torque — expected behavior](SO101-Gripper-and-Torque.md)

---

## Why `lerobot` is not imported in `.launch.py`

`ros2 launch` parses launch files with **system** `/usr/bin/python3`. Conda’s `(grover)` env does not apply to that interpreter. Feetech configure therefore runs as **`ExecuteProcess(cmd=["python3", "scripts/configure_so101_follower_bus.py", port])`** from `so101_bringup.launch.py` so the child process uses **`python3` on your shell `PATH`** (conda when activated).
