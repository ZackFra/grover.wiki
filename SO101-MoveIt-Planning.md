# SO-101 — MoveIt planning, octomap, and Plan & Execute workaround

How collision-aware **planning** works on this stack, why **`JointTrajectoryController` is not used**, and how **`fcc_trajectory_adapter`** restores RViz **Plan & Execute** on top of **`ForwardCommandController`**.

For teleop (Servo / leader arm), see **[SO101-Teleop-Tuning.md](SO101-Teleop-Tuning.md)**. For the D405 camera topics and URDF, see **[SO101-D405-Camera.md](SO101-D405-Camera.md)**.

---

## 1. What works today

| Feature | Works? | Notes |
|---------|--------|-------|
| **Plan** (RViz Motion Planning → Plan) | ✓ | ~25–40 ms typical; uses OMPL + octomap obstacles |
| **Plan & Execute** / **Execute** | ✓ | Via **`fcc_trajectory_adapter`** (see §3) |
| **Teleop** (`joint_jog` / Servo) | ✓ | Independent path; do not run teleop during Execute |
| **`JointTrajectoryController`** | ✗ | Segfaults on activate (Jazzy, sim + HW) |

Bringup (sim or HW):

```bash
source /opt/ros/jazzy/setup.bash
source ~/GitHub/grover_ws/install/setup.bash

ros2 launch launch/so101_bringup.launch.py is_sim:=True   # sim
ros2 launch launch/so101_bringup.launch.py is_sim:=False  # hardware
```

MoveIt (`move_group`, RViz Motion Planning, `servo_node`) starts automatically from bringup.

---

## 2. Why not JointTrajectoryController?

On ROS 2 **Jazzy**, activating `joint_trajectory_controller/JointTrajectoryController` for this arm segfaults inside `on_activate` (null deref at `+0x10`) on **both**:

- Feetech hardware (`feetech_ros2_driver`)
- Gazebo sim (`gz_ros2_control`)

Verified with `open_loop_control`, `interpolate_from_desired_state`, and zero gains — same crash.

**Workaround:** both sim and HW use **`forward_command_controller/ForwardCommandController`** for `arm_controller` and `gripper_controller`. Teleop publishes `Float64MultiArray` on `/arm_controller/commands` and `/gripper_controller/commands`.

MoveIt's `moveit_controllers.yaml` still declares **`FollowJointTrajectory`** actions — that is what `move_group` expects for execution. FCC does not provide those actions natively.

See **[SO101-Hardware-Troubleshooting.md](SO101-Hardware-Troubleshooting.md)** and **[SO101-Simulation.md §2](SO101-Simulation.md#2-controllers-sim-is-now-fcc-not-jtc)**.

---

## 3. FCC trajectory adapter (Plan & Execute bridge)

**Problem:** Plan succeeds, Execute fails with:

```
Action client not connected to action server: arm_controller/follow_joint_trajectory
```

**Solution:** `lerobot_controller/lerobot_controller/fcc_trajectory_adapter.py` exposes the action servers MoveIt expects and streams trajectories to FCC command topics.

```mermaid
flowchart LR
  MG[move_group Plan and Execute]
  ADP[fcc_trajectory_adapter]
  FCC[arm_controller FCC]
  MG -->|FollowJointTrajectory| ADP
  ADP -->|Float64MultiArray| FCC
```

| MoveIt expects | Adapter provides | FCC receives |
|----------------|----------------|--------------|
| `arm_controller/follow_joint_trajectory` | Action server | `/arm_controller/commands` |
| `gripper_controller/follow_joint_trajectory` | Action server | `/gripper_controller/commands` |

**Launch:** started automatically after FCC controllers are active:

- **HW:** `so101_controller_hw.launch.py` — adapter starts after `gripper_controller` spawner exits (`update_rate_hz: 100`)
- **Sim:** `so101_controller.launch.py` — adapter after 6 s delay (`update_rate_hz: 50`)

Standalone:

```bash
ros2 launch lerobot_controller fcc_trajectory_adapter.launch.py update_rate_hz:=100.0
```

**Verify:**

```bash
ros2 action list | grep follow_joint_trajectory
# /arm_controller/follow_joint_trajectory
# /gripper_controller/follow_joint_trajectory
```

**RViz:** set a goal → **Plan & Execute**. Do **not** run `./scripts/lerobot-teleop.sh` at the same time — both compete for `/arm_controller/commands`.

**Limitations:**

- Open-loop position streaming (no JTC closed-loop tracking)
- No `path_tolerance` / `goal_tolerance` enforcement beyond publishing the final waypoint
- Motion may look stiffer than native JTC would

---

## 4. D405 wrist camera + octomap

### 4.1 Topic naming (sim and HW match)

Both paths publish the same topic names so MoveIt and RViz configs are shared:

| Topic | Purpose |
|-------|---------|
| `/d405_wrist/color/image_raw` | RGB |
| `/d405_wrist/aligned_depth_to_color/image_raw` | Depth (aligned) |
| `/d405_wrist/depth/color/points` | Organized point cloud → octomap input |
| `/d405_wrist/color/camera_info` | Intrinsics |

**Hardware:** `launch/so101_bringup.launch.py` starts `realsense2_camera_node` directly (`device_type: D405`, `publish_tf: false`, `424×240@15` to reduce USB load on shared hubs).

**Simulation:** Gazebo `rgbd_camera` in `so101_gazebo.xacro` + `ros_gz_bridge` remaps in `config/d405_wrist_bridge.yaml`. World file `worlds/so101_empty.sdf` loads `gz-sim-sensors-system` (stock `empty.sdf` does not).

### 4.2 Octomap configuration

| File | Role |
|------|------|
| `lerobot_moveit/config/sensors_3d.yaml` | `PointCloudOctomapUpdater` on `/d405_wrist/depth/color/points` |
| `lerobot_moveit/launch/so101_moveit.launch.py` | Loads sensors + `octomap_frame: base`, `octomap_resolution: 0.025` |

Debug filtered cloud (robot self-filtered):

```bash
ros2 topic hz /d405_wrist/depth/color/points_filtered
```

**RViz:** MotionPlanning → Scene Geometry → Show Scene Geometry — brown voxels = perceived obstacles.

### 4.3 Ground / desk height

The camera maps the **real desk** into the octomap. Voxels may sit above the RViz grid (`z=0` at robot `base`) — that can be correct if the desk is below the base origin in `base` frame.

For pick-and-place you often **exclude the table surface** from the octomap (crop points below desk height) so the planner can reach objects on the table. Mount TF tuning: `so101_base.xacro` `xacro:sensor_d405` origin — see [SO101-D405-Camera.md](SO101-D405-Camera.md).

### 4.4 RealSense frame drops (USB)

```
Incomplete video frame detected! Size 203520 out of 814335 bytes (24%)
```

USB bandwidth issue (D405 + two Feetech buses on one extender). Mitigations:

1. Plug D405 **directly** into a laptop USB 3 port
2. Keep `424,240,15` profiles in bringup (already set)
3. Accept noisier octomap until bandwidth is fixed

---

## 5. Planning-only workflow (no Execute)

If you only need to **validate paths** (collision checking, octomap):

1. RViz → drag interactive marker to goal
2. Click **Plan** (not Plan & Execute)
3. Inspect orange/green path

No adapter required for Plan-only, but the adapter is harmless if running.

---

## 6. File reference

| File | Change |
|------|--------|
| `lerobot_controller/lerobot_controller/fcc_trajectory_adapter.py` | FollowJointTrajectory → FCC bridge |
| `lerobot_controller/launch/fcc_trajectory_adapter.launch.py` | Standalone adapter launch |
| `lerobot_controller/launch/so101_controller_hw.launch.py` | Sequential spawners + adapter on HW |
| `lerobot_controller/launch/so101_controller.launch.py` | Adapter delayed start in sim |
| `lerobot_moveit/config/sensors_3d.yaml` | Octomap point cloud source |
| `lerobot_moveit/launch/so101_moveit.launch.py` | `.sensors_3d()` + octomap params |
| `launch/so101_bringup.launch.py` | HW D405 node; sim/HW MoveIt via bringup |
| `lerobot_description/worlds/so101_empty.sdf` | Gazebo world with Sensors plugin |
| `lerobot_description/config/d405_wrist_bridge.yaml` | Sim gz → ROS topic remap |
| `lerobot_description/urdf/so101_gazebo.xacro` | Sim `rgbd_camera` sensor |
| `lerobot_description/launch/so101_gazebo.launch.py` | Custom world, bridge, controller spawners, optional RViz |
| `lerobot_description/rviz/d405_sim.rviz` | Camera + pointcloud RViz preset |

---

## 7. Related docs

- [Architecture.md](Architecture.md) — full stack overview
- [SO101-Hardware-Follower.md](SO101-Hardware-Follower.md) — HW bringup
- [SO101-Simulation.md](SO101-Simulation.md) — Gazebo bringup
- [SO101-D405-Camera.md](SO101-D405-Camera.md) — URDF / mount / TF
- [SO101-Hardware-Troubleshooting.md](SO101-Hardware-Troubleshooting.md) — JTC segfault, Execute errors, USB
