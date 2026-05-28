# Intel RealSense D405 — wrist camera URDF integration

The SO-101's lower jaw was replaced with a 3D-printed **`Wrist_Roll_D405_Holder`** that carries an Intel **RealSense D405** at the wrist. This page documents the URDF / inertial / TF / SRDF changes that make the camera show up in RViz on top of the right link, with realistic mass properties for the modified gripper.

Driver / image bringup is separate — see §7 below.

---

## 1. What changed (file-by-file)

| File | Change |
|---|---|
| `src/lerobot_description/meshes/so101/Wrist_Roll_D405_Holder.stl` | New mesh (replaces `wrist_roll_follower_so101_v1.stl`). PLA, ~20% infill. **Exported in millimeters** → URDF uses `scale="0.001 0.001 0.001"`. |
| `src/lerobot_description/urdf/so101_base.xacro` | Gripper link's `<visual>` / `<collision>` updated to new mesh + scale. `<inertial>` recomputed (printed body + 60 g D405 payload). `xacro:include` for `realsense2_description/_d405.urdf.xacro`. `xacro:sensor_d405 ...` macro call attaches camera frames. |
| `src/lerobot_description/scripts/compute_link_inertia.py` | New helper that combines an STL mesh (with `--mesh-scale` for mm exports) and an optional rigid payload into a URDF `<inertial>` block. |
| `src/lerobot_description/scripts/rotate_rpy.py` | New helper for composing local-frame rotations on the camera origin without manually hitting gimbal lock. |
| `src/lerobot_description/CMakeLists.txt` | `install(PROGRAMS scripts/compute_link_inertia.py scripts/rotate_rpy.py …)` |
| `src/lerobot_description/package.xml` | `<exec_depend>realsense2_description</exec_depend>` |
| `src/lerobot_moveit/config/so101.srdf` | `<disable_collisions>` for `d405_wrist_link` against `gripper`, `jaw`, `wrist`, `lower_arm`. |
| `src/lerobot_moveit/config/sensors_3d.yaml` | MoveIt `PointCloudOctomapUpdater` → `/d405_wrist/depth/color/points`. |
| `launch/so101_bringup.launch.py` | HW `realsense2_camera_node` params, D405 +2 s / MoveIt +8 s stagger. |

Apt prerequisites on Jazzy:

```bash
sudo apt install ros-jazzy-realsense2-description ros-jazzy-realsense2-camera
```

`librealsense` from source is not required for the URDF — only for running the live camera.

---

## 2. URDF wiring (current values)

`so101_base.xacro` — top of file:

```xml
<!--
  Intel RealSense D405 macro (apt: ros-jazzy-realsense2-description). Defines
  the `sensor_d405` xacro macro used below to attach the wrist camera frames.
-->
<xacro:include filename="$(find realsense2_description)/urdf/_d405.urdf.xacro" />
```

Gripper link, post-mesh-swap:

```xml
<!-- Part Wrist_Roll_D405_Holder (replaces wrist_roll_follower_so101_v1; STL in mm → scale 1e-3). -->
<visual>
  <origin xyz="5.55112e-17 -0.000218214 0.000949706"
          rpy="-3.14159 -5.55112e-17 -9.17912e-24" />
  <geometry>
    <mesh filename="package://lerobot_description/meshes/so101/Wrist_Roll_D405_Holder.stl"
          scale="0.001 0.001 0.001" />
  </geometry>
  <material name="3d_printed" />
</visual>
<collision>
  <!-- same origin + mesh + scale -->
</collision>
```

D405 macro invocation (sits *after* the `gripper` link is defined, so `parent="gripper"` resolves):

```xml
<xacro:sensor_d405 parent="gripper" name="d405_wrist" use_nominal_extrinsics="true">
  <origin xyz="0.000 -0.096 -0.020" rpy="0.0000 1.0472 1.5708" />
</xacro:sensor_d405>
```

What this produces in TF (relative to `gripper`):

```
gripper
  └── d405_wrist_bottom_screw_frame   (the tripod-mount origin point used by realsense_description)
        └── d405_wrist_link           (camera body — has visual + collision)
              ├── d405_wrist_depth_optical_frame
              ├── d405_wrist_color_optical_frame
              ├── d405_wrist_infra1_optical_frame
              └── d405_wrist_infra2_optical_frame
```

`d405_wrist_link` is the only frame with collision geometry; the optical frames are TF-only.

**`use_nominal_extrinsics="true"`** publishes datasheet extrinsics between the camera body and the four optical frames. With the live camera, launch `realsense2_camera` with `publish_tf:=false` so its calibrated frames don't fight the URDF.

---

## 3. Coordinate frames — quick reference

The `<origin>` on the macro call defines `gripper → d405_wrist_bottom_screw_frame`:

- **`xyz`** is in **meters** in the parent (`gripper`) frame.
- **`rpy`** is in **radians** (roll, pitch, yaw, fixed XYZ convention).
- `d405_wrist_bottom_screw_frame` itself follows the RealSense convention: **+X out the lens, +Y to the right (looking out of the lens), +Z up**.

Bringing the camera "forward" toward the gripping zone is +X in the camera frame, which is a non-trivial rotation of the *parent's* axes. Use `scripts/rotate_rpy.py` to compose local rotations without falling into gimbal-lock at `pitch = ±π/2`:

```bash
# Example: starting at rpy="1.5708 1.5708 0", apply +30° yaw in the camera's *local* frame:
python3 src/lerobot_description/scripts/rotate_rpy.py \
  --rpy "1.5708 1.5708 0" --axis z --deg 30 --frame local
```

The script prints the resulting `rpy` triple to paste back into the macro `<origin>`.

The current values (`xyz="0.000 -0.096 -0.020" rpy="0 1.0472 1.5708"`) are still flagged as `TODO(d405-mount)` in the xacro — they look right in RViz on the printed holder, but should be re-measured once the camera is bolted to the actual print.

---

## 4. Mass and inertia recalibration

The original gripper inertial described only the printed wrist roller. Replacing the mesh changed the body, and bolting a 60 g D405 on it adds an asymmetric payload — the gripper link's `<inertial>` had to be recomputed.

`scripts/compute_link_inertia.py` does the algebra. It loads the STL with `trimesh`, scales it to meters, computes mass / CoM / inertia at a given density, transforms into the link frame using the visual origin, adds the payload as a uniform box at a measured offset (parallel-axis), and prints a ready-to-paste `<inertial>` block.

Current call (matches the values in the xacro):

```bash
python3 src/lerobot_description/scripts/compute_link_inertia.py \
  --mesh src/lerobot_description/meshes/so101/Wrist_Roll_D405_Holder.stl \
  --mesh-scale 0.001 \
  --density 0.42 \
  --visual-xyz "5.55e-17 -2.18e-4 9.50e-4" \
  --visual-rpy "-3.14159 0 0" \
  --payload-mass 0.060 \
  --payload-xyz  "0.000 -0.040 0.020" \
  --payload-box  "0.042 0.042 0.023"
```

Outputs the block currently in `so101_base.xacro`:

```xml
<inertial>
  <origin xyz="-0.0037735 -0.0295254 0.00594451" rpy="0 0 0" />
  <mass value="0.087307" />
  <inertia ixx="9.89785e-05" ixy="9.62938e-06" ixz="-1.42765e-05"
           iyy="7.30242e-05" iyz="3.28486e-05" izz="6.1257e-05" />
</inertial>
```

### Why the density is 0.42 g/cm³ (not 1.24)

Solid PLA is ≈ 1.24 g/cm³. The holder is **20% infill**, so the *effective* density is roughly `0.20 × 1.24 + 0.80 × 0.02 ≈ 0.26 g/cm³` for body + airgap, but the printed shell increases that. Empirically `0.42 g/cm³` reproduces the measured mass of similar PLA prints at this infill. If you change infill or material, recompute and re-run.

### Why `--mesh-scale 0.001`

The Wrist_Roll_D405_Holder STL was exported in **millimeters** (default for Onshape / Fusion CAD). Without the scale flag, `trimesh` would compute the holder's volume in mm³, multiply by density in g/cm³ as if everything were SI, and you'd end up with a 27-gigagram link. The script warns when bounding boxes look suspiciously large.

The same scale shows up as `scale="0.001 0.001 0.001"` on the `<mesh>` tag in the xacro — both ends must agree.

### `TODO(d405-offset)`

The current `--payload-xyz "0.000 -0.040 0.020"` is a **placeholder**. After RViz-verifying the holder mesh on the live arm, measure the D405's body center on the holder pocket and re-run the script. Wrong payload xyz mostly shows up as wrong off-diagonal inertia (`ixy`, `ixz`, `iyz`) and a slightly off CoM along the wrist axis — the simulation still runs, just with slightly biased dynamics on fast moves.

---

## 5. Why mesh `scale=` matters (a debugging anecdote)

The first compute pass produced:

```
mass: 2.73e10 kg
ixx: 4.96e15 kg·m²
```

That's the gigagram blowup. Root cause: the new STL exports in mm, but the URDF `<mesh>` tag without an explicit `scale=` treats vertices as meters. Two corrective edits:

1. `compute_link_inertia.py` grew a `--mesh-scale` argument so the inertia computation matches reality.
2. The xacro `<mesh>` tags pick up `scale="0.001 0.001 0.001"` so RViz / Gazebo also render the holder at the right size.

If you swap in another mesh later, check both ends — and watch for `compute_link_inertia.py`'s "suspiciously large bbox" warning.

---

## 6. SRDF (MoveIt self-collision)

Adding a new physical link near the gripper bothers MoveIt's collision-checker. `so101.srdf` was updated:

```xml
<!-- D405 wrist camera body (only d405_wrist_link has collision geometry; other camera frames are TF-only). -->
<disable_collisions link1="gripper"   link2="d405_wrist_link" reason="Adjacent" />
<disable_collisions link1="jaw"       link2="d405_wrist_link" reason="Never" />
<disable_collisions link1="wrist"     link2="d405_wrist_link" reason="Never" />
<disable_collisions link1="lower_arm" link2="d405_wrist_link" reason="Never" />
```

The camera macro adds **only** a collision shape to `d405_wrist_link`; the four optical frames are TF-only, so they don't need disable entries. If you reach further with the camera (long arm extension, mount on a different link), regenerate the disable list with MoveIt Setup Assistant or extend this section by hand.

---

## 7. Live driver and bringup

### Hardware (`is_sim:=False`)

`launch/so101_bringup.launch.py` starts the D405 on a timer (**+2 s** after Feetech configure + `ros2_control`) so USB/serial bringup is not contending with the first camera open. MoveIt starts **+8 s** after configure so `joint_states` and TF are up before `move_group` subscribes to the point cloud (see §8).

Node: `realsense2_camera_node` (`name: d405_wrist`), launched directly (not via `rs_launch.py`) so parent bringup args are not forwarded as unsupported-parameter warnings.

| Parameter | Value | Why |
|-----------|--------|-----|
| `publish_tf` | `false` | URDF + `robot_state_publisher` own camera frames (`use_nominal_extrinsics="true"`) |
| `enable_infra` / `enable_infra1` / `enable_infra2` | `false` | Default IR streams are **848×480@30** each and overload USB → `Incomplete video frame` (~24% byte count) |
| `depth_module.depth_profile` / `color_profile` | **`424,240,15`** | Supported on our D405; keeps bandwidth low on a shared hub with Feetech |
| `enable_sync` | `true` | Depth + color in one frameset for aligned point clouds |
| `pointcloud.enable` | `true` | Publishes `/d405_wrist/depth/color/points` for MoveIt octomap |
| `align_depth.enable` | `true` | Depth warped into color frame (required for `/depth/color/points`) |
| `pointcloud.stream_filter` | **`2`** (color) | LibRealSense texture stream for the cloud — see **§7.1** |
| `pointcloud.pointcloud_qos` | `SENSOR_DATA` | **BEST_EFFORT** — must match MoveIt `PointCloudOctomapUpdater` subscriber QoS |
| `pointcloud.allow_no_texture_points` | `true` | Still publish XYZ if texture pairing fails |
| `respawn` | `true` | Recover from occasional driver crashes on stream reconfigure |

**Invalid profiles:** `424,240,10` is **not** supported on this device. The driver rejects it and falls back to **`848×480@30`**, which recreates the USB/corruption problems. Always confirm with:

```bash
ros2 param describe /d405_wrist depth_module.depth_profile
```

**Main topics**

| Topic | Use |
|-------|-----|
| `/d405_wrist/color/image_raw` | RGB preview |
| `/d405_wrist/aligned_depth_to_color/image_raw` | Aligned depth image |
| `/d405_wrist/depth/color/points` | MoveIt octomap input (`sensors_3d.yaml`) |
| `/d405_wrist/depth/color/points_filtered` | Optional debug: points that passed MoveIt robot self-mask (output only) |

The driver **only publishes the point cloud when something subscribes** to `/d405_wrist/depth/color/points`. `move_group` must be running (or another subscriber) for clouds to flow.

### 7.1 `pointcloud.stream_filter` (texture stream)

Not resolution — that is `depth_module.*_profile`. This sets **which video stream librealsense uses as the “texture” source** when building the aligned point cloud (`RS2_OPTION_STREAM_FILTER`):

| Value | Stream |
|-------|--------|
| `1` | Depth |
| `2` | **Color (RGB)** — use with `align_depth` + color enabled |
| `3` | Infrared (only if IR streams enabled) |

With IR disabled, leaving this unset can log **`No matching stream for texture 'Process - Any'`** and produce empty or unreliable clouds. Use the official ROS name **`pointcloud.stream_filter`** (not `stream_profile`; that name may apply late and trigger **“re-enable the stream”** warnings).

### Manual launch (without full bringup)

```bash
ros2 run realsense2_camera realsense2_camera_node --ros-args \
  -p camera_name:=d405_wrist \
  -p device_type:=D405 \
  -p publish_tf:=false \
  -p enable_infra:=false \
  -p enable_infra1:=false \
  -p enable_infra2:=false \
  -p enable_sync:=true \
  -p pointcloud.enable:=true \
  -p pointcloud.stream_filter:=2 \
  -p pointcloud.pointcloud_qos:=SENSOR_DATA \
  -p pointcloud.allow_no_texture_points:=true \
  -p align_depth.enable:=true \
  -p enable_color:=true \
  -p enable_depth:=true \
  -p depth_module.depth_profile:="424,240,15" \
  -p depth_module.color_profile:="424,240,15"
```

### Simulation

Gazebo publishes the same topic names via `ros_gz_bridge` and `config/d405_wrist_bridge.yaml`. Sensor block in `so101_gazebo.xacro`; world `worlds/so101_empty.sdf` loads the Sensors plugin.

RViz preset: `lerobot_description/rviz/d405_sim.rviz` (use `use_sim_time:=true` in sim).

---

## 8. MoveIt octomap (3D occupancy)

MoveIt builds an octomap inside **`move_group`** from the wrist point cloud (no separate `octomap_server` node).

| Piece | Location |
|-------|----------|
| Sensor config | `src/lerobot_moveit/config/sensors_3d.yaml` — `PointCloudOctomapUpdater` on `/d405_wrist/depth/color/points` |
| Load + octomap params | `src/lerobot_moveit/launch/so101_moveit.launch.py` — `sensors_3d()`, `octomap_frame: base`, `octomap_resolution: 0.025` |
| Planning frame | URDF root link **`world`** (octomap is accumulated in the planning scene monitor frame, typically `world`) |

**RViz:** There is no separate “Octomap” display. Occupied voxels appear under **MotionPlanning → Scene Geometry → Show Scene Geometry** (green voxels), fed by `/monitored_planning_scene`.

**Servo teleop:** `so101_servo.yaml` has `check_octomap_collisions: false` — teleop does not use the octomap for collisions today. **OMPL planning** in RViz does.

### 8.1 MessageFilter queue (“queue is full”)

`PointCloudOctomapUpdater` wraps the cloud in **`tf2_ros::MessageFilter`** with a **hardcoded queue of 5** (not configurable in `sensors_3d.yaml` on Jazzy). Each message waits for TF **`world` ← `d405_wrist_*_optical_frame`** at the **cloud timestamp**. If `joint_states` / TF lag the camera, the queue fills and `move_group` logs:

```text
Message Filter dropping message: ... discarding message because the queue is full
```

Those clouds **never update the octomap**. Mitigations in this repo (no separate relay node):

- Valid **`424,240,15`** profile (avoid 848×480 fallback)
- IR streams off, `stream_filter:=2`, `SENSOR_DATA` QoS
- HW bringup: D405 at **+2 s**, MoveIt at **+8 s** after Feetech configure
- `max_update_rate: 5.0`, `point_subsample: 4` in `sensors_3d.yaml`

A world-frame point-cloud relay was tried and **removed** — it hid TF issues and broke bringup when MoveIt subscribed to `points_world` without a running relay.

### 8.2 Common planning failures

| Symptom | Typical cause |
|---------|----------------|
| `octomap - gripper` at plan start | Wrist camera sees the arm; gripper voxels in the map (ego-occlusion). **Clear Octomap** in RViz or move arm; SRDF does not disable octomap↔link checks. |
| Empty Scene Geometry | No cloud (`ros2 topic hz /d405_wrist/depth/color/points`), bad profile/texture, or sustained MessageFilter drops |
| Plan works after clear, fails later | Map refilled with gripper/table voxels |

**Checks:**

```bash
ros2 topic hz /d405_wrist/depth/color/points
ros2 topic info /d405_wrist/depth/color/points -v   # expect move_group, BEST_EFFORT
ros2 run tf2_ros tf2_echo world d405_wrist_depth_optical_frame
```

---

## 9. Related files

- `src/lerobot_description/urdf/so101_base.xacro` — gripper link, inertial, mesh, sensor macro call.
- `src/lerobot_description/meshes/so101/Wrist_Roll_D405_Holder.stl` — printed holder (mm).
- `src/lerobot_description/scripts/compute_link_inertia.py` — STL + payload → `<inertial>` (docstring has full example).
- `src/lerobot_description/scripts/rotate_rpy.py` — compose local-frame rotations to dodge gimbal lock when adjusting `<origin rpy="…">`.
- `src/lerobot_description/package.xml` — `realsense2_description` exec_depend.
- `src/lerobot_moveit/config/so101.srdf` — `d405_wrist_link` disable_collisions block.
- `src/lerobot_moveit/config/sensors_3d.yaml` — octomap point-cloud source.
- `launch/so101_bringup.launch.py` — HW D405 node parameters and bringup timing.
- Upstream xacro: `/opt/ros/jazzy/share/realsense2_description/urdf/_d405.urdf.xacro` (`sensor_d405` macro definition).

---

## 10. Related docs

- [Architecture.md](Architecture.md) — full stack, combined bringup, and repo layout.
- [SO101-Simulation.md](SO101-Simulation.md) — Gazebo rgbd_camera + bridge (when present in wiki).
- [SO101-Hardware-Follower.md](SO101-Hardware-Follower.md) — hardware bringup (when present in wiki).
