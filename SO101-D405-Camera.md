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

## 7. Live driver (separate from URDF)

This page covers the URDF model only. To actually stream depth / color / IMU from a plugged-in D405:

```bash
ros2 launch realsense2_camera rs_launch.py \
  camera_name:=d405_wrist \
  device_type:=d405 \
  publish_tf:=false
```

`camera_name:=d405_wrist` must match the `name="d405_wrist"` in the xacro macro so the driver's topics (`/d405_wrist/color/image_raw`, `/d405_wrist/depth/image_rect_raw`, etc.) align with the URDF frames.

`publish_tf:=false` tells the driver **not** to broadcast its own factory extrinsics — the URDF macro is doing that with `use_nominal_extrinsics="true"`. Pick one source of TF for the optical frames, not both.

There is currently **no Gazebo sensor plugin** wired up for the D405 — sim shows the camera frame in RViz but doesn't generate fake image / depth topics. See **[SO101-Simulation.md §8](SO101-Simulation.md#8-pending-items-in-sim)** for the pending work.

---

## 8. Related files

- `src/lerobot_description/urdf/so101_base.xacro` — gripper link, inertial, mesh, sensor macro call.
- `src/lerobot_description/meshes/so101/Wrist_Roll_D405_Holder.stl` — printed holder (mm).
- `src/lerobot_description/scripts/compute_link_inertia.py` — STL + payload → `<inertial>` (docstring has full example).
- `src/lerobot_description/scripts/rotate_rpy.py` — compose local-frame rotations to dodge gimbal lock when adjusting `<origin rpy="…">`.
- `src/lerobot_description/package.xml` — `realsense2_description` exec_depend.
- `src/lerobot_moveit/config/so101.srdf` — `d405_wrist_link` disable_collisions block.
- Upstream xacro: `/opt/ros/jazzy/share/realsense2_description/urdf/_d405.urdf.xacro` (`sensor_d405` macro definition).

---

## 9. Related docs

- [Architecture.md](Architecture.md) — full stack and how the wrist link fits in.
- [SO101-Simulation.md](SO101-Simulation.md) — Gazebo bringup; D405 sensor plugin is on the pending list there.
- [SO101-Hardware-Follower.md](SO101-Hardware-Follower.md) — hardware bringup (D405 driver runs alongside, not through bringup).
