# SO-101 leader vs follower: gripper behavior, torque, and safety

This page explains **what the hardware and software actually do** when you teleoperate with a **physical SO-101 leader** and a **ROS 2 follower** (`so101_ros`). It covers **expected behavior**, **why** we mirror native LeRobot follower settings on the bus, and **what is not implemented** (grasp detection).

For stack diagrams and launch commands, see **[Architecture.md](Architecture.md)**. For JTC segfaults, stale processes, and teleop/controller mismatches, see **[SO101-Hardware-Troubleshooting.md](SO101-Hardware-Troubleshooting.md)**.

---

## 1. Why this matters

- The **leader** and **follower** are different roles: one is for **human intent** (read pose), the other for **executing** that intent under **motor torque**.
- **`so101_ros`** sends **joint positions** (arm + gripper) to `ros2_control`. It does **not** implement contact sensing or “smart” gripper backoff.
- On a **real** follower, the same Feetech servos LeRobot uses in **`so101_follower`** get **PID + gripper protection registers** in **`SOFollower.configure()`**. A ROS stack that never runs that code can leave **factory defaults**, so gripper behavior can feel harsher or less predictable unless you apply equivalent settings (see §5).

---

## 2. Leader arm (hardware teleop)

### 2.1 What LeRobot does

After `connect()`, the SO leader’s **`configure()`** disables torque, runs bus setup, sets **position mode** on each motor, and **does not re-enable torque** afterward. During teleop, **`get_action()`** only **`sync_read("Present_Position")`** and exposes normalized **`*.pos`** values.

So the leader is **not** continuously commanded to track a goal: it **reports** pose (including the gripper encoder), while you move the mechanism by hand.

### 2.2 Expected behavior

- **No** LeRobot-driven “servo fight” on the leader while you squeeze the gripper on an object: the stack is **reading** position, not **writing** goal torques each cycle.
- **No** built-in “I grabbed something” signal: there is **no** force, current, or tactile channel in the standard leader action dict (see §7).

If another tool turns **torque on** on the leader outside this stack, behavior is no longer described here.

---

## 3. Follower gripper (ROS 2 + `so101_ros`)

### 3.1 What gets commanded

`so101_ros` maps teleop **`gripper.pos`** (normalized open → closed) to a **single joint angle** using **`gripper_open_position`** and **`gripper_close_position`** in `SO101ROSConfig` / `ROS2InterfaceConfig`, then publishes to `ros2_control` (**`JointTrajectory`** in sim, **`Float64MultiArray`** on `/gripper_controller/commands` on hardware).

As long as teleop keeps reporting “closed,” the follower keeps receiving the **same closed joint target**.

### 3.2 Position control and “holding” a grasp

With a **position-controlled** gripper, the controller **tries to reach** the commanded angle. If an object blocks further closure:

- The jaw may **not** reach the commanded encoder angle.
- The controller still **holds** that **setpoint**: it will keep applying **whatever torque the loop demands**, up to **hardware limits**, **firmware limits**, and **controller tuning**.

So the follower **can** apply a **steady, bounded squeeze** suitable for holding many objects, but that is **not** the same as software that **detects** contact and **stops** commanding close.

### 3.3 What actually limits squeeze (and heat)

Roughly in order of relevance for a Feetech follower:

1. **Commanded close angle** — Tuning **`gripper_close_position`** (from real **`/joint_states`**) avoids commanding past a **mechanical / visual** safe close. This limits **how far** the controller tries to close in joint space; it is **not** object-aware.
2. **Motor firmware** — Registers such as **max torque**, **protection current**, and **overload** behavior (as in **`SOFollower.configure()`** for the gripper) **cap** how hard the servo can push when stalled. Without applying them on the bus your hardware uses, you rely on **defaults**, which may be less conservative.
3. **`ros2_control` gains and limits** — PID and any effort limits in your controller YAML affect how aggressively the motor fights the error.

---

## 4. Leader units vs ROS (gripper mapping)

- Leader **arm** joints (with default **`teleop.use_degrees=true`**) are **degrees**; ROS expects **radians** → use **`convert_so101_leader_units=true`** with a hardware leader (see [Architecture.md §3.2](Architecture.md#32-unit-conversion-convert_so101_leader_units)).
- Leader **gripper** is **0–100-style** bus normalization, **not** the follower joint angle in radians. **`gripper_leader_safe_close_raw`** and **`gripper_leader_open_raw`** map that reading to **`gripper.pos` ∈ [0, 1]** so “visually safe full close” on the leader maps to your tuned **`gripper_close_position`** on the follower.

Keyboard or other teleops may already use a **radian-sized** increment space; **do not** enable **`convert_so101_leader_units`** for those.

---

## 5. Mirroring `SOFollower.configure()` for a ROS follower

Native LeRobot **`so101_follower`** runs **`SOFollower.configure()`** after connect: **`configure_motors`**, position mode, **P/I/D**, and **gripper-specific** **`Max_Torque_Limit`**, **`Protection_Current`**, **`Overload_Torque`**.

A ROS follower using **`ros2_control`** on the **same USB serial** usually **exclusive-opens** that port, so configure must run **before** `ros2_control_node` claims the device.

In this workspace, **`launch/so101_bringup.launch.py`** (`is_sim:=False`) runs:

- **`scripts/configure_so101_follower_bus.py`** via a `python3` subprocess (uses conda `python3` when `(grover)` is active)

then includes **`so101_controller_hw.launch.py`**, which starts `ros2_control_node`.

Preferred:

- **`ros2 launch launch/so101_bringup.launch.py is_sim:=False`**

**Reason for doing this:** align **real** ROS follower servos with the same **protection and PID baseline** as the Hugging Face follower, reducing the chance of harsh stall behavior and thermal stress when holding a closed command against an object or hard stop.

---

## 6. Mental model (short)

| Role | Torque / command | Grasp “intelligence” |
|------|------------------|----------------------|
| **Leader** | Torque off after configure; **read-only** pose | None; you provide intent by moving the handle |
| **Follower** | **Position** goals; **holds** closed target; torque **bounded** by firmware + tuning | None in `so101_ros`; optional heuristics would be custom |

---

## 7. What is not provided out of the box

- **Grasp / contact detection** on the leader (no current/torque in the default action).
- **Automatic release** or **back-off** when the follower hits an object (would need extra sensing or monitoring **`joint_states` effort**, etc.).
- A guarantee that squeeze force is **safe for all objects** — always validate with your **`gripper_close_position`**, pads, and motor limits for fragile payloads.

---

## 8. Related configuration (code)

- **`SO101ROSConfig`** — `convert_so101_leader_units`, `action_type`, gripper mapping, command topics: `lerobot-ros` `lerobot_robot_ros/config.py`.
- **Pre–ros2_control bus configure:** `scripts/configure_so101_follower_bus.py` (from `so101_bringup.launch.py`; mirrors **`SOFollower.configure()`**).
- **Command publishing:** `lerobot_robot_ros/ros_interface.py` (`joint_trajectory` vs `joint_position`).

Upstream reference: **`SOFollower.configure()`** in [huggingface/lerobot](https://github.com/huggingface/lerobot) (`lerobot/robots/so_follower/so_follower.py`).
