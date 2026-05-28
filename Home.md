Welcome to the grover wiki!

- **[Architecture — SO-101 leader teleop and how to run](Architecture.md)** — hardware leader → `so101_ros` → ROS follower (sim or **Feetech hardware follower**) via **MoveIt Servo joint_jog** (default) or direct **`joint_position`**; xacro args and launch commands.
- **[SO-101 simulation — Gazebo + teleop](SO101-Simulation.md)** — `is_sim:=True` bringup, sim-specific FCC controllers (JTC segfaults on Jazzy in sim too), `<state_interface>` initial positions, why Servo smoothing is disabled in sim.
- **[SO-101 hardware follower — calibration and launches](SO101-Hardware-Follower.md)** — `so101_follower_calibration.yaml`, symlink to controller config, export to `gi_jane.json`, torque-off / JS-only modes, MoveIt time sync.
- **[SO-101 teleop tuning](SO101-Teleop-Tuning.md)** — choosing `joint_jog` (MoveIt Servo, collision-aware) vs `joint_position` (direct, snappiest), tuning `scale.joint`, `max_acceleration`, per-joint error scales, common jitter/lag fixes.
- **[SO-101 gripper and torque — expected behavior](SO101-Gripper-and-Torque.md)** — leader vs follower roles, position control, motor protection (`SOFollower.configure` parity), what is *not* implemented (grasp detection).
- **[Intel RealSense D405 — wrist camera URDF integration](SO101-D405-Camera.md)** — `Wrist_Roll_D405_Holder` mesh, `sensor_d405` macro, gripper-link inertial recomputation, SRDF disable_collisions, sim bridge + HW bringup topics.
- **[SO-101 MoveIt planning and Plan & Execute](SO101-MoveIt-Planning.md)** — octomap from D405, JTC segfault workaround, **`fcc_trajectory_adapter`** for Plan & Execute on FCC.
- **[SO-101 hardware troubleshooting](SO101-Hardware-Troubleshooting.md)** — JTC segfault (HW and sim), dead arm / stale `ros2_control`, Execute / USB / octomap issues, `pkill` recovery.
