Welcome to the grover wiki!

- **[Architecture — SO-101 leader teleop and how to run](Architecture.md)** — hardware leader → `so101_ros` → ROS follower (sim or **Feetech hardware follower**), xacro args, and launch commands.
- **[SO-101 hardware follower — calibration and launches](SO101-Hardware-Follower.md)** — `so101_follower_calibration.yaml`, symlink to controller config, export to `gi_jane.json`, torque-off / JS-only modes, MoveIt time sync.
- **[SO-101 gripper and torque — expected behavior](SO101-Gripper-and-Torque.md)** — leader vs follower roles, position control, motor protection (`SOFollower.configure` parity), what is *not* implemented (grasp detection).
- **[SO-101 hardware troubleshooting](SO101-Hardware-Troubleshooting.md)** — JTC segfault, dead arm / stale `ros2_control`, teleop `joint_position`, `pkill` recovery.
