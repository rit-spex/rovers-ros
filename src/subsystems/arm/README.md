# arm

Arm control nodes for the SPEX rover: five joints (base, shoulder, elbow,
wrist bend, wrist twist) plus a separate gripper and solenoid.

This branch is an incremental rebuild of the arm stack. At this point the
package contains the node skeletons and the launch/setup wiring; the node
implementations arrive in later commits.

```text
src/subsystems/arm/
├── package.xml
├── launch/
│   └── arm_launch.xml
├── setup.py / setup.cfg
├── src/
│   ├── arm_camera/                   # shell
│   ├── arm_teleop/                   # shell
│   ├── arm_typing/                   # shell
│   ├── arm_route_planner/            # shell
│   ├── arm_safety_limits/            # shell
│   ├── arm_action_driver/            # shell
│   ├── arm_master/                   # shell
│   ├── arm_end_effector/             # shell
│   ├── arm_hardware/                 # shell
│   └── arm_sniffer/                  # shell
└── test/
```

| Node | Status | Purpose |
|---|---|---|
| `arm_camera_node` | shell | Placeholder |
| `arm_teleop_node` | shell | SpaceMouse normalization |
| `arm_typing_node` | shell | Automatic keyboard typing |
| `arm_route_planner_node` | shell | IK and teleop intent |
| `arm_safety_limits_node` | shell | State enforcement and target writer |
| `arm_action_driver_node` | shell | Homing, flips, zenith, resting |
| `arm_master_node` | shell | Control ownership and pose arbitration |
| `arm_end_effector_node` | shell | Gripper target and solenoid |
| `arm_hardware_node` | shell | ROS <-> CAN boundary |
| `arm_sniffer_node` | shell | Read-only diagnostics |
