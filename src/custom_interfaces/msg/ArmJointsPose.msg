# Desired arm pose from one motion producer.
# All angles are in radians in ARM_JOINT_NAMES order.
# source is "route_planner" or "action_driver".  The master adds the
# authoritative ArmState when it authorizes the pose.
float64 base
float64 shoulder
float64 elbow
float64 wrist_bend
float64 wrist_twist
string source
# Maximum joint speed for the write-path ramp [rad/s].  0 means use the
# per-joint motor cap.
float64 max_joint_speed
