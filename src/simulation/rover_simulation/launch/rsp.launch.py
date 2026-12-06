import os

from ament_index_python.packages import get_package_share_directory

from constants import geometry, motors
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration, Command
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    # Check if we're told to use sim time
    use_sim_time = LaunchConfiguration('use_sim_time')
    robot_config = LaunchConfiguration('robot_config')
    # Process the URDF file
    pkg_path = get_package_share_directory('rover_simulation')
    xacro_file = os.path.join(pkg_path, 'description', 'robot.urdf.xacro')
    # Pass the shared geometry and motor constants into xacro so the
    # simulated model, the drivebase node, and the controller config all
    # describe the same rover. The xacro defaults mirror these values for
    # standalone use.
    geometry_args = {
        'wheel_radius': geometry.WHEEL_RADIUS_M,
        'wheel_separation': geometry.WHEEL_PARALLEL_AXIS_DISTANCE_M,
        'wheelbase': geometry.WHEEL_PERPENDICULAR_CENTER_DISTANCE_M,
        'axle_to_chassis_bottom': (
            geometry.WHEEL_AXLE_TO_CHASSIS_BOTTOM_M),
        'wheel_width': geometry.WHEEL_WIDTH_M,
        'chassis_length': geometry.CHASSIS_LENGTH_M,
        'chassis_width': geometry.CHASSIS_WIDTH_M,
        'chassis_height': geometry.CHASSIS_HEIGHT_M,
        'arm_a0': geometry.ARM_BASE_HEIGHT_M,
        'arm_a1': geometry.ARM_UPPER_ARM_M,
        'arm_a2': geometry.ARM_FOREARM_M,
        'arm_a3': geometry.ARM_GRIPPER_M,
        'max_wheel_effort': motors.DRIVE_STALL_TORQUE_NM,
        'max_wheel_velocity': motors.DRIVE_FREE_SPEED_RAD_S,
        'arm_base_effort': motors.ARM_BASE_EFFORT_NM,
        'arm_shoulder_effort': motors.ARM_SHOULDER_EFFORT_NM,
        'arm_elbow_effort': motors.ARM_ELBOW_EFFORT_NM,
        'arm_wrist_effort': motors.ARM_WRIST_EFFORT_NM,
        'arm_gripper_effort': motors.ARM_GRIPPER_EFFORT_NM,
    }
    xacro_command = ['xacro ', xacro_file, ' robot_config:=', robot_config]
    for name, value in geometry_args.items():
        xacro_command.extend([f' {name}:=', f'{value:.9f}'])
    robot_description_config = Command(xacro_command)
    # Create a robot_state_publisher node
    params = {
        'robot_description': ParameterValue(
            robot_description_config, value_type=str),
        'use_sim_time': use_sim_time,
    }
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[params],
        # Gazebo's joint_state_broadcaster lives in the /GAZEBO namespace.
        remappings=[('joint_states', '/GAZEBO/JOINT/CURRENT')],
    )

    # Launch!
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use sim time if true'),
        DeclareLaunchArgument(
            'robot_config',
            default_value='arm_drivebase',
            description='Rover build: drivebase, arm_drivebase, or '
                        'life_drivebase'),

        node_robot_state_publisher
    ])
