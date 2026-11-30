import os

from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)

from constants import geometry
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetLaunchConfiguration,
    TimerAction,
)
from launch.conditions import LaunchConfigurationEquals
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node


def generate_launch_description():

    package_name = 'rover_simulation'

    package_share = get_package_share_directory(package_name)

    world = LaunchConfiguration('world')
    use_sim_time = LaunchConfiguration('use_sim_time')
    gui = LaunchConfiguration('gui')
    robot_config = LaunchConfiguration('robot_config')

    # IncludeLaunchDescription sets its launch_arguments on the *parent*
    # context, and the Gazebo include is always told gui:=false (the client is
    # started separately after the model spawns).  Snapshot the operator's gui
    # choice first so it still controls whether we start gzclient.
    snapshot_gui = SetLaunchConfiguration('gzclient_enabled', gui)

    # Include the robot_state_publisher launch file, provided by our own package.
    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            package_share, 'launch', 'rsp.launch.py'
        )]), launch_arguments={
            'use_sim_time': use_sim_time,
            'robot_config': robot_config,
        }.items()
    )

    gazebo_params_file = os.path.join(package_share, 'config', 'gazebo_params.yaml')
    # Always start gzserver headless and bring up gzclient ourselves once the
    # robot has spawned.  Starting both at once races the client's initial
    # camera creation against model insertion; on some hosts (notably a VM
    # with software rendering) the client aborts with
    #   gazebo::rendering::Camera ... Assertion 'px != 0' failed
    # and the Gazebo window disappears.  Starting the client after the spawn
    # service returns avoids that window.
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')]),
        launch_arguments={
            'world': PathJoinSubstitution([package_share, 'worlds', world]),
            'params_file': gazebo_params_file,
            'gui': 'false',
        }.items()
    )

    # gzclient needs the workspace GUI plugin (the Simulation Control panel)
    # on GAZEBO_PLUGIN_PATH.  sim.sh exports this already, but derive it here
    # too so a direct `ros2 launch` shows the panel.
    gazebo_plugin_paths = []
    try:
        gazebo_plugin_paths.append(
            os.path.join(get_package_prefix('gazebo_sim_control'), 'lib'))
    except Exception:
        pass
    existing_plugin_path = os.environ.get('GAZEBO_PLUGIN_PATH', '')
    if existing_plugin_path:
        gazebo_plugin_paths.append(existing_plugin_path)
    gzclient_env = {
        'GAZEBO_PLUGIN_PATH': os.pathsep.join(
            path for path in gazebo_plugin_paths if path),
    }

    gzclient = ExecuteProcess(
        cmd=['gzclient'],
        output='screen',
        additional_env=gzclient_env,
        # If the client still dies later (driver reset, display change), bring
        # the window back instead of leaving a running sim with no GUI.
        respawn=True,
        respawn_delay=3.0,
        condition=LaunchConfigurationEquals('gzclient_enabled', 'true'),
    )

    # Run the spawner node from the gazebo_ros package. The entity name doesn't
    # really matter if you only have a single robot. Spawn at wheel height so the
    # wheels start resting on the ground instead of intersecting it.
    spawn_entity = Node(package='gazebo_ros', executable='spawn_entity.py',
                        arguments=['-topic', 'robot_description',
                                   '-entity', 'rover',
                                   '-z', f'{geometry.WHEEL_RADIUS_M:.6f}'],
                        output='screen')

    # Start the GUI only after the model is in the world.  The spawn_entity
    # process exits as soon as the spawn service returns, so this is the first
    # safe moment for gzclient to create its camera.
    start_gzclient = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_entity,
            on_exit=[gzclient],
        )
    )
    # The full rover stack can start while Gazebo is still below real time,
    # which makes the controller-manager services slow.  The spawner's default
    # 10 s service timeout then expires after the load has actually been
    # queued; its retry sees "controller already loaded" and exits without
    # configuring arm_cont.  The arm would then stay sagged and uncontrolled.
    spawner_timeouts = [
        "--controller-manager-timeout", "120",
        "--service-call-timeout", "120",
        "--switch-timeout", "120",
    ]

    diff_drive_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_cont", "-c", "/GAZEBO/controller_manager",
                   *spawner_timeouts],
    )

    joint_broad_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_broad", "-c", "/GAZEBO/controller_manager",
                   *spawner_timeouts],
    )

    arm_cont_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["arm_cont", "-c", "/GAZEBO/controller_manager",
                   *spawner_timeouts],
        condition=LaunchConfigurationEquals(
            'robot_config', 'arm_drivebase'),
    )

    def spawner_chain(context):
        """Configure controllers one at a time, arm before drive.

        The controller_manager only exists once gazebo_ros2_control has
        loaded the robot, so the chain starts on the entity spawner's exit.
        Configuring several controllers at once races inside the
        controller_manager and can leave joint_state_broadcaster
        unconfigured.  The arm controller is configured first: until it is
        active the arm joints have no position controller and gravity drags
        them down.  The broadcaster does not have to be active for the arm
        controller to hold its command interfaces.
        """
        arm_enabled = (
            LaunchConfiguration('robot_config').perform(context)
            == 'arm_drivebase')
        spawners = []
        if arm_enabled:
            spawners.append(arm_cont_spawner)
        spawners.extend([joint_broad_spawner, diff_drive_spawner])
        handlers = []
        previous = spawn_entity
        for spawner in spawners:
            handlers.append(RegisterEventHandler(
                OnProcessExit(
                    target_action=previous,
                    on_exit=[spawner],
                )
            ))
            previous = spawner
        return handlers

    # controller_manager 2.54 calls load_controller with a hard-coded 10 s
    # timeout even when --service-call-timeout is larger.  On a loaded host
    # the load completes just after the timeout, the spawner's retry sees the
    # controller already loaded, and it exits without configuring it.  The
    # arm then stays sagged with no position controller.  This fallback runs
    # after the spawner and only fills in a controller that is loaded but not
    # active, so a normal startup is a no-op.
    arm_cont_recover = ExecuteProcess(
        cmd=[
            "bash", "-c",
            (
                "for _ in $(seq 1 60); do "
                "list=$(ros2 control list_controllers "
                "-c /GAZEBO/controller_manager 2>/dev/null || true); "
                "if echo \"$list\" | grep -q 'arm_cont.*active'; then "
                "exit 0; fi; "
                "if echo \"$list\" | grep -q 'arm_cont.*inactive'; then "
                "ros2 control set_controller_state "
                "-c /GAZEBO/controller_manager arm_cont active && exit 0; "
                "elif echo \"$list\" | grep -q 'arm_cont.*unconfigured'; "
                "then ros2 control set_controller_state "
                "-c /GAZEBO/controller_manager arm_cont inactive || true; "
                "ros2 control set_controller_state "
                "-c /GAZEBO/controller_manager arm_cont active && exit 0; "
                "fi; sleep 2; done"
            ),
        ],
        output="screen",
        condition=LaunchConfigurationEquals(
            'robot_config', 'arm_drivebase'),
    )
    # Run the fallback in parallel with the spawner instead of waiting for it
    # to exit.  On some hosts the Humble spawner's first list_controllers
    # call can block for its full 120 s service-call timeout; chaining the
    # fallback behind that exit leaves the arm controller inactive (and the
    # arm sagging under gravity) for the whole wait.  Starting it shortly
    # after launch lets it activate the controller as soon as the manager is
    # ready.  A normal startup finishes before this timer and makes it a
    # no-op.
    spawn_arm_recover = TimerAction(
        period=10.0,
        actions=[arm_cont_recover],
    )

    lidar_transform = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_transform_publisher',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0',
            '--qx', '0', '--qy', '-0.7071068', '--qz', '0', '--qw', '0.7071068',
            '--frame-id', 'laser_frame', '--child-frame-id', 'cloud'
        ]
    )
    points_2_scan = Node(
        package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
        parameters=[{
            'use_sim_time': use_sim_time,
            'target_frame': 'cloud',
            'transform_tolerance': 0.01,
            'min_height': 0.0508,
            'max_height': 1.3208,
            'angle_min': -3.1415,
            'angle_max': 3.1415,
            'angle_increment': 0.0087,  # M_PI/360.0
            'scan_time': 0.3333,
            'range_min': 0.45,
            'range_max': 10.0,
            'use_inf': True,
            'inf_epsilon': 1.0
        }],
        name='pointcloud_to_laserscan'
    )

    # Stands in for the chassis Teensy: turns the same CAN Drive_Power frame
    # the real rover's chassis_node publishes into a diff-drive command.
    # It also arbitrates the simulation-only navigation and joystick inputs,
    # handles /ESTOP, applies the motor deadzone, and talks to diff_cont
    # directly.
    drivebase_sim = Node(
            package='rover_simulation',
            executable='drivebase_sim_node',
            name='drivebase_sim_node',
            parameters=[{'use_sim_time': use_sim_time}],
        )

    # Launch them all!
    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value='empty.world',
            description='World file from the package worlds/ directory to load'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use the Gazebo clock'),
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Set to "false" to run Gazebo headless'),
        DeclareLaunchArgument(
            'robot_config',
            default_value='arm_drivebase',
            description='Rover build: drivebase, arm_drivebase, or '
                        'life_drivebase'),
        rsp,
        snapshot_gui,
        gazebo,
        spawn_entity,
        start_gzclient,
        OpaqueFunction(function=spawner_chain),
        spawn_arm_recover,
        lidar_transform,
        points_2_scan,
        drivebase_sim,
    ])
