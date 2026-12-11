"""Keep the simulation on the shared geometry and drive-motor constants."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import xacro
import yaml

from constants import geometry, motors
from rover_simulation.drivebase_sim_node import (
    MAX_WHEEL_ANGULAR_VELOCITY_DEFAULT,
    WHEEL_RADIUS_DEFAULT,
    WHEEL_SEPARATION_DEFAULT,
)

PACKAGE = Path(__file__).resolve().parents[1]
XACRO_NS = "{http://www.ros.org/wiki/xacro}"

GEOMETRY_ARGS = {
    "wheel_radius": geometry.WHEEL_RADIUS_M,
    "wheel_separation": geometry.WHEEL_PARALLEL_AXIS_DISTANCE_M,
    "wheelbase": geometry.WHEEL_PERPENDICULAR_CENTER_DISTANCE_M,
    "axle_to_chassis_bottom": geometry.WHEEL_AXLE_TO_CHASSIS_BOTTOM_M,
    "wheel_width": geometry.WHEEL_WIDTH_M,
    "chassis_length": geometry.CHASSIS_LENGTH_M,
    "chassis_width": geometry.CHASSIS_WIDTH_M,
    "chassis_height": geometry.CHASSIS_HEIGHT_M,
    "arm_a0": geometry.ARM_BASE_HEIGHT_M,
    "arm_a1": geometry.ARM_UPPER_ARM_M,
    "arm_a2": geometry.ARM_FOREARM_M,
    "arm_a3": geometry.ARM_GRIPPER_M,
    "max_wheel_effort": motors.DRIVE_STALL_TORQUE_NM,
    "max_wheel_velocity": motors.DRIVE_FREE_SPEED_RAD_S,
    "arm_base_effort": motors.ARM_BASE_EFFORT_NM,
    "arm_shoulder_effort": motors.ARM_SHOULDER_EFFORT_NM,
    "arm_elbow_effort": motors.ARM_ELBOW_EFFORT_NM,
    "arm_wrist_effort": motors.ARM_WRIST_EFFORT_NM,
    "arm_gripper_effort": motors.ARM_GRIPPER_EFFORT_NM,
}


def test_controller_wheels_match_geometry():
    """The diff-drive controller must use the measured wheel dimensions."""
    with (PACKAGE / "config" / "my_controllers.yaml").open() as stream:
        config = yaml.safe_load(stream)
    params = config["/GAZEBO/diff_cont"]["ros__parameters"]

    assert params["wheel_separation"] == pytest.approx(
        geometry.WHEEL_PARALLEL_AXIS_DISTANCE_M)
    assert params["wheel_radius"] == pytest.approx(
        geometry.WHEEL_RADIUS_M)


def test_xacro_defaults_match_geometry():
    """Direct xacro processing uses the same fallback values as the launch."""
    root = ET.parse(
        PACKAGE / "description" / "robot.urdf.xacro").getroot()
    defaults = {
        node.attrib["name"]: float(node.attrib["default"])
        for node in root.findall(f"{XACRO_NS}arg")
        if node.attrib.get("name") in GEOMETRY_ARGS
    }

    for name, expected in GEOMETRY_ARGS.items():
        assert defaults[name] == pytest.approx(expected), name


def test_drivebase_node_defaults_match_geometry():
    """The simulated hardware node defaults to the measured wheel geometry."""
    assert WHEEL_SEPARATION_DEFAULT == pytest.approx(
        geometry.WHEEL_PARALLEL_AXIS_DISTANCE_M)
    assert WHEEL_RADIUS_DEFAULT == pytest.approx(geometry.WHEEL_RADIUS_M)


def test_drivebase_node_speed_cap_matches_the_geared_neo():
    """The wheel speed cap is the NEO's geared free speed."""
    assert MAX_WHEEL_ANGULAR_VELOCITY_DEFAULT == pytest.approx(
        motors.DRIVE_FREE_SPEED_RAD_S)


def test_arm_links_are_weightless_in_gazebo():
    """The arm must not sag before its position controller is active.

    The real arm is held by drive torque.  The simulator has no torque until
    the controller manager and arm controller come up, so leaving gravity on
    makes the free arm drop on every startup.  Gazebo must see gravity off
    for every arm link.
    """
    xml = xacro.process_file(
        str(PACKAGE / "description" / "robot.urdf.xacro"),
        mappings={"robot_config": "arm_drivebase"},
    ).toxml()
    root = ET.fromstring(xml)
    arm_links = {
        "arm_base_link",
        "arm_yaw_link",
        "arm_shoulder_link",
        "arm_upper_link",
        "arm_forearm_link",
        "arm_wrist_bend_link",
        "arm_wrist_twist_link",
        "arm_tool_shaft_link",
        "arm_tool_link",
        "arm_gripper_link",
        "arm_gripper_crank_link",
        "arm_gripper_finger_0_link",
        "arm_gripper_finger_1_link",
        "arm_gripper_finger_2_link",
    }
    disabled = set()
    for gazebo in root.findall("gazebo"):
        link = gazebo.attrib.get("reference")
        gravity = gazebo.find("gravity")
        if link in arm_links and gravity is not None \
                and gravity.text.strip().lower() in ("false", "0"):
            disabled.add(link)

    assert disabled == arm_links


def test_wheel_joints_use_plain_velocity_without_a_pid():
    """The drive wheels use Joint::SetVelocity, not the torque PID.

    Gazebo's velocity PID is driven by the 30 Hz controller update, and its
    integral term wound up past the rolling torque, producing a ~1 Hz
    fore-aft surge.  The plain velocity interface lets the joint effort
    limit and the diff-drive controller handle the drive.
    """
    xml = xacro.process_file(
        str(PACKAGE / "description" / "robot.urdf.xacro"),
        mappings={"robot_config": "arm_drivebase"},
    ).toxml()
    system = ET.fromstring(xml).find("ros2_control[@name='GazeboSystem']")
    assert system is not None

    for name in (
        "left_front_wheel_joint",
        "left_rear_wheel_joint",
        "right_front_wheel_joint",
        "right_rear_wheel_joint",
    ):
        joint = system.find(f"joint[@name='{name}']")
        assert joint is not None, name
        command = joint.find("command_interface")
        assert command is not None, name
        assert command.attrib["name"] == "velocity", name
        params = {
            param.attrib["name"]: param.text
            for param in joint.findall("param")
        }
        # Any vel_* param switches the plugin back to VELOCITY_PID.
        assert "vel_kp" not in params, name
        assert "vel_ki" not in params, name
        assert "vel_kd" not in params, name


def test_arm_joints_use_a_direct_position_command_without_a_pid():
    """The simulated arm must be kinematic, not a torque PID.

    A plain position command makes gazebo_ros2_control call SetPosition()
    every controller update, so the simulated joint angle follows the target
    directly.  Adding pos_* gains switches the plugin to a force-producing
    position PID, which makes current lag the target.
    """
    xml = xacro.process_file(
        str(PACKAGE / "description" / "robot.urdf.xacro"),
        mappings={"robot_config": "arm_drivebase"},
    ).toxml()
    system = ET.fromstring(xml).find("ros2_control[@name='GazeboSystem']")
    assert system is not None

    for name in (
        "arm_base_joint",
        "arm_shoulder_joint",
        "arm_elbow_joint",
        "arm_wrist_bend_joint",
        "arm_wrist_twist_joint",
        "arm_gripper_joint",
    ):
        joint = system.find(f"joint[@name='{name}']")
        assert joint is not None, name
        command = joint.find("command_interface")
        assert command is not None, name
        assert command.attrib["name"] == "position", name
        params = {
            param.attrib["name"]: param.text
            for param in joint.findall("param")
        }
        assert "pos_kp" not in params, name
        assert "pos_ki" not in params, name
        assert "pos_kd" not in params, name


def _processed_urdf() -> ET.Element:
    """Return the processed full robot description as an element tree."""
    xml = xacro.process_file(
        str(PACKAGE / "description" / "robot.urdf.xacro"),
        mappings={"robot_config": "arm_drivebase"},
    ).toxml()
    return ET.fromstring(xml)


def test_arm_joint_limits_carry_the_motor_nameplate():
    """Arm effort ceilings use the Tinsmith and Dynamixel servos."""
    root = _processed_urdf()
    expected = {
        "arm_base_joint": motors.ARM_TINSMITH_TORQUE_NM,
        "arm_shoulder_joint": motors.ARM_TINSMITH_TORQUE_NM,
        "arm_elbow_joint": motors.ARM_TINSMITH_TORQUE_NM,
        "arm_wrist_bend_joint": motors.ARM_DYNAMIXEL_TORQUE_NM,
        "arm_wrist_twist_joint": motors.ARM_DYNAMIXEL_TORQUE_NM,
        "arm_gripper_joint": motors.ARM_DYNAMIXEL_TORQUE_NM,
    }
    for name, effort in expected.items():
        joint = root.find(f"joint[@name='{name}']")
        assert joint is not None, name
        limit = joint.find("limit")
        assert float(limit.attrib["effort"]) == pytest.approx(effort), name


def test_chassis_bottom_sits_below_the_axle_plane():
    """The chassis bottom is a small drop below the wheel axle.

    The geometry constant is the vertical drop from the axle centreline
    down to the chassis bottom.  The CAD frame clears the ground by about
    half a wheel diameter, so the bottom is only slightly below the axle.
    """
    root = _processed_urdf()
    joint = root.find("joint[@name='chassis_joint']")
    assert joint is not None
    origin_z = float(joint.find("origin").attrib["xyz"].split()[2])

    expected = (
        geometry.CHASSIS_HEIGHT_M / 2.0
        - geometry.WHEEL_AXLE_TO_CHASSIS_BOTTOM_M
    )
    assert origin_z == pytest.approx(expected)
    # The chassis bottom must end up below the axle plane (negative z).
    bottom = origin_z - geometry.CHASSIS_HEIGHT_M / 2.0
    assert bottom == pytest.approx(
        -geometry.WHEEL_AXLE_TO_CHASSIS_BOTTOM_M)
    # ...but high enough for the CAD's belly clearance.
    clearance = bottom + geometry.WHEEL_RADIUS_M
    assert clearance == pytest.approx(
        geometry.CHASSIS_GROUND_CLEARANCE_M)
    assert 0.13 <= clearance <= 0.15
    assert geometry.CHASSIS_LENGTH_M / geometry.CHASSIS_WIDTH_M == \
        pytest.approx(1.6, rel=0.05)


def test_base_footprint_sits_on_the_ground_plane():
    """REP-120 puts base_footprint on the floor under base_link."""
    root = _processed_urdf()
    joint = root.find("joint[@name='base_footprint_joint']")
    assert joint is not None
    assert joint.find("parent").attrib["link"] == "base_link"
    z = float(joint.find("origin").attrib["xyz"].split()[2])
    assert z == pytest.approx(-geometry.WHEEL_RADIUS_M)


def test_wheel_collision_is_a_tyre_and_contact_is_stable():
    """A cylinder gives a tread line contact, and kp stays stable."""
    root = _processed_urdf()
    for name in ("left_front_wheel", "right_rear_wheel"):
        link = root.find(f"link[@name='{name}']")
        assert link is not None, name
        cylinder = link.find("collision/geometry/cylinder")
        assert cylinder is not None, name
        assert float(cylinder.attrib["radius"]) == pytest.approx(
            geometry.WHEEL_RADIUS_M), name
        assert float(cylinder.attrib["length"]) == pytest.approx(
            geometry.WHEEL_WIDTH_M), name
        assert link.find("collision/geometry/sphere") is None, name

        gazebo = root.find(f"gazebo[@reference='{name}']")
        assert 0.0 < float(gazebo.find("kp").text) <= 1.0e6, name


def test_steering_pods_stay_fixed_for_skid_steer():
    """The rover is skid-steer, so the pods have no steering actuator."""
    root = _processed_urdf()
    for name in (
        "left_front_steer_joint", "left_rear_steer_joint",
        "right_front_steer_joint", "right_rear_steer_joint",
    ):
        joint = root.find(f"joint[@name='{name}']")
        assert joint is not None, name
        assert joint.attrib["type"] == "fixed", name


def test_wheel_joint_limits_carry_the_motor_nameplate():
    """The URDF wheel limits document the geared NEO stall/free values."""
    root = _processed_urdf()
    for name in ("left_front_wheel_joint", "right_rear_wheel_joint"):
        joint = root.find(f"joint[@name='{name}']")
        assert joint is not None, name
        limit = joint.find("limit")
        assert float(limit.attrib["effort"]) == pytest.approx(
            motors.DRIVE_STALL_TORQUE_NM), name
        assert float(limit.attrib["velocity"]) == pytest.approx(
            motors.DRIVE_FREE_SPEED_RAD_S), name


def test_rockers_pivot_on_the_transverse_pitch_axis():
    """Each rocker pitches fore-aft, mounted up on the chassis side.

    The arm carries one front and one rear wheel, so its pivot must be the
    transverse Y axis.  An X axis would swing the whole arm sideways
    instead of letting the two wheels seesaw over a bump.
    """
    root = _processed_urdf()
    origins = {}
    for name in ("left_rocker_joint", "right_rocker_joint"):
        joint = root.find(f"joint[@name='{name}']")
        assert joint is not None, name
        assert joint.attrib["type"] == "revolute", name
        axis = [float(v) for v in joint.find("axis").attrib["xyz"].split()]
        assert axis == [0.0, 1.0, 0.0], name  # transverse pitch axis
        xyz = [float(v) for v in joint.find("origin").attrib["xyz"].split()]
        origins[name] = xyz

    # Both pivots share one height above the axle plane, symmetrically
    # about the centreline, and sit inboard of the wheel track so the
    # wheels can hang outboard of the suspension arms.
    track = geometry.WHEEL_PARALLEL_AXIS_DISTANCE_M / 2.0
    assert origins["left_rocker_joint"][0:1] == [0.0]
    assert origins["right_rocker_joint"][0:1] == [0.0]
    assert origins["left_rocker_joint"][2] > 0.0
    assert origins["left_rocker_joint"][2] == pytest.approx(
        origins["right_rocker_joint"][2])
    assert 0.0 < origins["left_rocker_joint"][1] < track
    assert origins["left_rocker_joint"][1] == pytest.approx(
        -origins["right_rocker_joint"][1])


def test_wheels_hang_from_rigid_steer_pods_on_the_rockers():
    """The CAD structure: wheel -> steer pod -> rocker arm -> base_link."""
    root = _processed_urdf()
    corners = {
        "left_front_wheel_joint": ("left_front_steer", "left_rocker"),
        "left_rear_wheel_joint": ("left_rear_steer", "left_rocker"),
        "right_front_wheel_joint": ("right_front_steer", "right_rocker"),
        "right_rear_wheel_joint": ("right_rear_steer", "right_rocker"),
    }
    half_wheelbase = geometry.WHEEL_PERPENDICULAR_CENTER_DISTANCE_M / 2.0
    for wheel_joint, (steer, rocker) in corners.items():
        # The wheel spins on the steer pod.
        joint = root.find(f"joint[@name='{wheel_joint}']")
        assert joint is not None, wheel_joint
        assert joint.attrib["type"] == "continuous", wheel_joint
        assert joint.find("parent").attrib["link"] == steer, wheel_joint

        # The steer pod is rigid at the end of the rocker leg.
        steer_joint = root.find(f"joint[@name='{steer}_joint']")
        assert steer_joint is not None, steer
        assert steer_joint.attrib["type"] == "fixed", steer
        assert steer_joint.find("parent").attrib["link"] == rocker, steer
        origin = steer_joint.find("origin")
        x = float(origin.attrib["xyz"].split()[0])
        z = float(origin.attrib["xyz"].split()[2])
        assert abs(abs(x) - half_wheelbase) < 1e-9, steer
        assert z < 0.0  # the leg reaches down from the pivot to the pod


def test_tie_rod_is_merged_into_the_rocker_link():
    """Option A: the closed-loop tie-rod is a rigid rocker visual.

    URDF cannot express the bell-crank loop, so there must be no separate
    tie-rod joint or link; the tie bar lives inside each rocker link.
    """
    root = _processed_urdf()
    for element in list(root.findall("joint")) + list(root.findall("link")):
        name = element.attrib.get("name", "")
        assert "tie" not in name, name


def test_tie_rod_runs_from_the_pivot_back_to_the_rear_knuckle():
    """The CAD tie-rod is a rearward four-bar, not a short centre bar.

    A drop link leaves the pivot housing; the horizontal pushrod then runs
    to a tab just below the rear hub.  That linkage holds the rear steering
    axis upright as the rocker pitches.  The URDF keeps the steer joint
    fixed, so the merged visual stays aligned with both endpoints.
    """
    root = _processed_urdf()
    half_wheelbase = geometry.WHEEL_PERPENDICULAR_CENTER_DISTANCE_M / 2.0
    pivot_z = float(
        root.find("joint[@name='left_rocker_joint']/origin")
        .attrib["xyz"].split()[2])

    for side in ("left", "right"):
        rocker = root.find(f"link[@name='{side}_rocker']")
        visuals = {
            visual.attrib.get("name"): visual
            for visual in rocker.findall("visual")
        }
        rod = visuals["tie_rod"]
        origin = [float(v) for v in rod.find("origin").attrib["xyz"].split()]
        size = [
            float(v) for v in
            rod.find("geometry/box").attrib["size"].split()
        ]
        # Horizontal rod from the pivot (x = 0) to the rear hub (-X).
        assert origin[0] == pytest.approx(-half_wheelbase / 2.0)
        assert size[0] == pytest.approx(half_wheelbase)
        assert origin[0] + size[0] / 2.0 == pytest.approx(0.0, abs=1e-9)
        assert origin[0] - size[0] / 2.0 == pytest.approx(
            -half_wheelbase, abs=1e-9)
        # Below the axle plane, and below the steering pivot.
        assert origin[2] < -pivot_z

        drop = visuals["tie_rod_drop_link"]
        drop_origin = [
            float(v) for v in drop.find("origin").attrib["xyz"].split()]
        drop_size = [
            float(v) for v in
            drop.find("geometry/box").attrib["size"].split()
        ]
        assert drop_origin[0] == pytest.approx(0.0, abs=1e-9)
        assert drop_origin[2] == pytest.approx(origin[2] / 2.0)
        assert drop_size[2] == pytest.approx(-origin[2])

        tab = visuals["tie_rod_rear_tab"]
        tab_origin = [
            float(v) for v in tab.find("origin").attrib["xyz"].split()]
        assert tab_origin[0] == pytest.approx(-half_wheelbase)
        assert tab_origin[2] == pytest.approx(origin[2])

        # World-Z: the rod is tucked under the raised chassis floor but
        # still well above the ground plane.
        tie_world_z = pivot_z + origin[2]
        chassis_bottom = (
            geometry.CHASSIS_CENTER_Z_M - geometry.CHASSIS_HEIGHT_M / 2.0)
        assert tie_world_z < chassis_bottom
        assert tie_world_z > -geometry.WHEEL_RADIUS_M


def test_front_is_positive_x_and_the_masts_match_the_cad_corners():
    """+X is the LiDAR/front end; the camera mast is at the rear.

    The diff-drive wheel axes push the rover toward +X for a positive
    linear command, so this convention is what makes forward drive match
    the hardware.  The CAD puts the tall camera mast on the rear-left
    corner and the short GPS/comms mast on the rear-right corner.
    """
    root = _processed_urdf()
    laser_x = float(
        root.find("joint[@name='laser_joint']/origin")
        .attrib["xyz"].split()[0])
    camera_xyz = [
        float(v) for v in
        root.find("joint[@name='camera_mast_joint']/origin")
        .attrib["xyz"].split()]
    gps_xyz = [
        float(v) for v in
        root.find("joint[@name='gps_mast_joint']/origin")
        .attrib["xyz"].split()]
    assert laser_x > 0.0
    assert camera_xyz[0] < 0.0
    assert camera_xyz[1] > 0.0
    assert gps_xyz[0] < 0.0
    assert gps_xyz[1] < 0.0

    for side in ("left", "right"):
        for corner, sign in (("front", 1.0), ("rear", -1.0)):
            joint = root.find(
                f"joint[@name='{side}_{corner}_steer_joint']")
            assert joint is not None, corner
            x = float(joint.find("origin").attrib["xyz"].split()[0])
            assert x * sign > 0.0, f"{side} {corner}"


def test_rocker_legs_angle_down_to_the_wheels():
    """The CAD arms drop from a high chassis-side pivot to the axles.

    Flat, axle-height arms made the chassis look like it sat on the floor.
    """
    root = _processed_urdf()
    pivot_joint = root.find("joint[@name='left_rocker_joint']")
    pivot_z = float(pivot_joint.find("origin").attrib["xyz"].split()[2])
    assert pivot_z >= 0.09  # clearly above the axle plane

    # The leg carriers (steer pods) hang that same distance below the pivot,
    # so the wheels still touch the ground at z = 0.
    for name in ("left_front_steer_joint", "right_rear_steer_joint"):
        joint = root.find(f"joint[@name='{name}']")
        assert joint is not None, name
        z = float(joint.find("origin").attrib["xyz"].split()[2])
        assert z == pytest.approx(-pivot_z), name

    # Both rocker legs are visibly pitched, not horizontal.
    rocker = root.find("link[@name='left_rocker']")
    pitches = []
    for visual in rocker.findall("visual"):
        origin = visual.find("origin")
        box = visual.find("geometry/box")
        if origin is None or box is None:
            continue
        if visual.attrib.get("name", "").startswith("tie_rod"):
            continue
        x = float(origin.attrib["xyz"].split()[0])
        if abs(x) < 0.1:  # the hub lives near x = 0
            continue
        pitches.append(abs(float(origin.attrib["rpy"].split()[1])))
    assert pitches, "rocker legs must have pitched visuals"
    assert min(pitches) > math.radians(10.0)


def test_rocker_leg_visuals_run_from_pivot_to_wheel():
    """Each leg must actually span pivot to axle, not tilt upward.

    The box midpoint alone is not enough, since a leg with the wrong
    pitch sign still has a midpoint below the pivot and looks merely
    angled.  Transform each visual's long axis and check its endpoints.
    """
    root = _processed_urdf()
    rocker = root.find("link[@name='left_rocker']")
    pivot_joint = root.find("joint[@name='left_rocker_joint']")
    pivot_z = float(pivot_joint.find("origin").attrib["xyz"].split()[2])

    legs = 0
    for visual in rocker.findall("visual"):
        origin = visual.find("origin")
        box = visual.find("geometry/box")
        if origin is None or box is None:
            continue
        if visual.attrib.get("name", "").startswith("tie_rod"):
            continue
        center = [float(v) for v in origin.attrib["xyz"].split()]
        if abs(center[0]) < 0.1:  # hub lives at x = 0
            continue
        length = float(box.attrib["size"].split()[0])
        pitch = float(origin.attrib["rpy"].split()[1])
        # URDF pitch about +Y takes local +X to (cos, 0, -sin).
        half_x = math.cos(pitch) * length / 2.0
        half_z = -math.sin(pitch) * length / 2.0
        ends = (
            (center[0] + half_x, center[2] + half_z),
            (center[0] - half_x, center[2] - half_z),
        )
        wheel_x = 2.0 * center[0]
        expected = ((0.0, 0.0), (wheel_x, -pivot_z))
        for ex, ez in expected:
            assert any(
                math.hypot(x - ex, z - ez) < 1e-9 for x, z in ends), (
                    f"leg at x={center[0]:.3f} does not reach "
                    f"({ex:.3f}, {ez:.3f}); ends are {ends}")
        legs += 1
    assert legs == 2


def test_steer_pods_sit_above_the_wheel():
    """The servo pod must not be buried in the wheel."""
    root = _processed_urdf()
    for name in ("left_front_steer", "right_front_steer"):
        link = root.find(f"link[@name='{name}']")
        assert link is not None, name

        visual = link.find("visual")
        origin_z = float(visual.find("origin").attrib["xyz"].split()[2])
        pod = visual.find("geometry/cylinder")
        assert pod is not None, name
        pod_half = float(pod.attrib["length"]) / 2.0
        # The whole pod is above the top of the tyre.
        assert origin_z - pod_half >= geometry.WHEEL_RADIUS_M, name


def test_steering_axis_passes_through_the_wheel_centre():
    """The steering joint has zero scrub radius at the wheel hub.

    The old model put the steer joint at the rocker plane and the wheel
    outboard on a stub, so the wheel swept a wide arc when steered.  The
    CAD steering axis runs through the hub centre.
    """
    root = _processed_urdf()
    track = geometry.WHEEL_PARALLEL_AXIS_DISTANCE_M / 2.0
    corners = {
        "left_front_wheel_joint": (
            "left_front_steer_joint", "left_rocker_joint"),
        "left_rear_wheel_joint": (
            "left_rear_steer_joint", "left_rocker_joint"),
        "right_front_wheel_joint": (
            "right_front_steer_joint", "right_rocker_joint"),
        "right_rear_wheel_joint": (
            "right_rear_steer_joint", "right_rocker_joint"),
    }
    for wheel_joint, (steer_joint, rocker_joint) in corners.items():
        rocker = root.find(f"joint[@name='{rocker_joint}']")
        steer = root.find(f"joint[@name='{steer_joint}']")
        wheel = root.find(f"joint[@name='{wheel_joint}']")
        assert wheel is not None, wheel_joint

        rocker_y = float(rocker.find("origin").attrib["xyz"].split()[1])
        steer_y = float(steer.find("origin").attrib["xyz"].split()[1])
        wheel_y = float(wheel.find("origin").attrib["xyz"].split()[1])

        wheel_center_y = rocker_y + steer_y + wheel_y
        # The wheel centreline lands exactly on the track width, and the
        # steer joint is on that same centreline.
        assert abs(wheel_center_y) == pytest.approx(track), wheel_joint
        assert abs(rocker_y + steer_y) == pytest.approx(track), wheel_joint
        assert wheel_y == pytest.approx(0.0), wheel_joint


def test_steering_pods_have_inboard_motor_and_wrap_the_hub():
    """The CAD servo sits inboard of the tyre on a C-shaped bracket."""
    root = _processed_urdf()
    for name in ("left_front_steer", "right_front_steer"):
        link = root.find(f"link[@name='{name}']")
        assert link is not None, name

        visuals = link.findall("visual")
        servo = visuals[0]
        servo_y = float(servo.find("origin").attrib["xyz"].split()[1])
        tyre_half_width = geometry.WHEEL_WIDTH_M / 2.0
        assert abs(servo_y) > tyre_half_width, name
        assert abs(servo_y) - tyre_half_width >= 0.03, name

        # The top bridge spans from the inboard servo to the steering-axis
        # centreline, and the lower stub axle closes the C.
        bridges = [
            visual for visual in visuals
            if (box := visual.find("geometry/box")) is not None
            and float(box.attrib["size"].split()[2]) < 0.02
        ]
        assert bridges, name
        stub = [
            visual for visual in visuals
            if visual.find("geometry/cylinder") is not None
        ]
        assert len(stub) >= 2, name


def test_camera_is_mounted_on_a_mast_from_the_chassis():
    """The camera must hang off a real mast, not float above the arm."""
    root = _processed_urdf()
    mast_joint = root.find("joint[@name='camera_mast_joint']")
    assert mast_joint is not None
    assert mast_joint.attrib["type"] == "fixed"
    assert mast_joint.find("parent").attrib["link"] == "chassis"
    assert mast_joint.find("child").attrib["link"] == "camera_mast_link"

    mast = root.find("link[@name='camera_mast_link']")
    assert mast is not None
    assert mast.find("visual") is not None
    assert mast.find("collision") is not None
    assert mast.find("inertial") is not None

    gps_joint = root.find("joint[@name='gps_mast_joint']")
    assert gps_joint is not None
    assert gps_joint.attrib["type"] == "fixed"
    assert gps_joint.find("parent").attrib["link"] == "chassis"
    gps = root.find("link[@name='gps_mast_link']")
    assert gps is not None
    assert gps.find("visual") is not None
    assert gps.find("collision") is not None

    # The masts stand on the chassis top surface, and the camera joint sits
    # exactly on the mast top surface.
    mast_z = float(mast_joint.find("origin").attrib["xyz"].split()[2])
    gps_z = float(gps_joint.find("origin").attrib["xyz"].split()[2])
    assert mast_z == pytest.approx(geometry.CHASSIS_HEIGHT_M / 2.0)
    assert gps_z == pytest.approx(geometry.CHASSIS_HEIGHT_M / 2.0)
    mast_length = float(
        mast.find("visual/geometry/cylinder").attrib["length"])
    gps_length = float(
        gps.find("visual/geometry/cylinder").attrib["length"])
    assert gps_length < mast_length
    camera_joint = root.find("joint[@name='camera_joint']")
    assert camera_joint.find("parent").attrib["link"] == "camera_mast_link"
    camera_z = float(camera_joint.find("origin").attrib["xyz"].split()[2])
    assert camera_z == pytest.approx(mast_length)


def test_camera_and_lidar_frames_are_level():
    """The sensor frames point horizontally, not into the ground."""
    root = _processed_urdf()
    laser = root.find("joint[@name='laser_joint']")
    assert laser is not None
    rpy = [float(v) for v in laser.find("origin").attrib["rpy"].split()]
    assert rpy == pytest.approx([0.0, 0.0, 0.0])

    camera = root.find("joint[@name='camera_joint']")
    assert camera is not None
    rpy = [float(v) for v in camera.find("origin").attrib["rpy"].split()]
    assert rpy == pytest.approx([0.0, 0.0, 0.0])


def _link_mass(root, name):
    """Return one link's inertial mass [kg], or zero when it has none."""
    mass = root.find(f"link[@name='{name}']/inertial/mass")
    return float(mass.attrib["value"]) if mass is not None else 0.0


def _xyz_rpy(node):
    """Return a joint or visual's origin as (xyz, rpy) tuples."""
    origin = node.find("origin")
    if origin is None:
        return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
    xyz = tuple(float(v) for v in origin.attrib.get("xyz", "0 0 0").split())
    rpy = tuple(float(v) for v in origin.attrib.get("rpy", "0 0 0").split())
    return xyz, rpy


def _link_visuals(link, mirror_y=False):
    """Describe a link's visuals so mirrored links can be compared."""
    signature = []
    for visual in link.findall("visual"):
        geometry = visual.find("geometry")
        shape = (
            next(iter(geometry))
            if geometry is not None and len(geometry)
            else None
        )
        xyz, rpy = _xyz_rpy(visual)
        if mirror_y:
            xyz = (xyz[0], -xyz[1], xyz[2])
        material = visual.find("material")
        signature.append((
            shape.tag if shape is not None else None,
            tuple(sorted(shape.attrib.items())) if shape is not None else (),
            xyz,
            rpy,
            material.attrib.get("name") if material is not None else None,
        ))
    return signature


def _rotation_from_rpy(rpy):
    """Return the 3x3 rotation matrix for fixed-axis roll/pitch/yaw."""
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def _rotation_about_axis(axis, angle):
    """Return the 3x3 rotation matrix for an arbitrary unit axis."""
    axis = np.asarray(axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    kx, ky, kz = axis
    k = np.array([
        [0.0, -kz, ky],
        [kz, 0.0, -kx],
        [-ky, kx, 0.0],
    ])
    return np.eye(3) + math.sin(angle) * k \
        + (1.0 - math.cos(angle)) * (k @ k)


def _urdf_tool_position(root, angles):
    """Return the URDF tool position in the controller's arm frame [in].

    The controller uses +Y forward, +X right, +Z up.  The URDF uses
    +X forward, +Y left, +Z up, so the result is rotated back into the
    controller convention for a direct comparison.
    """
    by_child = {
        joint.find("child").attrib["link"]: joint
        for joint in root.findall("joint")
    }
    ordered = []
    link = "arm_tool_link"
    while link in by_child:
        joint = by_child[link]
        ordered.append(joint)
        link = joint.find("parent").attrib["link"]
    ordered.reverse()

    transform = np.eye(4)
    for joint in ordered:
        xyz, rpy = _xyz_rpy(joint)
        origin = np.eye(4)
        origin[:3, :3] = _rotation_from_rpy(rpy)
        origin[:3, 3] = xyz
        transform = transform @ origin
        if joint.attrib["type"] != "revolute":
            continue
        axis = [float(v) for v in joint.find("axis").attrib["xyz"].split()]
        angle = math.radians(angles.get(joint.attrib["name"], 0.0))
        motion = np.eye(4)
        motion[:3, :3] = _rotation_about_axis(axis, angle)
        transform = transform @ motion

    # URDF (+X forward, +Y left) -> controller (+Y forward, +X right).
    position = transform[:3, 3] / geometry.METERS_PER_INCH
    return np.array([-position[1], position[0], position[2]])


def _controller_tool_position(shoulder, elbow, wrist_bend):
    """Return the analytic arm-model tool position [in] for planar pose.

    This is the same chain as ``helpers.kinematics.model``: A0 up, then
    shoulder, elbow and wrist-bend pitch joints with the A1/A2/A3 links.
    The arm links are parallel, so the tool is a simple three-segment
    planar chain in front of the base.
    """
    q1 = math.radians(shoulder)
    q2 = q1 + math.radians(elbow)
    q3 = q2 + math.radians(wrist_bend)
    y = (
        geometry.ARM_UPPER_ARM_IN * math.cos(q1)
        + geometry.ARM_FOREARM_IN * math.cos(q2)
        + geometry.ARM_GRIPPER_IN * math.cos(q3)
    )
    z = (
        geometry.ARM_BASE_HEIGHT_IN
        + geometry.ARM_UPPER_ARM_IN * math.sin(q1)
        + geometry.ARM_FOREARM_IN * math.sin(q2)
        + geometry.ARM_GRIPPER_IN * math.sin(q3)
    )
    return np.array([0.0, y, z])


def test_arm_urdf_kinematics_match_the_controller_model():
    """The sim arm must use the same joint-axis convention as the controller.

    The xacro was once rewritten with shoulder/elbow/wrist-bend axes on Y and
    links on Z.  The joint order stayed the same, but the same joint angle
    then produced a different physical pose, so flip travelled down instead
    of over the top and teleop planned against the wrong arm.  Compare the
    URDF FK to the controller's analytic FK up to a constant base offset.
    """
    root = _processed_urdf()
    home = [0.0, 45.0, -45.0, 0.0, 0.0]
    home_angles = {
        "arm_shoulder_joint": home[1],
        "arm_elbow_joint": home[2],
        "arm_wrist_bend_joint": home[3],
        "arm_wrist_twist_joint": home[4],
    }
    offset = _urdf_tool_position(root, home_angles) \
        - _controller_tool_position(home[1], home[2], home[3])

    poses = (
        home,
        [0.0, 90.0, 0.0, 0.0, 0.0],
        [0.0, 135.0, 45.0, 0.0, 0.0],
        [0.0, 60.0, -15.0, 0.0, 0.0],
        [0.0, 30.0, -90.0, 0.0, 0.0],
    )
    for pose in poses:
        angles = {
            "arm_shoulder_joint": pose[1],
            "arm_elbow_joint": pose[2],
            "arm_wrist_bend_joint": pose[3],
            "arm_wrist_twist_joint": pose[4],
        }
        urdf = _urdf_tool_position(root, angles) - offset
        expected = _controller_tool_position(pose[1], pose[2], pose[3])
        assert urdf == pytest.approx(expected, abs=2.0), pose

    # A flip from home must travel over the top and backwards, not fold down.
    flip_angles = {
        "arm_shoulder_joint": 135.0,
        "arm_elbow_joint": 45.0,
        "arm_wrist_bend_joint": 0.0,
        "arm_wrist_twist_joint": 0.0,
    }
    flip = _urdf_tool_position(root, flip_angles) - offset
    assert flip[1] < -30.0
    assert flip[2] > 10.0

    # Straight up must be high, not forward and below the base.
    straight_angles = {
        "arm_shoulder_joint": 90.0,
        "arm_elbow_joint": 0.0,
        "arm_wrist_bend_joint": 0.0,
        "arm_wrist_twist_joint": 0.0,
    }
    straight = _urdf_tool_position(root, straight_angles) - offset
    assert abs(straight[1]) < 2.0
    assert straight[2] > 50.0


def test_arm_xacro_keeps_the_controller_joint_convention():
    """Guard the joint axes and base mount that define the controller frame."""
    root = _processed_urdf()
    for name in (
        "arm_shoulder_joint",
        "arm_elbow_joint",
        "arm_wrist_bend_joint",
    ):
        joint = root.find(f"joint[@name='{name}']")
        assert joint is not None, name
        axis = [float(v) for v in joint.find("axis").attrib["xyz"].split()]
        assert axis == pytest.approx([1.0, 0.0, 0.0]), name

    twist = root.find("joint[@name='arm_wrist_twist_joint']")
    assert twist is not None
    axis = [float(v) for v in twist.find("axis").attrib["xyz"].split()]
    assert axis == pytest.approx([0.0, 1.0, 0.0])

    mount = root.find("joint[@name='arm_base_mount_joint']")
    assert mount is not None
    _, rpy = _xyz_rpy(mount)
    assert rpy == pytest.approx((0.0, 0.0, -math.pi / 2.0))


def test_arm_base_is_centered_on_the_chassis_top():
    """The arm mounts at the centre of the chassis top surface."""
    root = _processed_urdf()
    mount_xyz, _ = _xyz_rpy(
        root.find("joint[@name='arm_base_mount_joint']"))
    chassis_box = root.find("link[@name='chassis']/visual/geometry/box")
    chassis_size = [float(v) for v in chassis_box.attrib["size"].split()]

    assert mount_xyz[0] == pytest.approx(0.0)
    assert mount_xyz[1] == pytest.approx(0.0)
    assert mount_xyz[2] == pytest.approx(chassis_size[2] / 2.0)

    # Even at centre, the yaw hub clears both rear masts.
    yaw_hub = root.find("link[@name='arm_yaw_link']/visual/geometry/cylinder")
    yaw_radius = float(yaw_hub.attrib["radius"])
    for mast in ("camera_mast", "gps_mast"):
        mast_xyz, _ = _xyz_rpy(
            root.find(f"joint[@name='{mast}_joint']"))
        mast_cylinder = root.find(
            f"link[@name='{mast}_link']/visual/geometry/cylinder")
        mast_radius = float(mast_cylinder.attrib["radius"])
        distance = math.hypot(mount_xyz[0] - mast_xyz[0],
                              mount_xyz[1] - mast_xyz[1])
        assert distance > yaw_radius + mast_radius + 0.05, mast


def test_left_and_right_suspension_parts_are_mirrored():
    """Both sides share one geometry, mirrored about the y = 0 plane."""
    root = _processed_urdf()
    pairs = (
        "left_rocker", "right_rocker",
        "left_bracket", "right_bracket",
        "left_front_steer", "right_front_steer",
        "left_rear_steer", "right_rear_steer",
        "left_front_wheel", "right_front_wheel",
        "left_rear_wheel", "right_rear_wheel",
    )
    for left, right in zip(pairs[::2], pairs[1::2]):
        left_joint = root.find(f"joint[@name='{left}_joint']")
        right_joint = root.find(f"joint[@name='{right}_joint']")
        left_xyz, left_rpy = _xyz_rpy(left_joint)
        right_xyz, right_rpy = _xyz_rpy(right_joint)

        assert left_xyz[0] == pytest.approx(right_xyz[0]), left
        assert left_xyz[1] == pytest.approx(-right_xyz[1]), left
        assert left_xyz[2] == pytest.approx(right_xyz[2]), left
        assert left_rpy == pytest.approx(right_rpy), left

        left_link = root.find(f"link[@name='{left}']")
        right_link = root.find(f"link[@name='{right}']")
        assert _link_visuals(left_link) == \
            _link_visuals(right_link, mirror_y=True), left
        assert len(left_link.findall("collision")) == \
            len(right_link.findall("collision")), left

    # The white differential drop link, pushrod, and rear tab must exist
    # on both rockers, not just the side facing the camera.
    for name in ("left_rocker", "right_rocker"):
        link = root.find(f"link[@name='{name}']")
        white = [
            visual for visual in link.findall("visual")
            if visual.find("material") is not None
            and visual.find("material").attrib.get("name") == "white"
        ]
        assert len(white) == 3, name


def test_forearm_parallel_bars_are_capped_at_the_wrist():
    """A cross-bar closes the two forearm links where they meet the wrist."""
    root = _processed_urdf()
    link = root.find("link[@name='arm_forearm_link']")
    wrist_y = _xyz_rpy(
        root.find("joint[@name='arm_wrist_bend_joint']"))[0][1]

    caps = []
    for visual in link.findall("visual"):
        box = visual.find("geometry/box")
        if box is None:
            continue
        size = [float(v) for v in box.attrib["size"].split()]
        if size[2] > 0.10:
            caps.append((visual, size))

    assert len(caps) == 1
    cap, size = caps[0]
    cap_xyz, cap_rpy = _xyz_rpy(cap)
    assert cap_xyz[1] == pytest.approx(wrist_y)
    assert cap_rpy == pytest.approx((0.0, 0.0, 0.0))

    bar_offsets = [
        abs(_xyz_rpy(visual)[0][2])
        for visual in link.findall("visual")
        if visual is not cap
    ]
    assert size[2] >= 2.0 * max(bar_offsets)


def test_gripper_fingers_close_instead_of_rotating_the_body():
    """Gripper travel is 0 open / 90 deg closed; only the fingers move."""
    root = _processed_urdf()

    mount = root.find("joint[@name='arm_gripper_mount_joint']")
    assert mount is not None, "gripper palm mount"
    assert mount.attrib["type"] == "fixed"
    assert mount.find("parent").attrib["link"] == "arm_tool_link"
    assert mount.find("child").attrib["link"] == "arm_gripper_link"

    actuator = root.find("joint[@name='arm_gripper_joint']")
    assert actuator is not None, "gripper actuator"
    assert actuator.attrib["type"] == "revolute"
    assert actuator.find("parent").attrib["link"] == "arm_gripper_link"
    assert actuator.find("child").attrib["link"] == "arm_gripper_crank_link"
    limit = actuator.find("limit")
    assert float(limit.attrib["lower"]) == pytest.approx(0.0)
    assert float(limit.attrib["upper"]) == pytest.approx(math.pi / 2)

    for index in range(3):
        name = f"arm_gripper_finger_{index}_joint"
        joint = root.find(f"joint[@name='{name}']")
        assert joint is not None, name
        assert joint.attrib["type"] == "revolute"
        assert joint.find("parent").attrib["link"] == "arm_gripper_link"
        assert joint.find("child").attrib["link"] == \
            f"arm_gripper_finger_{index}_link"
        mimic = joint.find("mimic")
        assert mimic is not None, name
        assert mimic.attrib["joint"] == "arm_gripper_joint", name
        assert float(mimic.attrib["multiplier"]) == pytest.approx(0.30), name
        assert joint.find("child").attrib["link"] != "arm_gripper_link"


def test_simulated_masses_match_the_hardware_budget():
    """Gazebo must use the 30 kg body / 4-4-4-5 kg arm mass budget."""
    root = _processed_urdf()
    assert _link_mass(root, "chassis") == pytest.approx(30.0)

    arm_groups = {
        "base": (
            "arm_base_link",
            "arm_yaw_link",
        ),
        "shoulder": (
            "arm_shoulder_link",
            "arm_upper_link",
        ),
        "elbow": (
            "arm_forearm_link",
        ),
        "wrist_end_effector": (
            "arm_wrist_bend_link",
            "arm_wrist_twist_link",
            "arm_tool_shaft_link",
            "arm_tool_link",
            "arm_gripper_link",
            "arm_gripper_crank_link",
            "arm_gripper_finger_0_link",
            "arm_gripper_finger_1_link",
            "arm_gripper_finger_2_link",
        ),
    }
    expected_group_mass = {
        "base": 4.0,
        "shoulder": 4.0,
        "elbow": 4.0,
        "wrist_end_effector": 5.0,
    }

    arm_mass = 0.0
    for group, links in arm_groups.items():
        mass = sum(_link_mass(root, link) for link in links)
        assert mass == pytest.approx(expected_group_mass[group]), group
        arm_mass += mass
    assert arm_mass == pytest.approx(17.0)


def test_rocker_joints_have_real_swing_limits_and_damping():
    """A passive rocker still needs finite swing and damping."""
    root = _processed_urdf()
    for name in ("left_rocker_joint", "right_rocker_joint"):
        joint = root.find(f"joint[@name='{name}']")
        assert joint is not None, name
        limit = joint.find("limit")
        lower = float(limit.attrib["lower"])
        upper = float(limit.attrib["upper"])
        assert lower < 0.0 < upper, name
        assert upper - lower <= math.pi / 2.0, name
        assert float(limit.attrib["effort"]) > 0.0, name
        assert float(limit.attrib["velocity"]) > 0.0, name
        damping = joint.find("dynamics")
        assert damping is not None, name
        assert float(damping.attrib["damping"]) > 0.0, name


def test_rocker_joints_are_centred_against_the_chassis_pitch_mode():
    """The URDF lacks the real left/right differential, so each rocker
    pivot carries a stiff centring spring.  Without it the free common
    pitch mode lets gravity tip the chassis onto the rocker stops."""
    root = _processed_urdf()
    stiffnesses = {}
    for name in ("left_rocker_joint", "right_rocker_joint"):
        extensions = [
            gazebo for gazebo in root.findall("gazebo")
            if gazebo.attrib.get("reference") == name
        ]
        assert len(extensions) == 1, name
        spring = extensions[0].find("springStiffness")
        assert spring is not None, name
        stiffnesses[name] = float(spring.text)
        assert stiffnesses[name] > 0.0, name
        implicit = extensions[0].find("implicitSpringDamper")
        assert implicit is not None and implicit.text.lower() == "true", name
    # Symmetric hardware must centre both sides identically.
    assert stiffnesses["left_rocker_joint"] == pytest.approx(
        stiffnesses["right_rocker_joint"])
