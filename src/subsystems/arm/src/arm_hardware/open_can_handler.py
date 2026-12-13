"""OpenCAN (CANopen SDO) handling for the arm's base, shoulder, and elbow.

"OpenCAN" here is one CANopen SDO transfer per standard CAN frame.  The
Teensy CAN templates expose the SDO frame as:

    MESSAGE_TYPE   SDO command specifier (see ``OPEN_CAN.MESSAGE_TYPE``)
    OPCODE_LSB     object index, low byte
    OPCODE_MSB     object index, high byte
    EMPTY          SDO sub-index (0 for every object used here)
    DATA1..DATA4   little-endian payload

The standard objects used by the arm are the CiA 402 drive-profile entries:
controlword, modes of operation, target position, interpolated data record,
interpolation time period, target velocity, profile velocity, profile
acceleration/deceleration, max acceleration/deceleration, position,
velocity, torque, current, DC-link voltage, status, and error code.  Vendor
specific objects (for example motor temperature) can be read with
:meth:`OpenCanHandler.request_object` / :meth:`OpenCanHandler.decode_raw`.

The shoulder and elbow run Interpolated Position (IP) mode.  Target
positions are streamed through the interpolated data record (0x60C1) and the
drive interpolates between them over the time configured in 0x60C2, which
matches the arm control period.  The base drive latches a fault in IP mode,
so it is temporarily run in Profile Position (0x607A, mode 1) exactly as
feature/stable-arm-2 did; see ``MOTOR_PP_JOINTS``.

This handler is joint agnostic: every OpenCAN motor is driven through the
same path, using the calibration entry for that motor.  It knows nothing
about the wrist or gripper, which are driven directly by
:mod:`arm_hardware.arm_hardware_node` with standard Teensy CAN frames.
"""

from enum import IntEnum
import math

from helpers.arm_constants import (
    ArmJoint,
    ARM_MOTOR_PARAMS,
    JOINT_MESSAGE_IDS,
    MOTOR_FOR_MESSAGE,
    MOTOR_INTERPOLATION_TIME_EXPONENT,
    MOTOR_INTERPOLATION_TIME_VALUE,
    MOTOR_MAX_ACCEL_RAD_S2,
    MOTOR_MAX_DECEL_RAD_S2,
    MOTOR_PP_CONTROLWORD,
    MOTOR_PP_JOINTS,
    MOTOR_PP_PROFILE_MODE,
    MOTOR_PROFILE_ACCEL_RAD_S2,
    MOTOR_PROFILE_DECEL_RAD_S2,
    MOTOR_PROFILE_MODE,
)
from constants.CAN_constants import (
    CAN_MESSAGE_IDS,
    TEENSY_CAN_MESSAGES,
)
from constants.CAN_structs import Message
from constants.can_frames import build_can_frame


class _ObjectIndex(IntEnum):
    """CiA 402 object dictionary indices used by the arm drives."""

    ERROR_CODE = 0x603F
    CONTROLWORD = 0x6040
    STATUSWORD = 0x6041
    MODES_OF_OPERATION = 0x6060
    MODES_DISPLAY = 0x6061
    POSITION_ACTUAL = 0x6064
    VELOCITY_ACTUAL = 0x606C
    TARGET_TORQUE = 0x6071
    TORQUE_ACTUAL = 0x6077
    CURRENT_ACTUAL = 0x6078
    DC_LINK_VOLTAGE = 0x6079
    TARGET_POSITION = 0x607A
    TARGET_VELOCITY = 0x60FF
    INTERPOLATED_DATA_RECORD = 0x60C1
    INTERPOLATION_TIME_PERIOD = 0x60C2
    PROFILE_VELOCITY = 0x6081
    PROFILE_ACCELERATION = 0x6083
    PROFILE_DECELERATION = 0x6084
    MAX_ACCELERATION = 0x60C5
    MAX_DECELERATION = 0x60C6
    SUPPORTED_DRIVE_MODES = 0x6502

    @property
    def lsb(self) -> int:
        """Low byte of the object index (frame OPCODE_LSB)."""
        return int(self) & 0xFF

    @property
    def msb(self) -> int:
        """High byte of the object index (frame OPCODE_MSB)."""
        return (int(self) >> 8) & 0xFF


class OPEN_CAN:

    # High-level operation requested by the caller.  These select the SDO
    # command specifier and the default object index in the tables below.
    class ID(IntEnum):
        ENABLE = 0
        SET_MAX_SPEED = 1      # profile-velocity limit (0x6081)
        SET_POSITION = 2       # target position (0x607A)
        READ_POSITION = 3      # position actual value (0x6064)
        SET_VELOCITY = 4       # target velocity (0x60FF)
        READ_VELOCITY = 5      # velocity actual value (0x606C)
        READ_TORQUE = 6        # torque actual value (0x6077)
        READ_VOLTAGE = 7       # DC-link circuit voltage (0x6079)
        READ_CURRENT = 8       # current actual value (0x6078)
        READ_STATUS = 9        # statusword (0x6041)
        READ_ERROR = 10        # error code (0x603F)
        READ_MODES = 11        # modes-of-operation display (0x6061)
        SET_MODE = 12          # modes of operation (0x6060)
        SET_ACCEL = 13         # profile acceleration (0x6083)
        SET_DECEL = 14         # profile deceleration (0x6084)
        SET_MAX_ACCEL = 15     # max acceleration (0x60C5)
        SET_MAX_DECEL = 16     # max deceleration (0x60C6)
        SET_INTERPOLATED_POSITION = 17  # interpolated data record (0x60C1)
        SET_INTERPOLATION_TIME = 18     # interpolation time period (0x60C2)
        SET_CONTROLWORD = 19            # raw controlword write (0x6040)

    # CANopen SDO command specifier: byte 0 of the frame.
    #
    #   client -> drive
    #       0x2F write 1 byte     0x2B write 2 bytes
    #       0x27 write 3 bytes    0x23 write 4 bytes
    #       0x40 initiate upload (read request)
    #
    #   drive -> client
    #       0x60 write acknowledgement
    #       0x4F / 0x4B / 0x47 / 0x43 upload response, 1 / 2 / 3 / 4 bytes
    #       0x80 abort
    class MESSAGE_TYPE:
        WRITE_1 = int(0x2F)
        WRITE_2 = int(0x2B)
        WRITE_3 = int(0x27)
        WRITE_4 = int(0x23)
        READ_REQUEST = int(0x40)
        WRITE_ACK = int(0x60)
        # Expedited upload response with the payload size unspecified.  Per
        # CiA 301 the frame still carries four data bytes.
        READ_4_UNSPECIFIED = int(0x42)
        READ_1 = int(0x4F)
        READ_2 = int(0x4B)
        READ_3 = int(0x47)
        READ_4 = int(0x43)
        ABORT = int(0x80)

    # CiA 402 object dictionary indices.  OPCODE_LSB / OPCODE_MSB in the
    # frame are simply the little-endian bytes of the selected index.
    OBJECT = _ObjectIndex

    # Controlword value used to enable the drive.  0x0F is CiA 402 "Enable
    # Operation"; bit 4 (0x10) is "Enable interpolation" in IP mode, so the
    # final value is 0x1F.  Bit 5 (0x20) is Profile Position's "change set
    # immediately" bit and is reserved in IP mode, so leave it clear.  The
    # enable sequence writes 0x06 -> 0x07 -> 0x0F -> 0x1F.
    ENABLE_CONTROLWORD = 0x1F

    # Enable/interpolate controlword for joints that run Profile Position
    # instead of IP mode (see ``MOTOR_PP_JOINTS``).
    PP_CONTROLWORD = MOTOR_PP_CONTROLWORD

    # Derived byte views for the original API.  These are computed from
    # OBJECT so the legacy names cannot drift from the canonical indices.
    class OPCODE_LSB:
        ENABLE = _ObjectIndex.CONTROLWORD.lsb
        SET_MAX_SPEED = _ObjectIndex.PROFILE_VELOCITY.lsb
        SET_POSITION = _ObjectIndex.TARGET_POSITION.lsb
        READ_POSITION = _ObjectIndex.POSITION_ACTUAL.lsb

    @staticmethod
    def index_bytes(object_index: int) -> tuple[int, int]:
        """Return ``(lsb, msb)`` for a CANopen object index."""
        return int(object_index) & 0xFF, (int(object_index) >> 8) & 0xFF

    # Default object index for each high-level operation.
    COMMAND_OBJECT = {
        ID.ENABLE: OBJECT.CONTROLWORD,
        ID.SET_MAX_SPEED: OBJECT.PROFILE_VELOCITY,
        ID.SET_POSITION: OBJECT.TARGET_POSITION,
        ID.READ_POSITION: OBJECT.POSITION_ACTUAL,
        ID.SET_VELOCITY: OBJECT.TARGET_VELOCITY,
        ID.READ_VELOCITY: OBJECT.VELOCITY_ACTUAL,
        ID.READ_TORQUE: OBJECT.TORQUE_ACTUAL,
        ID.READ_VOLTAGE: OBJECT.DC_LINK_VOLTAGE,
        ID.READ_CURRENT: OBJECT.CURRENT_ACTUAL,
        ID.READ_STATUS: OBJECT.STATUSWORD,
        ID.READ_ERROR: OBJECT.ERROR_CODE,
        ID.READ_MODES: OBJECT.MODES_DISPLAY,
        ID.SET_MODE: OBJECT.MODES_OF_OPERATION,
        ID.SET_ACCEL: OBJECT.PROFILE_ACCELERATION,
        ID.SET_DECEL: OBJECT.PROFILE_DECELERATION,
        ID.SET_MAX_ACCEL: OBJECT.MAX_ACCELERATION,
        ID.SET_MAX_DECEL: OBJECT.MAX_DECELERATION,
        ID.SET_INTERPOLATED_POSITION: OBJECT.INTERPOLATED_DATA_RECORD,
        ID.SET_INTERPOLATION_TIME: OBJECT.INTERPOLATION_TIME_PERIOD,
        ID.SET_CONTROLWORD: OBJECT.CONTROLWORD,
    }

    # SDO command specifier for each high-level operation.
    COMMAND_SDO = {
        ID.ENABLE: MESSAGE_TYPE.WRITE_2,
        ID.SET_MAX_SPEED: MESSAGE_TYPE.WRITE_4,
        ID.SET_POSITION: MESSAGE_TYPE.WRITE_4,
        ID.SET_VELOCITY: MESSAGE_TYPE.WRITE_4,
        ID.READ_POSITION: MESSAGE_TYPE.READ_REQUEST,
        ID.READ_VELOCITY: MESSAGE_TYPE.READ_REQUEST,
        ID.READ_TORQUE: MESSAGE_TYPE.READ_REQUEST,
        ID.READ_VOLTAGE: MESSAGE_TYPE.READ_REQUEST,
        ID.READ_CURRENT: MESSAGE_TYPE.READ_REQUEST,
        ID.READ_STATUS: MESSAGE_TYPE.READ_REQUEST,
        ID.READ_ERROR: MESSAGE_TYPE.READ_REQUEST,
        ID.READ_MODES: MESSAGE_TYPE.READ_REQUEST,
        ID.SET_MODE: MESSAGE_TYPE.WRITE_1,
        ID.SET_ACCEL: MESSAGE_TYPE.WRITE_4,
        ID.SET_DECEL: MESSAGE_TYPE.WRITE_4,
        ID.SET_MAX_ACCEL: MESSAGE_TYPE.WRITE_4,
        ID.SET_MAX_DECEL: MESSAGE_TYPE.WRITE_4,
        ID.SET_INTERPOLATED_POSITION: MESSAGE_TYPE.WRITE_4,
        ID.SET_INTERPOLATION_TIME: MESSAGE_TYPE.WRITE_1,
        ID.SET_CONTROLWORD: MESSAGE_TYPE.WRITE_2,
    }

    # Number of payload bytes written for each write operation.
    PAYLOAD_SIZE = {
        ID.ENABLE: 2,
        ID.SET_MAX_SPEED: 4,
        ID.SET_POSITION: 4,
        ID.SET_VELOCITY: 4,
        ID.SET_MODE: 1,
        ID.SET_ACCEL: 4,
        ID.SET_DECEL: 4,
        ID.SET_MAX_ACCEL: 4,
        ID.SET_MAX_DECEL: 4,
        ID.SET_INTERPOLATED_POSITION: 4,
        ID.SET_INTERPOLATION_TIME: 1,
        ID.SET_CONTROLWORD: 2,
    }

    READ_COMMANDS = frozenset({
        ID.READ_POSITION,
        ID.READ_VELOCITY,
        ID.READ_TORQUE,
        ID.READ_VOLTAGE,
        ID.READ_CURRENT,
        ID.READ_STATUS,
        ID.READ_ERROR,
        ID.READ_MODES,
    })

    # Reads whose payload is an unsigned field (statusword, error, voltage,
    # mode).  Everything else (position, velocity, torque, current) is signed.
    UNSIGNED_READS = frozenset({
        ID.READ_VOLTAGE,
        ID.READ_STATUS,
        ID.READ_ERROR,
        ID.READ_MODES,
    })


class OpenCanHandler:
    """Send and decode OpenCAN SDO frames for any OpenCAN motor."""

    def __init__(self, node):
        """Attach the handler to the ROS node that owns its topics."""
        self._node = node
        # Joints whose drive runs Profile Position instead of IP mode.
        self._pp_joints = frozenset(MOTOR_PP_JOINTS)

    def is_pp(self, motor_idx: ArmJoint) -> bool:
        """Return True when this joint's drive runs Profile Position."""
        return motor_idx in self._pp_joints

    def expected_mode(self, motor_idx: ArmJoint) -> int:
        """Return the 0x6060 mode this joint is configured for."""
        if self.is_pp(motor_idx):
            return MOTOR_PP_PROFILE_MODE
        return MOTOR_PROFILE_MODE

    def enable_controlword(self, motor_idx: ArmJoint) -> int:
        """Return the controlword that enables this joint in its mode."""
        if self.is_pp(motor_idx):
            return OPEN_CAN.PP_CONTROLWORD
        return OPEN_CAN.ENABLE_CONTROLWORD

    # ------------------------------------------------------------------
    # Internal: SDO frame packing
    # ------------------------------------------------------------------

    def _send_command(
        self,
        message_id: CAN_MESSAGE_IDS,
        value: int,
        message_type: OPEN_CAN.ID,
        object_index: int | None = None,
        subindex: int = 0,
    ) -> bool:
        """Pack and send one OpenCAN SDO frame.

        Args:
            message_id: Teensy CAN template for this motor.
            value: Payload for a write, or 0 for a read.
            message_type: High-level operation from ``OPEN_CAN.ID``.
            object_index: Optional CiA 402 / vendor object override.  When
                omitted the default for *message_type* is used.
            subindex: SDO sub-index (0 for the single-value objects used
                here; vendor multi-entry objects may need another value).
        """
        template = TEENSY_CAN_MESSAGES.get(message_id)
        if template is None:
            self._node.get_logger().error(f"Unknown CAN message {message_id}")
            return False

        try:
            sdo = OPEN_CAN.COMMAND_SDO[message_type]
            index = (OPEN_CAN.COMMAND_OBJECT[message_type]
                     if object_index is None else object_index)
        except KeyError:
            self._node.get_logger().error(
                f"Unknown OpenCAN operation {message_type}")
            return False

        if message_type in OPEN_CAN.READ_COMMANDS:
            # Upload request: the payload is ignored by the drive.
            payload = [0, 0, 0, 0]
        else:
            payload_size = OPEN_CAN.PAYLOAD_SIZE[message_type]
            if message_type == OPEN_CAN.ID.ENABLE:
                # Controlword: ENABLE_CONTROLWORD enables operation, 0
                # disables the drive.  The enable level is re-sent each tick;
                # a faulted drive must be fault-reset separately.
                value = OPEN_CAN.ENABLE_CONTROLWORD if value else 0
            value = int(value)
            payload = [
                (value >> (8 * byte)) & 0xFF
                for byte in range(payload_size)
            ]
            payload.extend([0] * (4 - payload_size))

        opcode_lsb, opcode_msb = OPEN_CAN.index_bytes(index)

        try:
            frame = build_can_frame(template, {
                "MESSAGE_TYPE": sdo,
                "OPCODE_LSB": opcode_lsb,
                "OPCODE_MSB": opcode_msb,
                "EMPTY": int(subindex) & 0xFF,
                "DATA1": payload[0],
                "DATA2": payload[1],
                "DATA3": payload[2],
                "DATA4": payload[3],
            })
        except KeyError as error:
            self._node.get_logger().error(
                f"{template.name} is missing signal {error}")
            return False

        return self._node.publish_can(frame)

    # ------------------------------------------------------------------
    # Public API: motor commands
    # ------------------------------------------------------------------

    def _get_message_id(
        self, motor_idx: ArmJoint
    ) -> CAN_MESSAGE_IDS | None:
        """Return the OpenCAN template ID, or log and return None."""
        message_id = JOINT_MESSAGE_IDS.get(motor_idx)
        if message_id is None:
            self._node.get_logger().error(
                f"{motor_idx} is not an OpenCAN motor")
        return message_id

    def _send_position_target(
        self, motor_idx: ArmJoint, angle: float,
        message_type: OPEN_CAN.ID, subindex: int = 0,
        enforce_limits: bool = True,
    ) -> None:
        """Validate and write a position target to one CiA 402 object.

        Rejects non-finite angles and, for normal motion targets, any tick
        outside the motor's calibrated tick window.  The window is the same
        envelope the hardware node applies via ``hardware_angle_limits``;
        using ticks here keeps multi-turn and past-180-degree positions
        consistent instead of imposing an unrelated +/-360-degree bound.
        Measured-pose guards and holds pass ``enforce_limits=False`` because
        they must reproduce whatever position the drive actually reported.
        """
        if not math.isfinite(angle):
            self._node.get_logger().error(
                f"Refusing non-finite target angle for {motor_idx}")
            return
        ticks = self._radians_to_ticks(motor_idx, angle)
        if enforce_limits:
            params = ARM_MOTOR_PARAMS[motor_idx]
            lower, upper = sorted(
                (params.tick_lower_limit, params.tick_upper_limit))
            if ticks < lower or ticks > upper:
                self._node.get_logger().error(
                    f"Refusing target {math.degrees(angle):.1f} deg "
                    f"({ticks} ticks) for {motor_idx}: outside the "
                    f"calibrated window [{lower:.0f}, {upper:.0f}] ticks")
                return
        message_id = self._get_message_id(motor_idx)
        if message_id is None:
            return
        self._send_command(
            message_id,
            ticks,
            message_type,
            subindex=subindex,
        )

    def send_angle(self, motor_idx: ArmJoint, angle: float) -> None:
        """Write a motion target in the object this joint's mode consumes.

        IP joints stream 0x60C1 subindex 1 at the control rate.  Profile
        Position joints (``MOTOR_PP_JOINTS``) write 0x607A on each new
        target; that is the feature/stable-arm-2 path kept for the base
        drive.  There is still no silent fallback between the two: the mode
        the drive reports decides which object is written.
        """
        if self.is_pp(motor_idx):
            self._send_position_target(
                motor_idx, angle, OPEN_CAN.ID.SET_POSITION)
            return
        self._send_position_target(
            motor_idx, angle, OPEN_CAN.ID.SET_INTERPOLATED_POSITION,
            subindex=1)

    def set_target_position(self, motor_idx: ArmJoint, angle: float) -> None:
        """Write the measured pose to 0x607A as a wrong-mode guard.

        IP mode ignores 0x607A.  If a drive ignored the mode change, reset to
        Profile Position, or reports a stale mode, controlword bit 4 there is
        a new set-point.  Leaving 0x607A at its power-on zero would then
        command a move to tick 0.  This writes the measured pose there so
        that set-point is a zero-delta hold.

        This is not a motion fallback: normal targets still stream through
        0x60C1.
        """
        self._send_position_target(
            motor_idx, angle, OPEN_CAN.ID.SET_POSITION,
            enforce_limits=False)

    def _send_position_ticks(
        self, motor_idx: ArmJoint, ticks: int,
        message_type: OPEN_CAN.ID, subindex: int = 0,
    ) -> None:
        """Write a raw tick value to one CiA 402 position object."""
        message_id = self._get_message_id(motor_idx)
        if message_id is None:
            return
        self._send_command(
            message_id, int(ticks), message_type, subindex=subindex)

    def hold_ticks(self, motor_idx: ArmJoint, ticks: int) -> None:
        """Write the raw measured tick as a hold target.

        IP joints get 0x60C1:01; Profile Position joints get 0x607A, because
        0x60C1 must never be written to a drive that is not in IP mode.

        Holds use the value read from 0x6064 directly, with no radian
        round-trip and no single-turn clamp, so an encoder that powers on
        outside +/-180 degrees or reports multi-turn ticks still holds at
        the exact position it reported.
        """
        if self.is_pp(motor_idx):
            self.set_target_position_ticks(motor_idx, ticks)
            return
        self._send_position_ticks(
            motor_idx, ticks, OPEN_CAN.ID.SET_INTERPOLATED_POSITION,
            subindex=1)

    def set_target_position_ticks(
        self, motor_idx: ArmJoint, ticks: int
    ) -> None:
        """Write the raw measured tick to 0x607A as the PP guard."""
        self._send_position_ticks(
            motor_idx, ticks, OPEN_CAN.ID.SET_POSITION)

    def hold_position(self, motor_idx: ArmJoint, angle: float) -> None:
        """Write a measured angle back as the target to hold the pose.

        This is the arm-side E-stop/disable hold.  It writes the target
        position directly instead of going through the safety limits node,
        because a hold must still reach the drive when the node has stopped
        accepting new motion targets.  The measured angle may be outside the
        normal target window, so the calibrated tick check is skipped.
        """
        if self.is_pp(motor_idx):
            self._send_position_target(
                motor_idx, angle, OPEN_CAN.ID.SET_POSITION,
                enforce_limits=False)
            return
        self._send_position_target(
            motor_idx, angle, OPEN_CAN.ID.SET_INTERPOLATED_POSITION,
            subindex=1, enforce_limits=False)

    def set_profile_velocity(
        self, motor_idx: ArmJoint, velocity: int
    ) -> None:
        """Write the profile-velocity limit in object 0x6081.

        This is the velocity the drive uses while following a target
        position.  It is not a velocity setpoint; use :meth:`set_velocity`
        when the drive is in a velocity mode.
        """
        message_id = self._get_message_id(motor_idx)
        if message_id is None:
            return
        self._send_command(
            message_id,
            int(velocity),
            OPEN_CAN.ID.SET_MAX_SPEED,
        )

    def set_velocity(self, motor_idx: ArmJoint, velocity: int) -> None:
        """Write a target velocity in object 0x60FF.

        The value is in the drive's configured velocity units.  This only
        takes effect after object 0x6060 (modes of operation) selects a
        velocity mode.
        """
        message_id = self._get_message_id(motor_idx)
        if message_id is None:
            return
        self._send_command(
            message_id,
            int(velocity),
            OPEN_CAN.ID.SET_VELOCITY,
        )

    def set_mode(self, motor_idx: ArmJoint, mode: int) -> None:
        """Write the modes-of-operation value in object 0x6060.

        The IP joints use mode 7 (Interpolated Position): the host streams
        targets through the interpolated data record and the drive
        interpolates between them over the 0x60C2 time period.  The joints in
        ``MOTOR_PP_JOINTS`` use mode 1 (Profile Position) and are never sent
        mode 7.
        """
        message_id = self._get_message_id(motor_idx)
        if message_id is None:
            return
        self._send_command(message_id, int(mode), OPEN_CAN.ID.SET_MODE)

    def set_interpolation_time(
            self, motor_idx: ArmJoint, value: int, exponent: int) -> None:
        """Write the 0x60C2 interpolation period as value * 10**exponent.

        The period must match the target-stream cadence so the drive has
        the next setpoint before it finishes the current interpolation.
        Both subindices are written because the drive only updates the
        period once the value and exponent agree.
        """
        if self.is_pp(motor_idx):
            # 0x60C2 is an IP-only object.  A Profile Position drive must
            # never be sent it, not even a no-op write.
            self._node.get_logger().error(
                f"Refusing interpolation period for {motor_idx.name}: it "
                f"runs Profile Position")
            return
        message_id = self._get_message_id(motor_idx)
        if message_id is None:
            return
        self._send_command(
            message_id, int(value), OPEN_CAN.ID.SET_INTERPOLATION_TIME,
            subindex=1)
        self._send_command(
            message_id, int(exponent), OPEN_CAN.ID.SET_INTERPOLATION_TIME,
            subindex=2)

    def set_profile_acceleration(
            self, motor_idx: ArmJoint, ticks_per_s2: int) -> None:
        """Write the profile-acceleration limit in object 0x6083.

        ``ticks_per_s2`` is encoder pulses per second squared; the caller
        converts from a joint-space value with the motor's ticks_per_rad.
        """
        message_id = self._get_message_id(motor_idx)
        if message_id is None:
            return
        self._send_command(
            message_id, int(ticks_per_s2), OPEN_CAN.ID.SET_ACCEL)

    def set_profile_deceleration(
            self, motor_idx: ArmJoint, ticks_per_s2: int) -> None:
        """Write the profile-deceleration limit in object 0x6084.

        ``ticks_per_s2`` is encoder pulses per second squared; the caller
        converts from a joint-space value with the motor's ticks_per_rad.
        """
        message_id = self._get_message_id(motor_idx)
        if message_id is None:
            return
        self._send_command(
            message_id, int(ticks_per_s2), OPEN_CAN.ID.SET_DECEL)

    def set_max_acceleration(
            self, motor_idx: ArmJoint, ticks_per_s2: int) -> None:
        """Write the max-acceleration ceiling in object 0x60C5.

        The hard ceiling overrides the profile value in every mode.  Drives
        that do not implement 0x60C5 answer with an SDO abort, which is
        logged and otherwise harmless.
        """
        message_id = self._get_message_id(motor_idx)
        if message_id is None:
            return
        self._send_command(
            message_id, int(ticks_per_s2), OPEN_CAN.ID.SET_MAX_ACCEL)

    def set_max_deceleration(
            self, motor_idx: ArmJoint, ticks_per_s2: int) -> None:
        """Write the max-deceleration ceiling in object 0x60C6.

        The hard ceiling overrides the profile value in every mode.  Drives
        that do not implement 0x60C6 answer with an SDO abort, which is
        logged and otherwise harmless.
        """
        message_id = self._get_message_id(motor_idx)
        if message_id is None:
            return
        self._send_command(
            message_id, int(ticks_per_s2), OPEN_CAN.ID.SET_MAX_DECEL)

    def apply_ip_mode(self, motor_idx: ArmJoint) -> None:
        """Write IP mode and the interpolation period to one drive.

        Convenience helper; the hardware node's paced enable sequence calls
        :meth:`set_mode` and :meth:`set_interpolation_time` itself so each
        SDO gets its own cycle.  A Profile Position joint is refused: it must
        never be sent mode 7 or a 0x60C2 period.
        """
        if self.is_pp(motor_idx):
            self._node.get_logger().error(
                f"Refusing IP configuration for {motor_idx.name}: it runs "
                f"Profile Position")
            return
        self.set_mode(motor_idx, MOTOR_PROFILE_MODE)
        self.set_interpolation_time(
            motor_idx,
            MOTOR_INTERPOLATION_TIME_VALUE,
            MOTOR_INTERPOLATION_TIME_EXPONENT,
        )

    def configure_pp_profile(self, motor_idx: ArmJoint) -> None:
        """Configure one Profile Position drive like feature/stable-arm-2.

        Writes the mode plus the velocity and acceleration limits the drive's
        own trajectory generator needs, because IP mode no longer writes
        them.  Without them a Profile Position joint would move at whatever
        ramp the drive happens to have stored.
        """
        ticks = abs(ARM_MOTOR_PARAMS[motor_idx].ticks_per_rad)
        self.set_mode(motor_idx, MOTOR_PP_PROFILE_MODE)
        self.set_profile_velocity(
            motor_idx, ARM_MOTOR_PARAMS[motor_idx].max_speed)
        self.set_profile_acceleration(
            motor_idx, int(MOTOR_PROFILE_ACCEL_RAD_S2 * ticks))
        self.set_profile_deceleration(
            motor_idx, int(MOTOR_PROFILE_DECEL_RAD_S2 * ticks))
        self.set_max_acceleration(
            motor_idx, int(MOTOR_MAX_ACCEL_RAD_S2 * ticks))
        self.set_max_deceleration(
            motor_idx, int(MOTOR_MAX_DECEL_RAD_S2 * ticks))

    def configure_profiles(self) -> None:
        """Configure every OpenCAN motor in the mode assigned to it.

        This is a convenience helper for tests and one-shot configuration.
        The hardware node's enable path paces the same writes across control
        cycles so each drive confirms its mode before the enable controlword
        is asserted.

        IP joints get mode 7 and the interpolation period; the joints in
        ``MOTOR_PP_JOINTS`` get mode 1 and their profile limits.  The IP
        profile/max acceleration objects are deliberately not written: IP
        mode uses the interpolation period as its trajectory ramp.
        """
        for motor_idx in JOINT_MESSAGE_IDS:
            if self.is_pp(motor_idx):
                self.configure_pp_profile(motor_idx)
            else:
                self.apply_ip_mode(motor_idx)

    def _set_enabled(
        self, enabled: bool, motor_idx: ArmJoint | None = None
    ) -> None:
        """Write the enable controlword to one motor or all of them."""
        joints = (
            (motor_idx,) if motor_idx is not None
            else tuple(JOINT_MESSAGE_IDS))
        for joint in joints:
            message_id = self._get_message_id(joint)
            if message_id is None:
                continue
            value = self.enable_controlword(joint) if enabled else 0
            self._send_command(
                message_id, value, OPEN_CAN.ID.SET_CONTROLWORD)

    def set_enabled(self, enabled: bool) -> None:
        """Enable or disable every OpenCAN motor.

        Enabling writes each joint's mode-specific enable controlword (0x1F
        for IP, 0x2F for Profile Position); disabling writes a zero
        controlword.  The hardware node re-sends the enable level while it
        is holding an E-stop or disable pose, so a frame dropped during the
        stop cannot leave the motor latched off or let the arm sag.

        This does not run the full CiA 402 shutdown/switch-on sequence; a
        drive that is faulted must be fault-reset separately.
        """
        self._set_enabled(enabled)

    def set_enabled_for(self, motor_idx: ArmJoint, enabled: bool) -> None:
        """Enable or disable one OpenCAN motor."""
        self._set_enabled(enabled, motor_idx)

    def set_controlword(
        self, value: int, motor_idx: ArmJoint | None = None
    ) -> None:
        """Write a raw CiA 402 controlword value to one motor or all.

        Used by the hold path for 0x0F (operation enabled, interpolation
        disabled) before IP mode is configured.  The normal hold/enable path
        uses :meth:`set_enabled`, which writes 0x1F.
        """
        if motor_idx is not None:
            message_id = self._get_message_id(motor_idx)
            if message_id is None:
                return
            self._send_command(
                message_id, int(value), OPEN_CAN.ID.SET_CONTROLWORD)
            return
        for message_id in JOINT_MESSAGE_IDS.values():
            self._send_command(
                message_id, int(value), OPEN_CAN.ID.SET_CONTROLWORD)

    def set_controlword_for(self, motor_idx: ArmJoint, value: int) -> None:
        """Write a raw CiA 402 controlword value to one OpenCAN motor."""
        self.set_controlword(value, motor_idx)

    # ------------------------------------------------------------------
    # Public API: read requests
    # ------------------------------------------------------------------

    def request(self, motor_idx: ArmJoint,
                signal: OPEN_CAN.ID) -> bool:
        """Request one read signal from one OpenCAN motor.

        ``signal`` must be one of the ``OPEN_CAN.ID.READ_*`` values; the
        matching object index and signedness come from ``OPEN_CAN`` and the
        matching decoder is :meth:`decode`.
        """
        if signal not in OPEN_CAN.READ_COMMANDS:
            self._node.get_logger().error(
                f"OpenCAN signal {signal!r} is not a read request")
            return False
        message_id = self._get_message_id(motor_idx)
        if message_id is None:
            return False
        return self._send_command(message_id, 0, signal)

    def request_all(self, signal: OPEN_CAN.ID) -> None:
        """Request one read signal from every OpenCAN motor."""
        for motor_idx in JOINT_MESSAGE_IDS:
            self.request(motor_idx, signal)

    def _request_signal(
        self, signal: OPEN_CAN.ID,
        motor_idx: ArmJoint | None = None,
    ) -> None:
        """Request one signal from one motor, or from all when omitted."""
        if motor_idx is None:
            self.request_all(signal)
        else:
            self.request(motor_idx, signal)

    def request_positions(
        self, motor_idx: ArmJoint | None = None
    ) -> None:
        """Request position actual value (0x6064).

        Requests every OpenCAN motor when *motor_idx* is omitted.
        """
        self._request_signal(OPEN_CAN.ID.READ_POSITION, motor_idx)

    def request_velocity(
        self, motor_idx: ArmJoint | None = None
    ) -> None:
        """Request velocity actual value (0x606C).

        Requests every OpenCAN motor when *motor_idx* is omitted.
        """
        self._request_signal(OPEN_CAN.ID.READ_VELOCITY, motor_idx)

    def request_torque(
        self, motor_idx: ArmJoint | None = None
    ) -> None:
        """Request torque actual value (0x6077).

        Requests every OpenCAN motor when *motor_idx* is omitted.
        """
        self._request_signal(OPEN_CAN.ID.READ_TORQUE, motor_idx)

    def request_voltage(
        self, motor_idx: ArmJoint | None = None
    ) -> None:
        """Request DC-link voltage (0x6079).

        Requests every OpenCAN motor when *motor_idx* is omitted.
        """
        self._request_signal(OPEN_CAN.ID.READ_VOLTAGE, motor_idx)

    def request_current(
        self, motor_idx: ArmJoint | None = None
    ) -> None:
        """Request current actual value (0x6078).

        Requests every OpenCAN motor when *motor_idx* is omitted.
        """
        self._request_signal(OPEN_CAN.ID.READ_CURRENT, motor_idx)

    def request_status(
        self, motor_idx: ArmJoint | None = None
    ) -> None:
        """Request the statusword (0x6041).

        Requests every OpenCAN motor when *motor_idx* is omitted.
        """
        self._request_signal(OPEN_CAN.ID.READ_STATUS, motor_idx)

    def request_error(
        self, motor_idx: ArmJoint | None = None
    ) -> None:
        """Request the error code (0x603F).

        Requests every OpenCAN motor when *motor_idx* is omitted.
        """
        self._request_signal(OPEN_CAN.ID.READ_ERROR, motor_idx)

    def request_health(self) -> None:
        """Request statusword and error code from every OpenCAN motor.

        This is the periodic fault poll.  A drive that trips a following
        error or another fault stops following its target stream; the
        statusword is the only place that is visible.
        """
        for motor_idx in JOINT_MESSAGE_IDS:
            self.request_status(motor_idx)
            self.request_error(motor_idx)

    def request_interpolation_time(self) -> None:
        """Request both 0x60C2 subindices from every IP motor."""
        for motor_idx in JOINT_MESSAGE_IDS:
            if self.is_pp(motor_idx):
                continue
            self.request_object(
                motor_idx, _ObjectIndex.INTERPOLATION_TIME_PERIOD,
                subindex=1)
            self.request_object(
                motor_idx, _ObjectIndex.INTERPOLATION_TIME_PERIOD,
                subindex=2)

    def request_modes(
        self, motor_idx: ArmJoint | None = None
    ) -> None:
        """Request the modes-of-operation display (0x6061).

        Requests every OpenCAN motor when *motor_idx* is omitted.
        """
        self._request_signal(OPEN_CAN.ID.READ_MODES, motor_idx)

    def request_profile_diagnostics(self) -> None:
        """Request the mode and supported-mode read-back after enabling.

        Requesting these once per enable edge gives the hardware node a
        read-back that shows whether the drive accepted IP mode and
        advertises it in 0x6502.  The 0x60C2 period was already confirmed by
        the enable sequence, so it is not re-read here; that keeps the
        one-shot diagnostic burst small.
        """
        for motor_idx in JOINT_MESSAGE_IDS:
            self.request_modes(motor_idx)
            self.request_object(
                motor_idx, _ObjectIndex.SUPPORTED_DRIVE_MODES)

    def request_object(
        self, motor_idx: ArmJoint, object_index: int, subindex: int = 0
    ) -> bool:
        """Read an arbitrary object, including vendor-specific entries.

        Use this for values that are not part of the standard CiA 402 set,
        such as drive temperature.
        """
        message_id = self._get_message_id(motor_idx)
        if message_id is None:
            return False
        return self._send_command(
            message_id,
            0,
            OPEN_CAN.ID.READ_POSITION,
            object_index=object_index,
            subindex=subindex,
        )

    # ------------------------------------------------------------------
    # Public API: decoding
    # ------------------------------------------------------------------

    def handles(self, motor_idx: ArmJoint) -> bool:
        """Return True if *motor_idx* is driven over OpenCAN."""
        return motor_idx in JOINT_MESSAGE_IDS

    def resolve_message(
        self, message_id: int
    ) -> tuple[ArmJoint, "OpenCanHandler"] | None:
        """Return the motor and handler for a feedback message, if any."""
        motor_idx = MOTOR_FOR_MESSAGE.get(message_id)
        if motor_idx is None:
            return None
        return motor_idx, self

    def decode(self, signal: OPEN_CAN.ID,
               can_message: Message) -> int | None:
        """Decode one read signal from an SDO upload response.

        This is the counterpart to :meth:`request` / :meth:`request_all`:
        the same ``OPEN_CAN.ID.READ_*`` value selects the object index and
        signedness.
        """
        object_index = OPEN_CAN.COMMAND_OBJECT.get(signal)
        if signal not in OPEN_CAN.READ_COMMANDS or object_index is None:
            return None
        return self._decode_sdo_value(
            can_message,
            object_index,
            signed=signal not in OPEN_CAN.UNSIGNED_READS,
            subindex=0,
        )

    def decode_angle(
        self, motor_idx: ArmJoint, can_message: Message
    ) -> float | None:
        """Return the measured angle [rad] from a READ response, else None."""
        ticks = self.decode(OPEN_CAN.ID.READ_POSITION, can_message)
        if ticks is None:
            return None
        return self._ticks_to_radians(motor_idx, ticks)

    def decode_position(
        self, motor_idx: ArmJoint, can_message: Message
    ) -> tuple[int, float] | None:
        """Return ``(ticks, radians)`` from a 0x6064 response, else None."""
        ticks = self.decode(OPEN_CAN.ID.READ_POSITION, can_message)
        if ticks is None:
            return None
        return ticks, self._ticks_to_radians(motor_idx, ticks)

    def decode_velocity(
        self, motor_idx: ArmJoint, can_message: Message
    ) -> float | None:
        """Return the measured joint velocity [rad/s] from a READ response.

        The 0x606C velocity actual value is in the drive's position units
        per second, which this module treats as encoder ticks per second
        (the same units as 0x6064 and the acceleration objects).  Dividing
        by the motor's ``ticks_per_rad`` converts it to joint-space rad/s
        for ``/ARM/JOINT/CURRENT_VELOCITY_*``, matching the simulated arm.
        The sign follows ``ticks_per_rad``, so it matches ``decode_angle``.
        """
        ticks = self.decode(OPEN_CAN.ID.READ_VELOCITY, can_message)
        if ticks is None:
            return None
        return ticks / ARM_MOTOR_PARAMS[motor_idx].ticks_per_rad

    def decode_torque(self, can_message: Message) -> int | None:
        """Return torque actual value (0x6077).

        The result is in thousandths of the motor's rated torque
        (1000 = rated torque), per CiA 402.
        """
        return self.decode(OPEN_CAN.ID.READ_TORQUE, can_message)

    def decode_current(self, can_message: Message) -> int | None:
        """Return current actual value (0x6078).

        The result is in thousandths of the motor's rated current
        (1000 = rated current), per CiA 402.
        """
        return self.decode(OPEN_CAN.ID.READ_CURRENT, can_message)

    def decode_voltage_mv(self, can_message: Message) -> int | None:
        """Return DC-link circuit voltage (0x6079) in millivolts."""
        return self.decode(OPEN_CAN.ID.READ_VOLTAGE, can_message)

    def decode_statusword(self, can_message: Message) -> int | None:
        """Return the CiA 402 statusword (0x6041)."""
        return self.decode(OPEN_CAN.ID.READ_STATUS, can_message)

    def decode_error_code(self, can_message: Message) -> int | None:
        """Return the CiA 402 error code (0x603F)."""
        return self.decode(OPEN_CAN.ID.READ_ERROR, can_message)

    def decode_modes(self, can_message: Message) -> int | None:
        """Return the modes-of-operation display (0x6061)."""
        return self.decode(OPEN_CAN.ID.READ_MODES, can_message)

    def decode_supported_modes(
        self, can_message: Message
    ) -> int | None:
        """Return the supported-drive-modes bitmask (0x6502)."""
        return self.decode_raw(
            can_message, _ObjectIndex.SUPPORTED_DRIVE_MODES, signed=False)

    def decode_interpolation_time(
        self, can_message: Message
    ) -> tuple[int, int] | None:
        """Return ``(subindex, value)`` from a 0x60C2 upload response."""
        try:
            subindex = int(can_message.signals["EMPTY"].value)
        except KeyError:
            return None
        value = self.decode_raw(
            can_message, _ObjectIndex.INTERPOLATION_TIME_PERIOD,
            signed=True, subindex=subindex)
        if value is None:
            return None
        return subindex, value

    @staticmethod
    def describe_supported_modes(mask: int) -> str:
        """Return a comma-separated list of the CiA 402 modes in *mask*."""
        names = {
            0: "PP", 1: "VL", 2: "PV", 3: "TQ", 5: "HM",
            6: "IP", 7: "CSP", 8: "CSV", 9: "CST",
        }
        enabled = [name for bit, name in names.items() if mask & (1 << bit)]
        return ", ".join(enabled) if enabled else "none"

    def decode_abort(
        self, can_message: Message
    ) -> tuple[int, int, int] | None:
        """Return ``(object_index, subindex, abort_code)`` for an SDO abort."""
        try:
            message_type = can_message.signals["MESSAGE_TYPE"].value
            if message_type != OPEN_CAN.MESSAGE_TYPE.ABORT:
                return None
            index = (
                can_message.signals["OPCODE_LSB"].value
                | (can_message.signals["OPCODE_MSB"].value << 8))
            subindex = can_message.signals["EMPTY"].value
            data = [
                can_message.signals[f"DATA{i}"].value for i in range(1, 5)
            ]
        except KeyError:
            return None
        abort_code = sum(
            (data[byte] & 0xFF) << (8 * byte) for byte in range(4))
        return index, int(subindex), abort_code

    def decode_raw(
        self, can_message: Message, object_index: int,
        signed: bool = True, subindex: int | None = None,
    ) -> int | None:
        """Decode any SDO upload response, including vendor objects.

        Args:
            can_message: SDO upload response.
            object_index: Expected object index.
            signed: Whether the payload is a signed integer.
            subindex: Optional expected sub-index; None accepts any.
        """
        return self._decode_sdo_value(
            can_message, object_index, signed=signed, subindex=subindex)

    def _decode_sdo_value(
        self, can_message: Message, object_index: int | None = None,
        signed: bool = True, subindex: int | None = None,
    ) -> int | None:
        """Return the integer payload of an SDO upload response.

        The response command specifier gives the payload width:
        0x4F = 1 byte, 0x4B = 2 bytes, 0x47 = 3 bytes, 0x43 = 4 bytes, and
        0x42 = 4 bytes with the size unspecified.  ``object_index`` and
        ``subindex`` filter unrelated responses; pass None to accept any.
        """
        try:
            message_type = can_message.signals["MESSAGE_TYPE"].value
            opcode_lsb = can_message.signals["OPCODE_LSB"].value
            opcode_msb = can_message.signals["OPCODE_MSB"].value
            message_subindex = can_message.signals["EMPTY"].value
            data = [
                can_message.signals[f"DATA{index}"].value
                for index in range(1, 5)
            ]
        except KeyError:
            return None

        index = opcode_lsb | (opcode_msb << 8)
        if message_type == OPEN_CAN.MESSAGE_TYPE.ABORT:
            if object_index is not None and index != int(object_index):
                return None
            abort_code = sum(
                (data[byte] & 0xFF) << (8 * byte) for byte in range(4))
            self._node.get_logger().warning(
                f"SDO abort 0x{abort_code:08X} for object "
                f"0x{index:04X}")
            return None

        sizes = {
            OPEN_CAN.MESSAGE_TYPE.READ_1: 1,
            OPEN_CAN.MESSAGE_TYPE.READ_2: 2,
            OPEN_CAN.MESSAGE_TYPE.READ_3: 3,
            OPEN_CAN.MESSAGE_TYPE.READ_4: 4,
            OPEN_CAN.MESSAGE_TYPE.READ_4_UNSPECIFIED: 4,
        }
        size = sizes.get(message_type)
        if size is None:
            return None

        if object_index is not None and index != int(object_index):
            return None
        if (subindex is not None
                and message_subindex != int(subindex)):
            return None

        value = sum(
            (data[byte] & 0xFF) << (8 * byte) for byte in range(size))
        if signed:
            sign_bit = 1 << (8 * size - 1)
            if value & sign_bit:
                value -= 1 << (8 * size)
        return value

    @staticmethod
    def _radians_to_ticks(motor_idx: ArmJoint, radians: float) -> int:
        """Convert a joint angle [rad] to motor ticks for *motor_idx*."""
        if not math.isfinite(radians):
            raise ValueError("joint angle must be finite")
        params = ARM_MOTOR_PARAMS[motor_idx]
        return (int(radians * params.ticks_per_rad)
                + int(params.tick_offset))

    @staticmethod
    def _ticks_to_radians(motor_idx: ArmJoint, ticks: float) -> float:
        """Convert motor ticks for *motor_idx* to a joint angle [rad]."""
        params = ARM_MOTOR_PARAMS[motor_idx]
        return (ticks - params.tick_offset) / params.ticks_per_rad
