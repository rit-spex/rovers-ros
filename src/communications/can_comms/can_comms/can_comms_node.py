import shutil
import subprocess
import time
from collections import Counter, deque
from pathlib import Path

import can
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from custom_interfaces.msg import Can

from constants.CAN_constants import (
    TEENSY_CAN_MESSAGES,
    CAN_MESSAGE_IDS,
    SAFE_STOP_MESSAGE_IDS,
    ARM_DRIVE_MESSAGE_IDS,
    TEENSY_ESTOP_TOPIC,
)
from constants.can_encoding import TeensyCommunication
from constants.status_codes import (
    can_error_classes,
    can_error_hint,
    can_error_is_fatal,
    describe_can_error,
    is_ignored_can_error,
)

import rclpy.publisher
import rclpy.subscription
from std_msgs.msg import Bool, String

INTERFACE = "socketcan"
CHANNEL = "can0"
BIT_RATE = 1000000  # 1 Mbps
# Only fatal classes (bus-off, controller) count toward a reset.  Protocol,
# bus, ack, and transceiver errors are logged and aggregated but do not
# bounce can0: restart-ms already recovers bus-off, and a reset while the bus
# is live tends to create more errors.
FATAL_ERROR_THRESHOLD = 5
ERROR_WINDOW_SEC = 5.0
RESET_BACKOFF_INITIAL_SEC = 2.0
RESET_BACKOFF_MAX_SEC = 30.0
ERROR_LOG_REPEAT_SEC = 0.5
CAN_ERROR_TOPIC = "can_err"
CAN_REPORT_TOPIC = "can_report"
CAN_REPORT_ENABLED = False
REPORT_PERIOD_SEC = 15.0


class CAN(Node):

    # Outgoing CAN topic subscriptions. They stay registered during E-STOP;
    # send_msg() ignores commands while the latch is active.
    __can_tx_subscriptions: dict[CAN_MESSAGE_IDS, rclpy.subscription.Subscription]
    __notifier: can.Notifier | None

    __error_count = 0  # Current number of errors

    def __init__(self) -> None:
        super().__init__("CAN_node")
        self.__estop = False
        self.__error_count = 0
        self.__fatal_times = deque()
        self.__last_error_log_at = 0.0
        self.__last_reset_at = float("-inf")
        self.__reset_backoff = RESET_BACKOFF_INITIAL_SEC
        self.__window_errors = 0
        self.__window_ignored = 0
        self.__window_classes = Counter()
        self.__class_totals = Counter()
        self.__ignored_total = 0
        self.__fatal_total = 0
        self.__reset_count = 0
        self.__last_error_at = None
        self.__last_error_text = "none"
        self.__window_start = time.monotonic()
        if not self.reset_network():
            self.get_logger().error(
                "Continuing with the current can0 configuration; verify the "
                "interface before enabling motion")

        can.rc["interface"] = "socketcan"
        can.rc["bitrate"] = BIT_RATE

        # Do not loop our own outgoing frames back as hardware feedback.
        # E_STOP shares an ID in both directions, so echo would look like a
        # Teensy-side E-STOP.
        self.bus = can.Bus(
            CHANNEL, INTERFACE, bitrate=BIT_RATE, receive_own_messages=False
        )
        self.__notifier = can.Notifier(self.bus, [JETSON_LISTENER(self)])

        self.__can_tx_subscriptions = {}

        # This is for messages coming in
        for id, message in TEENSY_CAN_MESSAGES.items():
            if message.isforJetson:
                continue

            self.__can_tx_subscriptions[id] = self.create_subscription(
                msg_type=Can,
                topic=message.topic_name,
                callback=self.send_msg,
                qos_profile=10,
            )

        self.create_subscription(
            msg_type=Can,
            topic=CAN_ERROR_TOPIC,
            callback=self.__on_can_error,
            qos_profile=10,
        )

        self.create_subscription(
            msg_type=Bool,
            topic="/ESTOP",
            callback=self.__on_estop_received,
            qos_profile=10,
        )

        if CAN_REPORT_ENABLED:
            self.__report_publisher = self.create_publisher(
                String, CAN_REPORT_TOPIC, qos_profile=10)
            self.create_timer(REPORT_PERIOD_SEC, self.__publish_report)

    def reset_network(self) -> bool:
        """
        Configure can0 at the rover bitrate and report the result.

        The reset script lives beside this module, not at a fixed relative
        path from the process working directory.  A manual launch from any
        other directory used to silently skip the reset, leaving a bus-off or
        misconfigured can0 in place after an autoboot override.
        """
        self.get_logger().info("resetting the can network...")
        script = Path(__file__).resolve().parent / "reset_can.zsh"
        if not script.is_file():
            self.get_logger().error(
                f"CAN reset script not found: {script}")
            return False
        result = subprocess.run(["/bin/sh", str(script)], check=False)
        if result.returncode != 0:
            self.get_logger().error(
                "CAN reset failed; can0 may be down or misconfigured")
            return False
        return True

    def __on_estop_received(self, msg: Bool):
        # /ESTOP is level-triggered. Latch outbound commands while active,
        # send one round of safe defaults, and keep the node alive so it can
        # resume when E-STOP clears.
        if msg.data:
            if self.__estop:
                return
            self.__estop = True
            self.get_logger().info(
                "E-STOP received, sending safe CAN defaults")
            self.__send_safe_stop()
            try:
                self.bus.flush_tx_buffer()
            except NotImplementedError:
                # SocketCAN transmits synchronously and does not implement
                # flush_tx_buffer; without this guard the E-STOP callback
                # raises and takes the whole node down.
                pass
        else:
            if not self.__estop:
                return
            self.__estop = False
            self.__send_estop_clear()
            self.get_logger().info(
                "E-STOP cleared, CAN output re-enabled")

    def note_ignored_error(self, error_id):
        """Count an ignored error frame for the periodic report."""
        self.__ignored_total += 1
        self.__window_ignored += 1

    def __on_can_error(self, msg: Can):
        """
        Log one error frame and reset only when fatal errors pile up.

        Protocol/bus/ack/transceiver errors are reported with a full decode
        and a remediation hint but never bounce can0.  Bus-off and
        controller errors count toward a reset inside a sliding window, with
        an exponential backoff so a persistent physical fault cannot turn
        into a reset storm.
        """
        now = time.monotonic()
        if is_ignored_can_error(msg.id):
            self.note_ignored_error(msg.id)
            return
        self.__error_count += 1
        self.__window_errors += 1
        if now - self.__last_reset_at > RESET_BACKOFF_MAX_SEC:
            self.__reset_backoff = RESET_BACKOFF_INITIAL_SEC

        fatal = can_error_is_fatal(msg.id)
        text = describe_can_error(msg.id, msg.buf)
        hint = can_error_hint(msg.id)
        for name in can_error_classes(msg.id):
            self.__window_classes[name] += 1
            self.__class_totals[name] += 1
        self.__last_error_at = now
        self.__last_error_text = text
        if fatal:
            self.__fatal_total += 1
        if now - self.__last_error_log_at >= ERROR_LOG_REPEAT_SEC:
            self.__last_error_log_at = now
            self.get_logger().warning(
                f"CAN error {'[fatal]' if fatal else '[bus]'}: {text}; "
                f"hint: {hint} (total {self.__error_count})")

        if not fatal:
            return

        self.__fatal_times.append(now)
        cutoff = now - ERROR_WINDOW_SEC
        while self.__fatal_times and self.__fatal_times[0] < cutoff:
            self.__fatal_times.popleft()
        if len(self.__fatal_times) < FATAL_ERROR_THRESHOLD:
            return
        if now - self.__last_reset_at < self.__reset_backoff:
            self.get_logger().debug(
                f"Fatal CAN errors waiting on reset backoff "
                f"({self.__reset_backoff:.1f}s)")
            return

        self.get_logger().error(
            f"{len(self.__fatal_times)} fatal CAN errors in "
            f"{ERROR_WINDOW_SEC:.1f}s; resetting can0 (next backoff "
            f"{min(self.__reset_backoff * 2, RESET_BACKOFF_MAX_SEC):.1f}s)")
        self.__log_interface_stats("before reset")
        self.__last_reset_at = now
        self.__reset_count += 1
        self.__fatal_times.clear()
        self.__reset_backoff = min(
            self.__reset_backoff * 2, RESET_BACKOFF_MAX_SEC)
        if not self.reset_network():
            self.get_logger().error(
                "CAN reset failed; continued errors may be because can0 is "
                "down or still in bus-off")
        else:
            self.__log_interface_stats("after reset")

    def __log_interface_stats(self, label: str):
        """Log the socketcan state, error counters, and timestamps."""
        ip_command = shutil.which("ip") or "/sbin/ip"
        try:
            result = subprocess.run(
                [ip_command, "-details", "-statistics", "link", "show",
                 CHANNEL],
                capture_output=True, text=True, timeout=2.0, check=False)
        except (OSError, subprocess.SubprocessError) as error:
            self.get_logger().warning(
                f"Could not read {CHANNEL} statistics ({label}): {error}")
            return
        if result.returncode != 0:
            self.get_logger().warning(
                f"ip link show {CHANNEL} failed ({label}): "
                f"{result.stderr.strip()}")
            return
        for line in result.stdout.strip().splitlines():
            self.get_logger().info(f"{CHANNEL} {label}: {line.strip()}")

    def __publish_report(self):
        """Publish a periodic CAN error count and last-error summary."""
        if not CAN_REPORT_ENABLED:
            return
        now = time.monotonic()
        elapsed = max(0.001, now - self.__window_start)
        window_classes = ", ".join(
            f"{name}={count}"
            for name, count in sorted(self.__window_classes.items())
        ) or "none"
        total_classes = ", ".join(
            f"{name}={count}"
            for name, count in sorted(self.__class_totals.items())
        ) or "none"
        if self.__last_error_at is None:
            last = "none"
        else:
            last = (
                f"{now - self.__last_error_at:.1f}s ago "
                f"{self.__last_error_text}")
        text = (
            f"CAN {elapsed:.1f}s report: window_errors="
            f"{self.__window_errors} [{window_classes}], "
            f"window_ignored={self.__window_ignored}, "
            f"total_errors={self.__error_count}, "
            f"total_ignored={self.__ignored_total}, "
            f"total_classes=[{total_classes}], "
            f"fatal={self.__fatal_total}, resets={self.__reset_count}, "
            f"last={last}")
        self.__report_publisher.publish(String(data=text))
        self.get_logger().info(text)
        self.__window_start = now
        self.__window_errors = 0
        self.__window_classes = Counter()
        self.__window_ignored = 0

    def __send_safe_stop(self, include_estop: bool = True):
        """Send the transport-owned safe defaults on /ESTOP or shutdown.

        The OpenCAN arm drives are deliberately absent: the arm hardware
        node owns their hold/disable behavior in its own E-stop callback and
        shutdown path. Sending the SEND_* defaults here would write a zero
        CiA 402 controlword and drop the arm.
        """
        for message_id in SAFE_STOP_MESSAGE_IDS:
            if not include_estop and message_id == CAN_MESSAGE_IDS.E_STOP:
                continue
            message = TEENSY_CAN_MESSAGES[message_id]
            message.reset()
            can_packet = TeensyCommunication.encode_can_message(message)
            if can_packet is not None:
                self.__send_can(can_packet)

    def __send_estop_clear(self):
        """Tell the Teensy the E-STOP condition has cleared."""
        message = TEENSY_CAN_MESSAGES[CAN_MESSAGE_IDS.E_STOP]
        message.signals["E_STOP"].set_value(0)
        can_packet = TeensyCommunication.encode_can_message(message)
        if can_packet is not None:
            self.__send_can(can_packet)

    def send_msg(self, msg: Can):
        # Keep chassis/science commands latched during E-STOP.  The arm
        # hardware still needs to send its measured-pose hold targets (and
        # position read requests) so the OpenCAN drives keep holding torque.
        if self.__estop and msg.id not in ARM_DRIVE_MESSAGE_IDS:
            return
        self.__send_can(msg)

    def __send_can(self, msg: Can):
        self.get_logger().debug(
            f"ID {msg.id} ({TEENSY_CAN_MESSAGES[CAN_MESSAGE_IDS(msg.id)].name}): {msg.buf}"
        )
        bus_msg = can.Message(
            arbitration_id=msg.id, data=list(msg.buf), is_extended_id=False
        )
        try:
            self.bus.send(bus_msg)
        except Exception as e:
            self.get_logger().info(f"Failed to send message: {e}")

    def destroy_node(self):
        # Best-effort actuator safe state while the bus is still open.
        try:
            self.__send_safe_stop(include_estop=False)
        except Exception:
            pass
        if self.__notifier is not None:
            try:
                self.__notifier.stop()
            except Exception:
                pass
            self.__notifier = None
        try:
            self.bus.shutdown()
        except Exception:
            pass
        return super().destroy_node()

    def run(self):
        rclpy.spin(self)


class JETSON_LISTENER(can.Listener):
    __node: Node

    # Stored as Publishers[message_id]
    __publishers: dict[int, rclpy.publisher.Publisher]

    def __init__(self, node) -> None:
        super().__init__()
        self.__node = node

        self.__publishers = {}

        # E_STOP is bidirectional on the same CAN ID. Incoming frames are
        # republished here so master_node can latch a Teensy-side E-STOP.
        self.__estop_publisher = self.__node.create_publisher(
            msg_type=Can, topic=TEENSY_ESTOP_TOPIC, qos_profile=10
        )

        # This is for messages coming in
        for id, message in TEENSY_CAN_MESSAGES.items():
            if not message.isforJetson:
                continue

            self.__publishers[id] = self.__node.create_publisher(
                msg_type=Can, topic=message.topic_name, qos_profile=10
            )

        self.__error_publisher = self.__node.create_publisher(
            msg_type=Can, topic=CAN_ERROR_TOPIC, qos_profile=10
        )

    @staticmethod
    def __buffer(msg: can.Message) -> list[int]:
        """Copy a frame payload into the fixed 8-byte ROS CAN layout."""
        buf = [0] * 8
        for i in range(min(msg.dlc, 8)):
            buf[i] = msg.data[i]
        return buf

    def on_error(self, exc: Exception) -> bool:
        """Keep the notifier alive when the interface briefly goes down.

        Resetting can0 makes ``recv`` raise ``CanOperationError``.  Returning
        True tells python-can the error was handled so the reader thread keeps
        running until the link is back up.
        """
        # The notifier thread can still deliver an error after Ctrl-C has
        # invalidated the ROS context; logging then would publish into a dead
        # context and emit another warning.
        if rclpy.ok():
            self.__node.get_logger().warning(f"CAN receive error: {exc}")
        return True

    def on_message_received(self, msg: can.Message) -> None:
        if not rclpy.ok():
            return
        # Error frames are not addressed to a motor; route them to the bus
        # health path before the E_STOP/ID lookup below.
        if msg.is_error_frame:
            if is_ignored_can_error(msg.arbitration_id):
                self.__node.note_ignored_error(msg.arbitration_id)
                return
            self.__error_publisher.publish(
                Can(id=msg.arbitration_id, buf=self.__buffer(msg))
            )
            return

        if msg.arbitration_id == CAN_MESSAGE_IDS.E_STOP:
            self.__estop_publisher.publish(
                Can(id=msg.arbitration_id, buf=self.__buffer(msg))
            )
            self.__node.get_logger().info(
                "Hardware E-STOP frame received from CAN"
            )
            return

        if msg.arbitration_id in self.__publishers:
            ros_msg = Can(
                id=msg.arbitration_id,
                buf=self.__buffer(msg),
            )
            message_name = TEENSY_CAN_MESSAGES[
                CAN_MESSAGE_IDS(msg.arbitration_id)].name
            self.__node.get_logger().debug(
                f"ID {msg.arbitration_id} ({message_name}): {msg.data}"
            )

            self.__publishers[msg.arbitration_id].publish(ros_msg)
        else:
            # Optional: Log a warning instead of crashing
            self.__node.get_logger().debug(
                f"Received unknown CAN ID: {msg.arbitration_id}"
            )


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.ALL)
    can = None
    try:
        can = CAN()
        can.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if can is not None:
            try:
                can.destroy_node()
            except Exception:
                pass
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
