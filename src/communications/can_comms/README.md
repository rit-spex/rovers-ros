# can_comms

Bridges the rover's SocketCAN bus (`can0`, 1 Mbit/s) to ROS topics. It owns
the `can0` configuration, forwards inbound frames to the per-message ROS
topics, sends outbound frames from the matching topics, and reports bus
errors.

## Error handling

SocketCAN reports bus problems as CAN frames whose arbitration ID carries
error-class bits. Every error frame is published raw on `can_err` as a
`custom_interfaces/Can` (`id` + eight-byte `buf`) and decoded with
`constants.status_codes.describe_can_error`.

The node classifies errors before acting:

| Class | Action |
| --- | --- |
| Bus-off (`0x040`), controller (`0x004`) | Counted as fatal, may trigger a reset |
| Protocol, bus error, no-ack, transceiver, TX timeout, lost arbitration, counter | Logged and aggregated, never reset |

Only fatal errors count toward a reset:

- **window:** `ERROR_WINDOW_SEC` = 5.0 s
- **threshold:** `FATAL_ERROR_THRESHOLD` = 5 fatal errors in that window
- **backoff:** starts at 2 s and doubles to 30 s, so a persistent physical
  fault cannot turn into a reset storm
- **on reset:** the node logs `ip -details -statistics link show can0` before
  and after, which is where the RX/TX error counters and bus state show the
  physical-layer story

Non-fatal errors are logged at warning level (throttled to one line per
0.5 s) with a full decode and a remediation hint. They do not bounce the
interface: bouncing `can0` while the bus is live tends to create more
errors, and `reset_can.zsh` already enables `restart-ms 100`, so the
controller recovers from bus-off on its own.

## Periodic report

Disabled for now by `CAN_REPORT_ENABLED = False` in `can_comms_node.py`.
When enabled, every 15 s the node publishes a `std_msgs/String` on
`can_report` (and logs the same line at info so it appears in the terminal)
with the window error count and per-class counts, the ignored `0x088` count,
lifetime error and class totals, the fatal count, the number of `can0`
resets, and the last error with its age.

## `reset_can.zsh`

Runs `ip link set can0 type can bitrate 1000000 restart-ms 100
berr-reporting on`. `restart-ms` auto-recovers from bus-off; `berr-reporting`
surfaces the error frames described above. The script is installed with the
package and is located relative to the node module, so it works regardless of
the launch directory.

## Diagnosing form errors (`0x088`)

`0x088` is `CAN_ERR_BUSERROR | CAN_ERR_PROT`; `data[2] = 0x02` is a frame
format error. When `data[3]` is `0x00` (location unspecified), the controller
lost bit synchronization rather than rejecting one specific bit field. Check,
in order:

1. every node is actually at 1 Mbit/s with the same sample point;
2. 120 ohm termination at both bus ends, no long stubs;
3. a common ground between the host transceiver, Teensy, and drives;
4. whether errors cluster when one node powers up or a motor draws current
   (power/EMI), rather than at idle (bit timing/physical).

Run `ros2 run arm arm_sniffer_node` for the decoded error history and the
passive CAN bus map while doing these checks.
