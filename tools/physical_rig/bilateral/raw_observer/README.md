# Finite-test CAN RX observer

This research helper subscribes to `/can/main/rx` with volatile RELIABLE depth 4096. It has no motor publisher, service, register or CAN socket. A separate process receives DDS samples; the existing Python monitor still owns decoding, per-axis checks, STOP and the original acquisition-time deadlines. The implementation is a local CMake target, not a deployed ROS component.

Each 96-byte little-endian pipe record contains a magic number, strictly increasing sequence, original steady acquisition time, ROS header stamp, CAN ID, flags, declared length, actual data size, and up to 64 bytes. The parent reader checks the executable SHA, sequence, envelope and EOF. A full nonblocking pipe terminates the child. No queue clearing, artificial timestamp refresh, replacement packet or skipped record is allowed. The parent drains a bounded number of packets per turn and retains its separate raw TX channel.

The packet deliberately contains only the fields needed by the selected RX monitor. It is not a byte-for-byte serialization of the complete ROS message; for example, the channel number is not forwarded. Acknowledgment on the pipe says nothing about a motor applying a command.

On the test rig, a 5-second common observation window while all axes were disabled yielded 7,498 packets matching the Python observer on acquisition time, header time, ID, selected flags, length and payload. The worst latest-packet age in that particular short check was 3.75 ms. This is not a real-time guarantee or an ACTIVE/STOP acceptance. See [the bilateral test report](../../../../docs/bilateral-contact-results-20261118.md).
