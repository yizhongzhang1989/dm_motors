# Optional output-encoder observation

`position_observation_sensor` is a read-only startup ROS parameter with exactly
two values: `motor` (default, register 80 / `p_m`) and `output` (register 81 /
`xout`). The existing `native_position_observation_rate` remains either 0 (off)
or 125 Hz. Selecting `output` replaces the optional motor-position read; it
does not add a reader, change compact feedback, or change any control target.
Switching requires a separately reviewed restart while the motor is disabled.
The node never enables a motor to obtain this telemetry.

The default `/position_observation` topic and `MotorPositionObservation` type
remain exclusively register80. Output selection publishes the separate
`/output_position_observation` topic with `MotorOutputPositionObservation`:
`register_address=81`, `sensor="output_encoder"`, and `output_position` as the
unaltered float32 register value promoted to double. Direction, software offset,
profile, and mapping are descriptive metadata, not transforms applied to xout.
There is no new unwrap, software zero, encoder calibration, control-coordinate
anchor, or control input. Startup absolute-coordinate acquisition still uses80.

Both selections share the same 8 ms schedule, one pending transaction, 20 ms
deadline, source/lease/task/bus epoch boundaries, no catch-up scheduling, and
normal STOP retirement. Sensor choice also belongs to the scheduler identity.
The broker and client permit only the owned classical `0x7ff` read request
`[motor_id,0,0x33,RID,0,0,0,0]`, with RID80 or81. There is at most one optional
read per motor even if different RIDs are attempted. Generic ACTIVE register
maintenance remains prohibited. No writes or ENABLE frames use this lane.

A valid result needs the exact pending RID and motor/master route, a separately
observed request TX, one finite matching reply acquired after TX and before the
original deadline, and the original source/transport lineage. Wrong-RID replies
cannot complete it. Timeout or ambiguous submitted transactions lock optional
observation until restart; they do not retry or change the motor control target.
Normal source retirement may close a transaction for audit but cannot publish
its value as usable by a new source. Best-effort telemetry publication and its
counters expose loss; it cannot delay STOP waiting for subscribers.

Requested, TX, RX, and completion times are host monotonic timestamps, not
firmware sample times. `device_sample_time_known` stays false. Register81 is a
distinct encoder according to the vendor, but this alone does not calibrate its
accuracy, prove true mechanical motion, or establish torque. The simulator's
register80/81 may share one simulated angle; passing software tests does not
validate independent physical sensing.

At 125 Hz, Nyquist is 62.5 Hz. The initial proposed diagnostic repeats use
speed at most 0.15 rad/s so the observed approximately 17–41 Hz order family can
be compared with compact feedback. A 20 Hz output stream cannot resolve that
band. Neither timing nor bus capacity at 250/500 Hz is established by this
instrumentation. Alternating80/81 at the unchanged8ms cadence would halve each
sensor's rate and is not implemented.

Vendor provenance: *DM-J4310-2EC V1.2 减速电机使用说明书 V1.4 2026-09-14*,
PDF page18 defines NPP16 as motor pole pairs and Gr20 as gear reduction ratio;
page19 lists p_m80 and xout81, with footnotes3–4 distinguishing rotor-derived
output-equivalent angle from output-encoder angle. The repository-adjacent
`DM_Motors_ref/DM_CAN_API.md` register table repeats those definitions. Measured
B values Gr10/NPP14 do not identify slot count, cogging, or encoder error.
