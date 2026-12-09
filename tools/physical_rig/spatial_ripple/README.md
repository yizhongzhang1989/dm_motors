This is an isolated, finite B-only spatial-ripple experiment. It does not change
the existing plan producer, supervisor, motor driver, or bilateral controller.
It is a research prototype; a successful acquisition is not a claim that encoder
ripple reduction proves reduced physical output motion.

`rig_spatial_stream` uses the unchanged native CSV parser. The compiled config,
generated constants and exact base CSV must match their SHA256 identities. The
supervisor passes an explicit fresh session-identity file binding the source,
CAN epoch/backend/port, coordinate mapping and plan hash. `MotorFeedback` itself
has no source or epoch field: these are separately observed State/CAN context.
State callback/feedback ages are limited to100ms and CAN context age to500ms;
the actual held feedback used in control is limited to10ms from host RX. The
6ms step guard is checked through the final completion iteration.
READY requires a fresh accepted feedback sample after discovery; ENABLED_READY
requires the producer's own enabled-State observation before ARM. CONTROL_READY
then confirms this source is active before GO. Each feedback independently needs
valid finite absolute position and agreement with the frozen joint mapping.

Both modes compute the same fixed alpha=.25 shadow correction. `shadow` copies
every base target field without even adding floating-point zero. `apply` adds
only a rounded integer torque-code offset, capped at6 codes. The base plan and
core share one captured GO timestamp; neutral starts at10.05s, completion at15.1s.
The phase is held producer-available q minus .29*2.3ms; source age is not added
to that advance. No parameter tuning or automatic mode transition exists.

Every feedback, State and CAN-status callback is logged with its actual local
availability time. Every publication logs the held feedback and shadow/applied
codes. Exact duplicate feedback preserves the original core callback time and
is marked `new_sample=false`. The raw CAN observer remains the wire evidence;
constant shadow-mode wire targets cannot uniquely identify which hypothetical
shadow target would have reached each CAN dispatch.

All producer exits issue source-scoped NEUTRAL and wait for DDS acknowledgement;
this is not CAN STOP proof. The supervisor separately DISABLEs a last observed
own/empty B source and requires fresh post-request disabled feedback. An observed
foreign source suppresses DISABLE and leaves STOP unconfirmed. This observational
policy cannot provide atomic ownership against an unseen simultaneous takeover.
No automatic recovery or retry occurs. Age/publication checks can detect a
blocking middleware call only when it returns; this is not a hard realtime bound.
The supervisor also latches a finite continuous-position breach outside the open
interval(-339,339) or reported speed above .8rad/s. It retains the offending raw
State fields and suspends the exception during cleanup so STOP can be verified.

Build this directory with CMake in a separate build directory, using the existing
ROS/output81 package environment. Run `ctest`, `test_supervisor.py` and the mock
integration test. The latter refuses any domain other than explicit
`ROS_DOMAIN_ID=215`; it launches no CAN broker or motor driver.

The supervisor requires explicit `--plan`, `--stream-binary`, `--output`,
`--ripple-config`, `--ripple-config-sha`, `--mode shadow|apply` and
`--require-output81`. Without `--execute` it checks the frozen inputs only.
Hardware admission, A0 timing evaluation and separate apply eligibility belong
to the root experiment protocol; this tool does not promote or switch modes.
