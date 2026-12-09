# Private recorder load fixture

`recording_load` generates 42 seconds of synthetic acquisition traffic, including
31 seconds of three-axis target traffic. It refuses to run outside ROS domain
214 with localhost-only discovery or with `LD_PRELOAD` set. A parent PID and an
expected-cycle CSV path are mandatory; parent death terminates the child.

Feedback and state run at 500 Hz per axis, native observations at 125 Hz, C target
replies at 500 Hz during loading, controller states at 50 Hz and bus status at
20 Hz. Raw RX/TX include compact and optional-read traffic; the submission topic
also carries the ordinary traffic the recorder must filter. All motor states
stay disabled. The fixture has no motor operation service, CAN socket or serial
transport. Synthetic frames are traffic fixtures, not a physical motor model.

The paired Python fixture `../surface_trials/ab_recording_load_private.py` checks
every expected raw timestamp, CAN ID and payload in the protected window,
feedback continuity, finite duration and child cleanup. It can exercise the
exact frozen parent's recorder constructor and inject raw-reader exit or pipe
overflow. These tests do not execute the complete hardware parent/monitor graph.

Frozen builds, source hashes and results live in the per-session evidence
directory. A failed latency check remains a failure even when all packets were
retained; no single synthetic run proves a real-time guarantee.
