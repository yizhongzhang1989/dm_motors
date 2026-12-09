This version repairs acquisition startup only. The parent core.hpp, frozen
configuration, base CSV, phase law, code cap, motion guards and release sequence
remain byte-identical to v1. The original A0 remains failed because its recorder
missed ARM sequences1–482; no old evidence or threshold is rewritten.

Each session uses recorder node `rig_recorder_<source>`. Before READY and ARM,
the producer logs its own target-topic endpoint graph and matched-subscription
count. It requires exactly one recorder with the expected name/namespace/type,
reliable volatile compatible QoS, unique nonzero endpoint GIDs, and at least two
matched subscriptions covering every compatible graph endpoint. The recorder GID
must stay unchanged from READY to ARM. This is aggregate discovery evidence,
not an API claim that a particular GID was individually acknowledged.

FastDDS exposes graph depth0 as unreported, so depth is logged descriptively.
The immutable recorder source configures depth4096 and reports its configured
profile. The supervisor checks this profile explicitly. The recorder flushes
targets.jsonl before TARGETS_READY, and the supervisor demands exact source/node
identity, flush evidence and first sequence1 before GO. A first sequence greater
than1 aborts during stationary preparation and enters the existing STOP cleanup.

All v1 source files and its build manifest are archived under the v2 evidence
directory. Domain215 tests cover a missing endpoint, a delayed real recorder,
complete shadow/apply recording from sequence1, and deliberate first-sequence2
failure before GO. No hardware commands were used in these tests.
