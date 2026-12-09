# Event-relative withdrawal proof: preparation status

This extends [the moving contact diagnostic](CONTACT-MOVING-RELEASE.md).
Current through session55: latest complete protocol352 (K20), cumulative39;
latest attempt352. B389 gradual loading/unloading measured3.43mrad motor-position
hysteresis at matched~.154Nm and reached the unchanged historical neighborhood.
K20/352 completed moving release, source/raw zero and FD timing, full five-second
release and independent disabled tails. Its first-zero PP3.408313mrad fails the
unchanged3mrad performance gate; Coff PP.501756mrad passes. The initial saved audit
incorrectly required paired dispatch through the later asynchronous FINISH time.
The last pair was already.182ms after the required five-second endpoint. A
separate v2 audit checks that exact endpoint, with six boundary tests (even1us
short fails); all other checks and the original failed report remain. This is
an offline window correction, not a hardware time-limit change. Latest native126,
all axes disabled and research node exited. Full usability remains unqualified.

The parent dispatches `RELEASE` once, directly from the first qualifying
feedback callback, then notifies the independent monitor. It does not wait for
the monitor's acknowledgment before withdrawing C. The monitor uses its own
received packets to verify the selected sequence intervals, timestamps,
positions, direction, clearance and validity. Parent arrival times never stand
in for the monitor's own arrival times.

```mermaid
sequenceDiagram
    participant P as Parent
    participant C as C producer/driver
    participant M as Independent monitor
    P->>P: First resolved inward-motion event
    P->>C: RELEASE(event clock)
    P->>M: Event and exact packet intervals
    C-->>P: Source request / ACK / raw zero
    C-->>M: Source request / ACK / raw zero
    M->>M: Join own packets and event by event+4 ms
    P->>P: Independently prove source and raw zero by event+4 ms
    Note over P,M: Original torque, speed, travel and freshness checks continue
    P->>C: C DISABLE after raw zero+100 ms
    Note over P,M: Raw C FD by event+190 ms; reply by FD fence+50 ms
    Note over P,M: Matched C-off, then A/B closed loop at least5 s
    P->>C: Final A/B stop
    Note over P,M: Independently prove fresh ABC-disabled tail at least2 s
```

Notification and driver evidence can arrive in either order. Before an event
notification is available, a source withdrawal transition can wait at most4 ms
from its first observation. That deadline cannot be restarted. A subsequent
event must precede the observed transition and meet its own event+4 ms deadline;
the temporary wait cannot turn late evidence into a passing result. No pending
evidence can authorize C DISABLE or successful completion.

The first actual source-neutral tuple, its observed arrival, the matching
source request/reply and source publication chronology must all satisfy the
event-relative bound. The source-neutral MIT tuple is the existing encoded
zero target; it is not a measurement of zero physical shaft torque. Nonzero
output returning after the first neutral tuple fails immediately. State
confirmation remains required before starting the100 ms hold/disable sequence.

The C disable fence must follow at least100 ms of raw neutral output. Raw FD
must be observed on the wire no later than event+190 ms, and the matched request
reply by fence+50 ms. The separate unchanged OffProof still establishes actual
C-disabled feedback and the final ABC-disabled tail. Outer ACTIVE32 s,
stop35 s, total40 s and process46 s ceilings remain unchanged.

For mixed acquisition/host-state feedback, the current342 main guard admits at
most two consecutive samples with acquisition age below20 ms, only with an
exact same-acquisition raw enabled frame, the preceding selected C tuple,
matching source request/ACK and subsequent actual zero all available by the
boundary+4 ms. This main path is retained and rebound to the event. Older
unused overlap helpers separately contain a2 ms pre-boundary condition; that
condition was mistakenly described as the current main-path limit in the43
handoff. It has not been widened. A sample tentatively buffered before event
notification must be rechecked against the actual event and cannot be promoted
if it was acquired after the event.

Native80 coverage now ends at the verified event. Original phase boundaries
before the event remain, and the last phase is truncated there; the95% sample
count and20 ms maximum gap requirements are unchanged. There is no claim of
coverage for the unexecuted remainder of the original26 s maximum plan.

Current targeted verification includes14 packet/binding tests,8 C-proof tests
and6 exact callback/monitor tests. One initial full-feedback test correctly
failed on a synthetic B packet counter gap; its fixture was corrected, and
only affected tests were rerun. Eighteen saved-history replays cover six
records with artificial0/1/3 ms independent-observer delay, with4.1 ms proof
attempts rejected. Artificial delays are not measured hardware timing.

An isolated variable-end physical fixture now exercises historical lower-face
K500/B0.5/D0.25 in eight inertia/friction/wall corners. The old behavior was
rebuilt first and all six output files matched its archived baseline byte for
byte. The simulation detector matches all six historical first events exactly
and twelve additional synthetic cases agree with Python. All eight variable-end
models finish under the original physical guards and pass independent raw
packet/plan/timing audits; ten tampered data cases are rejected.

The original44 candidate was rejected. Original six-metric first-neutral-frame gates
pass seven of eight models, while C-disabled-origin gates pass all eight.
J4/zero AC friction/lower-wall20000 has relative peak-to-peak3.0507 mrad versus
the unchanged3 mrad limit (only1.5261 mrad if the first100 ms is excluded).
Its final20 ms C motion step is also exactly at the window boundary: the
historical floating-time classifier excludes that packet, whereas an inclusive
integer-tick window retains it. Neither outcome proves zero physical speed;
the event needs margin for the permitted trigger-to-zero delay. No historical
result or threshold was changed to qualify this candidate.

Session45 adds [an interior motion condition](contact_release_margin.py): each
axis must also have at least five already received packets in the interval
event−15.9 ms through event−0.1 ms, with at least one position bin of signed
displacement. Those selected endpoints remain strictly inside the preceding
20 ms for any actual zero between the event and event+4 ms. This proves a
resolved packet pair inside the window, not future speed or future net motion.
The original20 ms validity, count, direction, near-face and one-shot checks
remain. Both independent observers recompute the margin from their own packets.

Python/C++ agree on six historical first events and twelve synthetic cases;
eighteen independent delayed-packet proofs pass. The8 nominal models and16
additional models with1/2 ms source-dispatch delay pass all original six gates
in both5 s windows. Worst first-zero relative peak-to-peak is2.66927 mrad.
The original1 ms command/feedback delays and event+4 ms evidence deadline remain.
The3 ms dispatch case fails at the deadline and stops: its protocol tail is2 s,
last raw sample span1.99996875 s, final raw age31.25 microseconds. It is retained
as an expected failure, never a stability success. No historical44 result changed.

[The saved-CAN adapter](contact_saved_audit_prepare.py) now connects the
[event join](contact_saved_event.py) and [source/zero/FD proof](contact_saved_withdrawal.py)
to the342 raw auditor. It uses event-relative active/native coverage, source
cutoff, first-zero and C-off windows; complete PVT/raw joins, native estimates,
source lineage and stop cores remain. Ten event-join tests and twelve withdrawal
tests pass. Actual342 publication and native transaction components replay
successfully; the chosen19.1 s audit boundary in that replay is synthetic and
does not reclassify342 as a moving release. Full execution remains explicitly
disabled until current controller, native envelope, plan, geometry and source
admission are bound.

Session46 [runs the prepared event chain across private processes](contact_event_private.py):
the frozen parent feedback/source callbacks, monitor event handler and margin
proof communicate with the actual producer, four readers and a fake driver.
Normal complete evidence arrives at2.271/2.397 ms in parent/monitor. Delayed
notification, one missing monitor packet and delayed synthetic zero each latch
failure. [The saved review](contact_event_private_review.py) checks each selected
packet interval and the original4 ms bound. Prepared state/native freshness
and zero frames are synthetic; this does not certify full startup, native80
coverage, actual CAN/physical zero or FD/stop timing. The initial near-face packet
is attested by each proof but is not independently captured by this test log.

Remaining before bilateral hardware: finish guarded near-face B approach,
current geometry and plan generation, current-anchor models and complete
software/source/model/audit binding. Session47 completed10guarded B-only steps after near-face model selection;
B383 is now0.008774 rad from the lower face. Eight near-face overspeed model
failures remain rejected; final approach used a10mrad cutoff with starting
clearance>=0.015. AC114native80 is now A6.660001278/C7.521043301. Current117
plan/model binding is still pending; the historical C plan must not be sent. These contact models
use historical K500 lower-face
anchors and do not simulate ROS service ACK scheduling. The previous free-motion
failures and the full K20–1000, adjustable damping, lightness and multiple-surface
goal remain open.


## Session48 current-anchor diagnostics and startup regression

Current117 binds AC114/B383, C code52491/P82/D32 and baseline K500/B0.5/D0.25.
Twenty-four baseline nominal/1/2 ms delayed models pass guard/raw/stop checks;
first-zero six-metric performance passes18/24, with the six failures retained.
Three damping alternatives do not resolve the performance failure consistently;
one alternative also has two physical speed failures. Models do not qualify
actual source/ACK or raw CAN timing.

Actual343 aborted before C ARM/GO because `wire()` treated the driver's ENABLE
zero tuple as withdrawal. `contact_c_proof.py` now applies withdrawal detection
only to frame timestamps at/after actual START; earlier frames still pass the
unchanged base preparation/codec/FC/FD guards. Future clocks are still rejected.
Eleven regression tests and the two captured343 startup frames reproduce the
old failure and pass with the correction. Actual344 completed C preparation.

The first new private-chain review failed normal monitor4ms and encountered an
early native-freshness failure in the late-zero case. Its one-callback loop
bottlenecked the combined queue. The fixture now uses the existing parent's
bounded12-callback/0.6ms drain, with callback count and terminal time recorded.
The new four-case review passes; the first failed review remains immutable.
This is still a prepared-state synthetic chain, not full hardware qualification.

Actual344 stopped0.563s after GO, before contact, when B feedback delivery
exceeded20ms and the controller degraded. B state remained timely while feedback
and native81 observations were delayed together; saved peak delays are22.269
and19.744ms. A30s disabled-only REL/BE probe also found delivery outliers.
Publication, transport and receive scheduling still need separate diagnosis.
Neither attempt has contact/release scores or a passing full raw audit.
The strict stop failures remain; final all-disabled snapshots do not replace
those process proofs. Both exact research nodes have exited. Next actual is345;
no new hardware admission exists until a concrete communication correction.


## Session49: registration identity and past-fence state evidence

B now runs the same binary/parameters with asynchronous FastDDS publication;
see the [session49 report](../../../../docs/bilateral-usability-resume-20261119.md).
This disabled restart changed B's broker token to68 and array order toA,C,B.
`broker_identity.py` compares exact name/token mappings independent of order;
monitor configuration remains canonical axes1/2/3, preserving AB-only startup
maintenance ownership. Five helper tests and20 exact-class cases passed.

346 ran17.005s to independently verified moving withdrawal; first rawzero was
0.674ms after the event and both proofs completed within1.485ms. C-FD notification
at rawzero+100.473ms was rejected before the normal DISABLE call. Both final
ABC2s disabled tails passed; no AB-active5s release window or six-metric score
exists. The overall raw audit remains failed. No completed protocol was added.

The candidate `contact_c_proof.py` retains a bounded64-entry history of C State
callback timestamps and neutral predicates. For a parent C-FD fence, each proof
uses its own latest callback at/before the fence, with age<100ms. It cannot use
a future callback, skip a more recent non-neutral callback, or accept withdrawal
evidence confirmed after the fence. Live `neutral_proved(now)` retains its latest
state semantics. Zero100ms, event190ms, reply50ms and source/native/stop checks
are unchanged. `fd_state_evidence` records the selected and latest callbacks.

The reachable ordering regression fails the old implementation and passes the
candidate; all15 proof tests pass. Exact monitor callback state times for346
were not saved, so this is not a complete causal replay of346. Candidate source
is frozen at `resume-20261118-contact/session49-fd-fence-supervisor002` and remains
unselected. Current post346 coordinates are outside117 entry tolerances; read115
is available, selection118 and actual347 are not prepared. Preserve all failures.


## Session50: FD handshake replay and actual347 no-contact timeout

The previous session49 candidate is now exercised by the exact nested parent
`bound_phase`, `Monitor.parent`, both proof objects and OffProof in deterministic
interleavings. Three anchor-specific replays compare eight cases per old/new
version;15 C-proof and4 native-envelope tests pass for the final candidate.
Other channels/timestamps are prepared synthetic state, not a hardware claim.

Actual347 selects `shelf-bound-K500-347-v2`, model121 C52491, current native116
anchors and the translated lower/upper coordinates. The v1 binding rejected an
old exact monitor plan path before any enable; v2 changes that immutable path
binding. There was exactly one actual execution, now closed. B came no closer
than3.814755mrad to the mapped lower face, outside its2-bin0.762951mrad neighborhood.
No contact/moving-release event occurred by25.9s, so the new FD-state history path
was not reached. Raw source/tuple/feedback/guard audit and both ABC2s stop tails
pass; finite protocol, contact/release and six stability metrics do not pass.
No new complete bilateral protocol was added. See the session50 report/summary.

Do not weaken the movement criteria:119 failed delayed C net-motion;120's
stronger2-bin interior threshold missed all8 events and was not deployed.
121's24 contact/delay cases retain5 firstzero six-gate failures despite passing
all motion/raw/physical checks. The initial exact4ms model-audit floating-boundary
failure is retained; the corrected comparison uses128 integer ticks at32kHz,
not an added tolerance. Actual limits remain4ms/100ms/190ms/50ms and.8/.5/.05.
Current native117/currentB16.022mrad clearance must seed a new start-position
review before348. Models do not identify material properties or qualify usability.


## Session51: complete actual348, real FD history and failed firstzero stability

B385 used a strengthened total10mrad displacement cutoff, after 160 passing
near-wall models and41 software checks. Native118/selection123 then bound the
exact C52478 plan and translated two-face geometry. Selection122's missing-event
case remains rejected. Selection123's24 normal/delayed cases pass physical,
raw-motion and stop checks, with firstzero performance failures retained.

Actual348 completed moving contact withdrawal, C FD, AB-active5s and both ABC2s
stop tails. Strictly prezero20ms raw packets resolve A/B/C signed movement of
+1/+2/-1 position bins. Event-to-firstzero is2.328ms; parent/monitor confirmation
is2.858/2.461ms. Actual C FD is104.319ms after firstzero,106.647ms after event.
The bounded C State history path is now exercised by a complete real run, with
selected/latest callback evidence retained. All exact research processes exited.

The first saved audit failed because `contact_saved_event.py` still used old
untranslated lower/upper coordinates. Immutable `full-audit-K500-348-v2` changes
only those constants to the exact pre-run selection123 values. Clearance equality
and raw data remain unchanged;27 tests include rejecting the old-frame clearance.
Old failure, correction review and new passing full raw audit are all retained.

The firstzero5s relative peak-to-peak is3.430273mrad, above the original3mrad gate;
its other five gates pass. C-off5s has2.672446mrad and passes all six. This later
window does not replace the firstzero failure. Extrema occur at26/190ms after
firstzero. Protocol completion count is37/latest348; usability remains unqualified.
See session51's scored/prezero/transient records and the main continuation report.

Fresh119 after348 supplies selection124's new initial positions. Baseline eight
models pass physical/motion guards but firstzero six-gate score is6/8. Offline
local-damping .25/.75 comparisons are diagnostic only and retain the same D.25,
native codecs, physics and original limits; neither is hardware-admitted.

Refined B.4/D.25 still scores6/8 firstzero with higher RMS in several cases;
B.6/D.25 and fixed-nativeD B.7/D.15 each miss one event. None is deployed.
Session51 closes with101 contact physics executions including5 parity runs,
320 B-only models and580 terminal process receipts. Current selection124 C52480
is a K500 reference at native119; no349 hardware admission exists. Next examine
the existing K20/K1000 endpoint mappings at the new anchors, preserving all
movement/physical/source/stop requirements and the failed348 stability result.


## Session52: K1000 actual349 release passes, active motion still fails

Current119 endpoint models retain existing mappings:K20/HF35/T.5 and
K1000/HF50/T1.5 with B.5/D.25. Both8/8 complete physical/raw/motion; firstzero
scores4/8 and8/8 respectively. Selected125 binds K1000/C52480; eight rebound
physical traces match the diagnostic endpoint byte-for-byte. Its24 normal/1ms/2ms
cases pass guards/motion/stop, but one1ms J4zero/hard firstzero PP3.040176mrad
fails3mrad. The initial stricter review rejected before launch. The retained
finite-characterization framework then admits one diagnostic, without changing
the failed performance result or any physical/source/timing limits.

Actual349 has matched K1000 native parameter readback and exact parent/monitor,
plan and saved audit bindings. One stale500 assertion rejected before directory
or process creation; v2 corrects it to the already-selected1000. One research
node and one actual protocol subsequently ran. Strictly prezero20ms packet net
movement isA+1/B+4/C−1 position bins. Event-to-rawzero1.419ms; zero-to-FD101.787ms;
event-to-FD103.206ms. Both supervisors complete, AB-active5s and ABCoff2s tails
pass. The exact node/producer exited. Raw audit passes using348-v2 geometry.

Firstzero5s andCoff5s pass all six original gates, PP2.139304/1.075632mrad.
Active-final5s PP3.170674mrad fails3mrad. This cannot qualify full moving smoothness.
Complete count38/latest349;348 firstzero failure remains. Neither run identifies
material properties or isolates stiffness as the cause of the changed result.

New native120 after349 invalidates119 C absolute-plan binding. Selection126 is
K20/HF35/T.5 at current120/C52459; initial eight models scorefirstzero4/Coff8,
all physical/motion pass. No350 hardware admission exists yet; preserve the
original low-friction firstzero failures and require delayed-motion/source checks.

126's completed1/2ms checks give24/24 physical/raw/motion/stop andCoff gates,
12/24 firstzero gates. Matching C-proof15/envelope4/FD replay16 tests pass.
`session52-contact350-REVIEW001.json` admits only finite characterization
preparation; no350 node, selected source, input binding or execution exists.
Session52 closes with67 contact-model executions incl3 parities and181 terminal
child receipts. All motors disabled; goal remains active and unachieved.

## Session53: K20 contact missing in350/351; independent B386 return

350 binds current120/126 K20/HF35/T.5/B.5/D.25. It reaches no mapped contact:
minimum B−334.6748200219606, lower clearance3.814755mrad, zero near-face packets.
The original25.9s event deadline stops it. Raw audit and both2s ABC-off tails
pass; no event/firstzero/Coff qualification is manufactured.

At current121,127 raises loading125→153 within the existing .75NmFF request
cap.24 original/delayed physical/raw/motion cases complete; the existing higher
B friction sensitivity Fc.128/Fs.24 completes5/8, with three missing release
events.128 raises reversal116→139, leaving knots/gains/other physics fixed.
Original+1/2ms+higherB gives32 physical/raw/motion passes; firstzero16/32,
Coff32/32. The higher friction pair is never a new calibrated model.

351 binds selected128/C52430 and the precise FF1908..2200 wire envelope;
15C-proof/4envelope/16FD replay tests pass. All full native/speed/travel/timing
limits remain unchanged. Actual351 again has zero near-face packets and exactly
the same minimum B position as350; event deadline stops it. Both independent
stop tails/raw audit pass; complete count remains38. The fixed7..8s B reported
torque median is−.148962Nm in both trials despite changed C excitation. No
material/friction or relocated-wall claim follows from this observation.

B386 then makes one separate negative37-code total10mrad bounded return from
18..21mrad clearance.160 new physical corners pass. A geometry-reader-only
change unions all old385 extent and every raw-audited348..351 B position;
no historical extent is discarded. Motion/guard/stop methods are AST identical.
35original+6cutoff+5extent integrity tests pass. A pre-enable one-bin floating
comparison rejection is preserved; v2 adds only two operandULPs1.14e-13rad to
that disabled locator, with two bins still rejected. One actual386 runs:
decision-to-FD1.156ms, AC remain disabled, raw audit passes. Final B clearance
8.392462mrad; current native123. This is positioning, not contact identification.

68 contact physics incl4parities,160B physics,360 terminal receipts. No352
research node/binding/admission exists. Existing10mrad scout was admitted only
at18..21mrad: do not reuse at8.4mrad. Original zero-FF/D1 ARM's−.01465Nm codec
bias produces pre-drive motion in zero-friction models. Any compensated ARM or
smaller approach requires its own fixed input/software/physics checks first.

## Session54: independent local B stall/recovery; contact interpretation unresolved

No bilateral attempt added: latestcomplete349/latestattempt351/count38.
B387/388 provide raw-audited independent local loading with AC disabled.
The attempted2050rest-code first ARM was rejected by the existing producer plan
parser in160 cases, before physics; no parser or hardware changed for it.
The selected alternative retains zero-FF/P0D1, tightens preparation to50ms,
adds a100ms preGO bound, and models100ms ARM. All other physical/source/time
requirements remain.35finite/input/stop+6cutoff+2actualdeadline tests pass.

B387 negative37code/5mrad cutoff at7.5..9mrad gap passed160physics first.
Actual387 stalls after4.959mrad and2.045s drive; last400ms reported B median
−.183150Nm. Decision-to-FD1.965ms; ARM-to-GO4.404ms. Minimum mapped clearance
3.433280mrad, recovered1.144427mrad afterFD. No physical-contact qualification.

Negative44code/3mrad cutoff at4..5.5mrad gap fails1/160: J1zero/lag2/hard/4mrad/
20ms hold true speed.567632>.5 despite reported.451770. No hardware from it.
Smaller1.5mrad cutoff passes160, then B388 runs once.37drive samples/72ms,
1.525902mrad travel, normal finite stop, FD2.295ms later; ARM-to-GO4.338ms.
Minimum mapped clearance3.051804mrad, recovery1.525902mrad. It is not a static
force-position datum. Both independent saved tuple/raw/off-tail checks pass.

Historical lower003 at−.149Nm already sat about3.052mrad motor and one1.526mrad
output bin beyond current387 at−.183Nm. The historical face is a loaded position,
but load dependence alone does not explain the shift.350/351's missing historical
geometric witness does not establish absence of physical touch. No retrospective
pass, material fit, geometry/threshold change or higher torque limit is justified.

480B physics,160parser-only rejections,669terminal receipts. All motors disabled,
current native124/B clearance4.577707mrad, latestB388,next389. No352 binding/node.
Next investigate a gentler bounded local load ramp or matched load/rest sequence
with exact inputs and original guards; never reuse failed3mrad/net44 or silently
extend388. Full stiffness/damping/lightness/multisurface/repetition goal remains.


Session55 records: `session55-summary001.json`, `session55-contact352-SCORED001.json`,
`full-audit-K20-352-v2/CORRECTION-REVIEW.json`. Future saved auditors must inherit
both the348 translated-geometry correction and the352 exact-five-second paired
coverage correction; preserve raw/typed/controller coverage and ACTIVE held rows
through actual FINISH. Never shorten the required five seconds. Next complete
count starts from39, next actual353. Prior350/351 lack a geometric witness; this
is not proof of no physical touch. Selection130 is stale after352.

## Session56: complete355, micro-motion limitation, chronology callbacks

Latest complete355/count40;353 rejected before enable (stale C base anchor),
354 incomplete at original final-sample4ms deadline. Both failures retained;
separate full raw/disabled-tail audits pass and do not qualify their protocols.
`check_contact_plan_binding.py` must be run on each prepared and bound supervisor:
actual base FIRST tuple plus13,001 plan tuples, neighboring-anchor rejections.
`chronology_callback_source.py` resolves pending final samples upon raw/source
callbacks with a fresh clock; original FinalSampleChronology and tick unchanged.
10 regression cases pass. Actual355 had no pending mixed-metadata rows, so does
not cover that path in hardware. Never backdate or extend4ms.

355 K20/HF35/T.5/B.5/D.25 passes original firstzero/Coff six gates (PP1.143/.765),
active PP5.336 fails. At actual zero, B final20ms net is ONE CODE OPPOSITE to A,
and final50/100/200ms net is zero. Keep protocol count but do not claim sustained
inward-drag release or an improvement over352. Add directional/persistence
analysis before choosing the next input/trigger. No acceptance gate relaxed.

Native130 is latest;134 anchors stale after355. Nextselection135/actual356/B391.
Geometry `session56-intervening-extent001.json` inherits390 whole history plus
353–355, minimum−334.68130510626713, maximum−328.99126610741183, original6.4cap.
SummarySHA74deac97f09ecc00b083e9892e17952500596b04ac65e535566cf5f4a8a74dc8.
AllABCdisabled, no model/producer/research node. Goal ACTIVE/unachieved.

## Session57: offline two-bin/100ms persistence candidate

New contact_motion_persistence.py is explanatory only; original actual scores
andprotocolcounts unchanged. At355event B20ms+1bin/100ms0; atactualzeroB20ms−1bin/
100ms0.348/349/352alsohaveoneaxis<=1bin100ms at theiroriginalevent. Savedrecorder
scan endsatactualevent; it cannot predict whether continuedinput later qualifies.

contact_release_persistence.py retains original MarginUnloadTrigger and adds
allaxes inward100ms net>=2codes,>=40contiguous samples,oldest>=95ms,latest<5ms.
Original20ms direction,interior4ms pair,geometry/time/source/safety unchanged.
Independent factory derives original margin witness/binding and reconstructs
100ms using its own packets ending at parent's exact lastcount; raw/saved/live
integration is NOT done. No356 hardwareadmission. Two-bin progress does not prove
uniformvelocity or predict postevent behavior.

Historical134 offline models:32complete/raw/directedprezero,firstzero16/32,
Coff32/32;worstfirstzeroPP9.2559.34physics executions includes2parities.14C++/Python
synthetics,17unit tests,48independentdelayreplays0/1/3ms,16oldpacketomissions
rejected. Currentrepo trigger class AST matches frozen model copy; added factory
only. See session57-source-review001 and session57-model-direction001.

Latestactual355/count40,B390,native130,selection134STALE; next356/391/131/135.
AllABCdisabled, allchildrenclosed. SummarySHA
98c31fd4f96431de913e725c315a2265541803f654fcd66b7abc71cd1eb80954.
Next requires prepared+bound13,001plan checks, privateROS originalfault/deadline
checks, independent saved100ms packet proof, newcurrentanchors/fullmodelguard
screen. Keep original six performance failures and user goalACTIVE/unachieved.
