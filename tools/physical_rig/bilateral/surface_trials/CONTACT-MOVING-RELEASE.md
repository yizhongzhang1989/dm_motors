# Contact unload during resolved movement: preparation v1

This is a separate finite diagnostic under development. It has **no hardware
admission** yet. It does not replace the existing 0.20 rad free-motion protocol,
its start clearance greater than 0.35 rad, or its failed usability results.

Six previously completed K20/K500/K1000 upper/lower contact trials had no resolved
A or B net movement in the final20 ms before actual C source withdrawal. All six
had an earlier inward-moving interval during the original8–20 s unloading ramp.
The new diagnostic should withdraw at the first such witnessed interval and
score movement immediately before the actual first raw zero frame.

## Selected starting point for further preparation

Use the previously tested contact controller `surface_tunable_v1`, initially
K500, HF50, transition0.5 s, local damping0.5, coupling damping0.25, native A/B
P0/Kd1, original FF encoding, no additional assist or position estimator. This
isolates withdrawal timing against saved K500 upper107/lower102 contact records.
It is a diagnostic starting point, not a newly qualified controller or an
assumption that its free movement passes. Retain both faces and extend to K20
and K1000 only after a complete initial diagnostic review.

Rebuild each C plan from fresh geometry/native observations. **Never send a
historical C CSV at the current position**: historical plans contain an absolute
C position and nonzero C native P. Preserve the selected load/reverse codes and
the0/1/7/8/20/21/26 s maximum waveform before the event. Any new contact approach
must have independent bounded positioning evidence and a current geometry
review. The established contact travel limit is0.05 rad; native full P+D+FF
torque0.8 N·m, speed0.5 rad/s, source, freshness and STOP guards remain required.

## Event and completion contract

1. Existing disabled PROBE/CHECK delivery proofs, source and process identity,
   controller full-gain readiness, C ENABLE/ARM and GO proofs remain prerequisites.
   The isolated producer requires four target readers. Discovery alone is not
   delivery or hardware readiness.
2. `MovingUnloadTrigger` consumes current observer-arrival times, acquisition
   times and original absolute-position packets. It requires prior B geometric
   proximity within two compact position bins of the selected mapped face. In
   the fixed GO+8 to GO+25.9 window, every axis needs a valid contiguous20 ms
   history containing at least five samples and spanning at least15 ms. A/B
   must move inward by at least one bin, C by one bin in the opposite direction,
   and B must have cleared the face by at least two bins. These are geometric
   witnesses, not measured contact force or calibrated surface stiffness.
3. The parent latches the **first** event and immediately sends
   `RELEASE <event_arrival_clock>\n`. The producer accepts only a finite decimal
   timestamp in that window, not in the future and at most4 ms old. It stops
   publishing trajectory targets and sends exactly one source-scoped NEUTRAL.
   Every failure, EOF, ABORT and no-event deadline also neutralizes, with a
   failure result. A timeout cannot become a stationary-release pass.
4. Both supervisors must independently verify the selected event's packet
   identities, causal availability, source and phases. Observer callbacks must
   not substitute recorder timestamps for their own arrival times. Integration
   must not wait for a phase-handshake ACK before dispatching withdrawal; such
   waiting could consume the original4 ms deadline. Late or absent independent
   proof triggers the existing failure/STOP path, not a delayed release retry.
5. Relative to the accepted event, independently prove the matching source
   withdrawal request/reply and actual first raw zero within4 ms. Keep the
   existing narrowly bounded mixed-acquisition transition handling. Rebind its
   clock origin explicitly to this event; never reuse a GO+26 boundary, broaden
   its tolerance, or waive native torque checks in transition.
6. Preserve at least100 ms actual zero output, then a uniquely matched C DISABLE,
   at least5 s with A/B closed loop after both independent C-off proofs, and
   at least2 s fresh matched ABC-disabled evidence. Preserve the original32 s
   ACTIVE,35 s stop,40 s total and46 s process ceilings. These are outer limits;
   variable completion never extends them. Exact relative C-off submission and
   reply deadlines must be specified/tested before integration admission.
7. Variable-end auditing must use the actual selected event, last trajectory
   target, first raw zero and matched C-off. Legacy26 s duration, exact command
   counts and fixed-end audits are incompatible. Verify every pre-event target
   against the reanchored plan, continuous sequence, no target after withdrawal,
   native tuples and all original raw safety gates.
8. Report the unchanged release score from first raw zero, strictly pre-zero
   20/50/100/200 ms motion witnesses and contact/load/clearance evidence separately.
   A detector event alone is not a moving-release pass: motion may stop during
   dispatch latency, in which case the actual pre-zero witness fails.

## What is verified so far

- The Python detector's first event exactly matches an independently implemented
  causal scan of all six saved contact records; boundary/error tests pass.
- A separate producer was generated from the frozen four-reader implementation.
  The original plan parser and218 input-gate checks pass. PROBE/CHECK semantics,
  partial input, duplicate/invalid/late commands and mandatory finite end are
  covered. Normal fixed-duration production binaries are unchanged.
- Six isolated DDS cases with separate fake-reader processes pass: release,
  early trigger, stale trigger, missing event, EOF and one missing reader. Each
  sends one source NEUTRAL and no later target; failures remain failures. No
  ENABLE/DISABLE, register or CAN operation is used by those tests.

Still required: exact finite supervisor state transitions, independent monitor
integration and negative tests, variable-end physical model, raw auditor,
current geometry/plan/model admission, then a single bounded real diagnostic.
Saved-history and fake-DDS results do not qualify physical withdrawal timing,
torque, contact, surface stiffness or overall usability.
