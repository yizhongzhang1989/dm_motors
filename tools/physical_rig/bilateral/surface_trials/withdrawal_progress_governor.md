# Withdrawal progress governor: software candidate

This component has **no hardware admission**. It generates prospective C-loader requests during withdrawal; it does not change A/B control, source P/D gains, force/speed/thermal guards, or usability criteria. Current hardware remains on the original static source.

`withdrawal_progress_governor.hpp` is a pure C++17 kernel. `test_withdrawal_progress_governor.cpp` tests it without ROS or CAN. `replay_withdrawal_progress.cpp` reads saved observations from stdin and writes generated requests to stdout; it cannot send motor commands.

## Request generation

Before 15.5 seconds, retain the original exact loading and hold plan. At each new 500 Hz withdrawal index, compute the original nominal distance available since the last committed index. Select a fraction between zero and one of that increment. Lost distance is never banked for later acceleration. Position uses the original native anchor, clearance, displacement formula, ties-to-even rounding and code-center representation. Requested velocity is the selected continuous increment divided by the elapsed grid time. The derivative of the quantized position staircase is not claimed to equal that continuous velocity.

The kernel enumerates the possible position-code intervals and finds the largest feasible progress fraction within each interval. It uses the unchanged signed source bound at the largest representable feedback age below 6 ms. This reserves the remaining feedback-validity interval for computation and publication. It also reports the bound at the actual observation age. Both use the original 0.70 N·m rule and uncertainty box.

`preview(input)` does not advance state. `commit(input, proposal)` rechecks the exact proposal and advances only after successful publication. An uncommitted preview consumes no progress. The caller must pass the original immutable preview input to `commit`; a final guard at a later time is separate evidence. `withdraw()` is terminal. There is no request at or after 26 seconds and no extension of the endpoint to make up lost distance.

Malformed, hot, disabled, stale, future, wrong-epoch or inconsistent reused feedback is rejected. Backward/duplicate committed indexes, backward clocks and gaps greater than three grid ticks are rejected. If even holding the preceding reference is infeasible, the kernel refuses; it cannot jump backward to manufacture an admissible request. The constructor's broad historical clearance domain supports offline replay only. A future physical bundle must bind its own fresh, narrower entry domain.

## Evidence from phase1114

The final tests pass with warnings treated as errors, and with AddressSanitizer/UndefinedBehaviorSanitizer. They cover 5,250 nominal samples, preview/commit and endpoint behavior, refusal of an infeasible position jump, a gradual constrained trajectory, and 3,000 randomized cases. Of those random cases, 1,532 deliberately contain feedback older than the committed observation and are rejected for chronology; the remaining 1,468 are checked against 1,469,468 independently enumerated progress fractions. Both current-age and publication-horizon uncertainty corners are checked.

| Saved trial | Available withdrawal observations | Selected | Limited samples | Lost progress at last selection | Scope |
| --- | ---: | ---: | ---: | ---: | --- |
| AB652 | 5,242 | 5,242 | 22 | 0.116267 mrad | Full original normal record |
| AB653 | 2,031 | 2,031 | 0 | 0 | Original near-face-speed fault prefix only |
| AB654 | 2,668 | 2,594 | 15 | 0.063910 mrad | Refused at index10344 / 20.688 s; remaining73 not selected |
| AB655 | 5,249 | 5,249 | 138 | 1.753220 mrad | Full original normal record |

These are requests computed against fixed historical plant observations. They are not new physical responses. All-four-record feasibility is **false**. In AB654, the minimum allowed request is the unchanged preceding position with zero velocity: its actual-age bound is 0.676022, but its 6 ms horizon bound is 0.709107. Positive progress only increases that bound. The refusal is correct, and neither the earlier real fault nor the 73 unselected inputs is erased.

The first pointwise revision had 48 constrained requests with essentially zero remaining age margin. Its results are superseded for publication use, with the sources and failed test attempts preserved in the phase directory. The horizon correction is stricter; it does not change the safety threshold. One offline AB655 timing run measured a maximum 26.267 µs for preview plus commit. This is not a source-process deadline guarantee.

## Required integration before hardware

1. Fork the pinned source implementation into an isolated software build. Keep disabled PROBE/ARM and pre15.5s plan requests exact. Bind the governor at the original GO to the plan, anchor, clearance, bus epoch and original start time. The existing physical/current-source ownership checks remain mandatory.
2. Keep the existing raw-feedback drain and all bus/state/token/temperature checks. Freeze the selected raw frame, compute the proposal, then apply the original force/freshness check to that same frame at the actual prepublication time. A frame-age crossing, new invalid state, original retry-budget expiry or endpoint crossing must prevent publication. Do not reuse the planning age as a reported measured age. Commit only after publication succeeds. The existing source-scoped NEUTRAL and independent STOP still own termination.
3. Add a bounded decision receipt for each governed request: bound trial/source/kernel/plan identities, sequence, grid index, GO, original preview time, raw epoch/frame timestamp/bytes, previous committed revision/progress, selected progress and target, encoded tuple, planning bound, actual prepublication check, and publication/commit evidence. Bind records to independently captured raw feedback and actual targets/TX. A source's unverified claim is insufficient.
4. Replace only the withdrawal branch of strict membership validation. Current `c26_base.py` calls static `target_allowed` and `wire_allowed`; it will correctly reject this candidate. Parent and independent monitor must independently verify exact receipts and state progression before accepting their target/code sets. Missing, forged, reordered or mismatched evidence must retain a finite failure path. Do not replace static membership with an unchecked rectangle or accept all values below the torque limit.
5. Account for callback reordering with bounded evidence collection under the original deadlines. Preserve native/source/request identity, broker endpoint/zero/FD proof, fixed26s termination, and both real five-second recovery origins. The recorder must save the full receipt stream and final qualification must prove no gaps, duplicates, truncation or changed schema. Current raw/typed feedback, output81 and actual A/B parameter readback remain required.
6. Exercise the actual forked source and receipt consumers in an isolated nonphysical domain before any physical bundle: normal endpoint, constrained progress, infeasible hold, stale or altered raw input, missing/forged receipt, ABORT/EOF, and final publication deadline. Preserve every failed attempt and process exit. Do not start a controller or use the real bus in this software phase.

The source, parent, monitor, recorder and START/admission copies have **not** been changed or qualified for this input. The reusable `qualified_cycle` runner itself remains unchanged. Successful source integration would still not prove following, light hand effort, physical stiffness/damping range, moving release, repeats or thermal usability.
