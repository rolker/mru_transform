---
issue: 55
---

# Issue #55 — /odom pose can lag its stamp by one navigation period

## Issue Review
**Status**: complete
**When**: 2026-12-03 16:54 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)

**Issue**: #55

### Scope Assessment

**Well-scoped?** Yes. One function (`MRUTransform::updateVelocity`, `mru_transform/src/mru_transform.cpp`) plus one new gtest. The state fields live in `mru_transform.hpp`.
**Right repo?** Yes, the defect is in rolker/mru_transform.
**Serves**: none (the project keeps no goals document). It is a correctness fix for `/odom` consumers (Nav2, CAMP, logs), part of rolker/unh_marine_autonomy#415.
**Design picture?** No change. The project has no design document, and `/odom` keeps its meaning (pose valid at its stamp).
**Dependencies**: none. The fix must build on Jazzy as well as Rolling. Deadpool backports it.

**What the code does.** `updatePosition` and `updateOrientation` store `latest_*` under `state_mu_`. `updateVelocity` is the only place that publishes `/odom`. It takes pose, orientation and angular velocity from those stored samples and stamps the message with the velocity stamp. The lag follows from this and does not depend on the clock. If velocity is processed before that cycle's position or orientation, the previous cycle's pose goes out under the new stamp.

**Option check.**
- "Pose from the TF buffer at the velocity stamp" is the weaker option as written.
  - When velocity arrives first, the buffer has no pose at that stamp yet. `lookupTransform` at the stamp fails with an extrapolation error. A fall back to the latest transform reproduces the bug in exactly the failing case. The existing twist-rotation lookup already does that fallback, but it is harmless there because that frame is quasi-static.
  - It also needs map->base_link composed from three broadcast pieces, and the odom pose is published in `odom_frame_`, not `map`. Check which frame the stored position is in before choosing it.
- "Samples matched by stamp" is the better option. Keep a short, bounded history of (stamp, position) and (stamp, orientation, angular) samples. Choose the sample at or nearest the velocity stamp, and interpolate only if that is already cheap. It needs no TF and no new dependency, and the same code builds on both distros.
- A velocity-first arrival still has no matching pose yet. The fix has to decide between (a) deferring the publish until the matching pose arrives, i.e. publishing from whichever callback completes the set, and (b) publishing with the nearest older sample and marking that in the covariance or the log. (a) is the only choice that makes the stamp true. It changes the publish rate when sensors run at different rates, so the stamp-matching tolerance (what counts as "the same cycle") needs to be a parameter or a stated constant.

### Principle Alignment

| Principle | Status | Notes |
|---|---|---|
| Smallest change that builds on both distros (port rule) | Watch | Prefer the stamp-matched history in plain C++ and `std::` containers, with no TF API differences between Jazzy and Rolling. |
| Test what changes behaviour | Action needed | The issue asks for a test that feeds the three streams in both orders. Existing `test_twist_rotation.cpp` only covers the covariance helper, so a new node-level test is needed (`test_odom_stamp_alignment`, registered in `mru_transform/CMakeLists.txt` the way `test_map_origin` is). The test must fail on the current code. |
| Only what's needed | Watch | Keep the fix inside `updateVelocity` and the stored state. Do not restructure the three callbacks. |

### ADR Applicability

| ADR | Triggered | Notes |
|---|---|---|
| ADR-0013 (progress timeline) | Yes | This review is the Issue Review entry in `.agent/work-plans/issue-55/progress.md`. |
| Others | No | No workspace infrastructure is touched. |

### Consequences

- Behaviour on the boats changes: `/odom` rate and latency may change under option (a). Say so in the PR description.
- `mru_transform/README.md` should state how `/odom` pose is matched to its stamp, if it describes odometry at all.

### Recommendations

- Take the stamp-matched history option, not the TF-at-stamp option, and decide the velocity-first case explicitly (defer and publish when the matching pose arrives, or publish with the nearest sample). Record that decision in the work plan.
- Make the test drive `updatePosition`, `updateOrientation` and `updateVelocity` in all six orders with distinct stamps and poses, and assert every published `/odom` pose equals the sample whose stamp matches. Include a case with different sensor rates.
- Keep the fix within the `updateVelocity` publish path and the `latest_*` state in `mru_transform.hpp`, build it on Rolling, and check by reading that nothing in it is Rolling-only so deadpool can backport it.

### Actions
- [ ] The issue asks for a test that feeds the three streams in both orders. Existing `test_twist_rotation.cpp` only covers the covariance helper, so a new node-level test is needed (`test_odom_stamp_alignment`, registered in `mru_transform/CMakeLists.txt` the way `test_map_origin` is). The test must fail on the current code.
- [ ] Take the stamp-matched history option, not the TF-at-stamp option, and decide the velocity-first case explicitly (defer and publish when the matching pose arrives, or publish with the nearest sample). Record that decision in the work plan.
- [ ] Make the test drive `updatePosition`, `updateOrientation` and `updateVelocity` in all six orders with distinct stamps and poses, and assert every published `/odom` pose equals the sample whose stamp matches. Include a case with different sensor rates.
- [ ] Keep the fix within the `updateVelocity` publish path and the `latest_*` state in `mru_transform.hpp`, build it on Rolling, and check by reading that nothing in it is Rolling-only so deadpool can backport it.

## Checkpoint
**Status**: complete
**When**: 2026-12-03 16:54 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: the actions are the plan's to settle; scope unchanged. Host direction for the plan, listed for the owner's veto: in the velocity-first case, hold the odometry until the pose for that stamp arrives (bounded wait, one message per velocity, so the /odom rate is unchanged), because publishing the nearest older sample is the defect itself; state the stamp-match tolerance and what happens when no matching pose ever arrives)
**After**: issue-actions
**Decision**: proceed

## Plan Authored
**Status**: complete
**When**: 2026-12-03 16:55 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Plan**: `.agent/work-plans/issue-55/plan.md` at `96caee1`

Stamp-matched bounded history per stream in plain C++. In the velocity-first case the odometry is held until the pose for its stamp arrives (match within `odom_match_tolerance` 0.05 s, wait at most `odom_max_wait` 0.25 s, queue of 8), one `/odom` per velocity, rate unchanged. If no matching pose arrives the odometry is dropped with a throttled WARN, because publishing an older pose under a fresh stamp is the defect. A new six-order node-level gtest and an `asv_sim_loop_check` re-run verify it. Owner veto points are listed under Open Questions in the plan.

## Plan Review
**Status**: complete
**When**: 2026-12-03 16:57 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: needs-work

**Issue**: #55 — /odom pose can lag its stamp by one navigation period
**Plan**: `.agent/work-plans/issue-55/plan.md` at `96caee1`
**Branch**: `feature/issue-55`

Repository: rolker/mru_transform. No PR yet; reviewed in the PR-less form from the issue worktree.

### Evaluation

| Dimension | Verdict | Notes |
|---|---|---|
| Scope | Good | Six files, one component, single PR. |
| Issue alignment | Good | Takes the stamp-matched history, decides the velocity-first case (hold), six-order test that must fail on current code, different-rate case. Covers every Issue Review action. Serves: "none (the project keeps no goals document); correctness of `/odom` for consumers, part of rolker/unh_marine_autonomy#415", which is acceptable for a project with no goals document. |
| File targeting | Good | Header, new helper, cpp, test, CMake, README. |
| Consequences | Concern | The "drop when no pose matches within 0.05 s" rule is checked only against the simulator. Real platform feeds (below) include orientation streams that are slower than or out of phase with velocity, and per-stream failover that can mix sources with different clocks. The "no orientation or position source means no `/odom`" side effect is not checked against the platform configs. |
| Principle alignment | Needs work | "A change includes its consequences": the field configurations are the consequence that matters, and the plan leaves them as an open question. Test plan is good. |
| ADR compliance | Good | ADR-0013 only. |
| ROS conventions | Good | REP-105 frames unchanged; parameters read once and validated like the map-origin parameters. |

### How mru_transform is fed on the real boats (checked)

- **ben** (`ben_project11/config/ben.yaml`): `posmv` primary, `oem` fallback. The posmv driver (rolker/posmv `posmv_node.py`) publishes position, orientation and velocity from one group-1 record with the same `now` stamp, so stamps match exactly. The `oem` driver was not found on this machine, so its stamps are unverified.
- **bizzyboat** (`unh_echoboats_project11/bizzyboat_project11/config/bizzyboat.yaml`, actively deployed): FCU primary. Orientation is `mavros/imu/data`, about 10 Hz according to that file. Position is `mavros/global_position/global_ellipsoidal` (from GLOBAL_POSITION_INT) and velocity is `mavros/local_position/velocity_body` (from LOCAL_POSITION_NED). These are three MAVLink messages with their own stamps. The attitude stream's phase relative to velocity is arbitrary, so the nearest 10 Hz orientation sample can be up to about 0.05 s from the velocity stamp, which is exactly the proposed tolerance. Depending on phase and jitter, a large share of odometry could be dropped, and the share can persist. The SBG fallback runs at 50 Hz with `time_reference: ros`, so it is fine on its own.
- **seafloor echoboat** (`echoboat_project11/config/echo.yaml`): mavros with `timesync_rate: 0.0`, so stamps are receipt times. `raw/fix` and `raw/gps_vel` come from one GPS_RAW_INT message and share a stamp. `imu/data` stamps are independent, at whatever ATTITUDE rate the FCU streams. At 4 to 10 Hz, many velocities would have no orientation within 0.05 s.
- **lr30** (`lr30_project11`): SBG NMEA over UDP, through `nmea_relay` and `nmea_topic_driver`. The sentences are stamped on receipt, so fix, vel and orientation share an epoch only when their sentences come at the same rate. The rates are set on the device and are unknown here.
- **mobile_lab** (`molab_hardware/config/molab.yaml`): `gps` (nmea fix, heading and vel), with `ais` as fallback. AIS-derived samples are slow and irregular.
- **Failover is per stream.** `NavigationSensors::updateLatest` runs once each for position, orientation and velocity, so after a partial dropout, position or orientation can come from a different device (different clock and rate) than velocity. Examples are posmv and oem on ben, and FCU and SBG on bizzy. Under a strict 0.05 s match, `/odom` can vanish for as long as the mixed state lasts, and that is exactly the degraded situation where it matters most.
- **Simulation**: asv_sim uses one `nav` source. VRX wamv uses a Gazebo IMU (fast) plus GPS fix and velocity from one sensor. Both are fine.

### Findings

1. **[Consequences, must-fix]** A fixed 0.05 s tolerance with drop-on-miss would drop a large and possibly persistent share of `/odom` on bizzyboat's FCU configuration, and likely on the echoboat's. On both, orientation is an independent stream at 10 Hz or less, out of phase with velocity, so its nearest sample is regularly about half a period away. It would also drop `/odom` whenever per-stream failover mixes devices. The plan has to keep `/odom` working there. Options, for the planner to choose and justify:
   - (a) Hold only until a sample at or after the velocity stamp has arrived on each stream. Then publish with the nearest one, or interpolate between the two that bracket the stamp (cheap for position; slerp for orientation). This removes the defect, which is an older sample used when a newer one was coming, without a tolerance that depends on rates.
   - (b) Make the tolerance per configuration, documented as "at least half the slowest pose stream's period plus jitter", and set it in each platform config.
   - (c) After `odom_max_wait`, fall back to the nearest sample and flag it (WARN, and inflated pose covariance) instead of dropping.

   Whichever is chosen, the README and PR must state how a slower orientation stream and a failover mix behave.
2. **[Consequences]** "No orientation (or position) source → no `/odom`". Every platform config checked declares all three topics, so no current boat loses `/odom` outright. But a stream can be absent at runtime: the topic is not advertised (`subscribeCheck` keeps polling), the GPS sends no HDT for `sensors/gps/heading` on molab, or a source dies with no fallback. Today `/odom` continues with an identity or zero pose there; after the change it stops, and Nav2 and `sea_surface_estimator` stop with it. Decide this explicitly (at least a throttled WARN naming the missing stream, which the plan has) and list it in the PR's behaviour-change note for deadpool and the field.
3. **[Consequences]** Rate claim: "one `/odom` per accepted velocity, rate unchanged" holds only when matching succeeds. Under finding 1 it does not on some boats. Add a test case with orientation at the same rate as velocity but offset by about half a period plus jitter (the bizzyboat shape), and one where position and orientation come from a source with a constant clock offset (the failover shape). Assert `/odom` keeps its rate and every pose is the sample nearest its stamp.
4. **[Principle alignment]** The open question "whether any boat has a source whose stamps differ by more than 0.05 s" is answered above (yes, likely bizzyboat FCU and echoboat). Move it from Open Questions into the approach. Also note that ben's `oem` driver and lr30's NMEA sentence rates are unverified; deadpool or the field can check them in a bag (`ros2 topic delay`, or comparing header stamps).
5. **[Approach detail]** When a velocity is held, match on the *nearest* sample. Do not take the first in-tolerance sample that arrives: an older in-tolerance sample can be present while a nearer one is still in flight. Option (a) in finding 1 handles this naturally.

### Summary

The structure is sound: stamp-matched history in plain C++, held velocities, and a six-order test. But the drop-on-miss rule with a fixed 0.05 s tolerance was sized on the simulator, where all three streams share one stamp. On the FCU-fed boats (bizzyboat, echoboat), orientation is an independent stream at 10 Hz or less, and per-stream failover can mix device clocks, so real `/odom` could lose a large, persistent share of messages. Rework the miss handling so `/odom` keeps its rate there before implementing.

### Recommended Actions

- [ ] Replace the fixed-tolerance drop rule with one that keeps `/odom` on slow or out-of-phase orientation and on mixed-source failover (bracket-then-nearest/interpolate, per-config tolerance, or nearest-with-flag after `odom_max_wait`); justify the choice against the configurations listed above.
- [ ] Add test cases: orientation at the same rate as velocity but offset by about half a period with jitter, and a constant clock offset between pose and velocity sources; assert the rate is kept and the nearest sample is used.
- [ ] Choose the nearest sample, not the first in-tolerance arrival, for a held velocity.
- [ ] State the missing-stream behaviour (no `/odom` vs identity pose) explicitly in the plan, README and PR behaviour note, naming `sea_surface_estimator` and Nav2 as affected consumers.
- [ ] Move the "stamps differ by more than 0.05 s" open question into the approach with the findings above, and list the unverified feeds (ben `oem`, lr30 NMEA rates) for a bag check.

## Checkpoint
**Status**: complete
**When**: 2026-12-03 17:09 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: the plan review's must-fix stands; the host's earlier hold-then-drop direction is withdrawn. Direction for the revision, listed for the owner's veto: /odom keeps one message per velocity on every boat. Hold a velocity until position and orientation each have a sample at or after its stamp (bounded wait), then use the nearest sample to the stamp (or interpolate, planner's call with reason); after the wait, publish with the nearest sample and a throttled warning, never drop. A missing stream at runtime keeps today's behaviour (publish with what exists), stated in the README. Add the review's two tests (half-period orientation offset with jitter; constant clock offset between sources), both asserting the rate is kept)
**After**: plan
**Decision**: revise

## Plan Authored
**Status**: complete
**When**: 2026-12-03 17:10 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Dispatch**: resumed (agent a0ee4cd8b11ef6155, resume 1 of 3)
**Plan**: `.agent/work-plans/issue-55/plan.md` at `6237693`

Revised after Plan Review 4119532 and checkpoint b08e3a1. No fixed tolerance and no drop: a velocity is held (at most `odom_max_wait`, 0.3 s) until position and orientation each have a sample at or after its stamp, then published with the nearest sample (not interpolated, reason in the plan); after the wait or on queue overflow it publishes with the newest older sample and a throttled WARN. A stream that never delivered keeps today's behaviour (no hold, defaults). The field-feed facts (bizzyboat, echoboat, failover clock offsets, unverified feeds) moved into the approach, and the tests add the half-period-offset and constant-clock-offset cases asserting the rate is kept.

## Plan Review
**Status**: complete
**When**: 2026-12-03 17:10 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: needs-work
**Dispatch**: resumed (agent a3ad8bd985bf8037a, resume 1 of 3)

**Issue**: #55 — /odom pose can lag its stamp by one navigation period
**Plan**: `.agent/work-plans/issue-55/plan.md` at `6237693`
**Branch**: `feature/issue-55`

Round 2. This round reads only the entries after Plan Review 4119532: the Checkpoint b08e3a1 (host direction) and the revised plan 6237693 (Plan Authored 81b23e0).

### Evaluation

| Dimension | Verdict | Notes |
|---|---|---|
| Scope | Good | Same six files, single PR. |
| Issue alignment | Good | Follows the Checkpoint direction point by point. Serves line is unchanged and acceptable. |
| File targeting | Good | Unchanged. |
| Consequences | Needs work | The round-1 must-fix is resolved. A new latency cost on slow or stopped pose streams is not stated or bounded well (findings 1 and 2). |
| Principle alignment | Good | Nearest rather than interpolation is justified and its residual error is documented. Prior art is unchanged. |
| ADR compliance | Good | ADR-0013 only. |
| ROS conventions | Good | Read-once validated parameter; REP-105 frames unchanged. |

### Round-1 must-fix: resolved

- **bizzyboat FCU** (10 Hz attitude out of phase): with no tolerance, the nearest sample is chosen once a sample at or after the stamp exists. The wait is at most one attitude period (about 0.1 s), and nothing is dropped.
- **echoboat** (4 to 10 Hz `imu/data`, receipt stamps): the wait is at most 0.25 s, within the 0.3 s bound, and nothing is dropped.
- **Per-stream failover and clock offset**: the message is never dropped. If the pose clock runs ahead of velocity, the velocity is ready at once. If it lags, the wait ends after 0.3 s and the newest sample is used with a WARN. Either way the rate is kept.
- The nearest-not-first rule (round-1 finding 5) is adopted and has its own test.

### Findings

1. **[Consequences] A slow pose stream adds latency to every `/odom` and warns continuously.**
   - The hold lasts until each stream has a sample at or after the velocity stamp. With a 1 Hz stream, for example an NMEA heading on molab or lr30 (unverified rates), almost every velocity waits the full 0.3 s and is then force-published with the older sample and the "after the wait" WARN.
   - The result is today's pose plus 0.3 s of latency on the twist the Nav2 controller reads, with a throttled WARN forever in a normal configuration.
   - At 4 Hz, the echoboat case, every message is delayed by up to 0.25 s, about 0.125 s on average.
   - The plan's latency note ("can be held up to 0.3 s") does not say the hold is in steady state on boats like these.
   - Suggested resolution, the planner's call: do not hold for a stream whose observed period is longer than `odom_max_wait`. Estimate the period from its history; at 1 Hz the wait cannot gain anything, so publish with the nearest sample at once. Make the timeout message DEBUG, or a one-time INFO, for a stream that is merely slow, and keep WARN for a stream that has stopped (finding 2).
   - State in the README and the PR: the added latency is up to one period of the slowest pose stream, capped at `odom_max_wait`.
2. **[Consequences] A stopped stream adds 0.3 s to every `/odom` indefinitely.**
   - When a stream stops and no fallback takes over, for example the FCU attitude on bizzyboat dies while position and velocity continue, `NavigationSensors` simply stops calling `updateOrientation`. The plan's "never delivered" exemption does not apply, because the stream delivered before.
   - Every velocity then waits the full 0.3 s and reuses the newest sample, so 0.3 s of latency is added for as long as the stream is out.
   - Suggested resolution: treat a stream whose newest sample is older than about `sensor_timeout` (already a parameter, default 1 s) as absent. Publish at once with the newest value, as today, with a throttled WARN that it is stale.
3. **[Tests] Add cases for the two findings above, and for timing:**
   - A 1 Hz orientation stream: `/odom` is not delayed by 0.3 s per message after the rule settles, and the rate is kept.
   - A stopped stream: after the stale threshold, velocities publish without the hold.
   - Clock offset in both signs, including an offset larger than `odom_max_wait`: latency stays within the bound.
   - The wait and staleness need a controllable node clock (sim time / `/clock`, as `test_map_origin` does), or the suite sleeps for real.
4. **[Approach detail] History cap.** 64 samples cover only about 0.32 s at the 200 Hz rate SBG `imu/data` can reach (bizzyboat `sbg_ellipse_d.yaml`: `log_imu_data: 1`, 200 Hz). That is barely more than the 0.3 s wait plus the "last before the stamp" sample. Cap the history by age (for example 2 × `odom_max_wait`, or `sensor_timeout`) rather than by count, or size it for 200 Hz. Memory is no concern: a 32-deep queue of `Odometry` is about 25 KB.
5. **[Minor]** Messages are published after unlocking. Under a MultiThreadedExecutor, two callbacks can then publish their batches in interleaved order. Publish under a separate publish mutex, or note that the node runs single-threaded.

### Summary

The must-fix from round 1 is resolved: no tolerance, nearest sample, never dropped, and the rate is kept on bizzyboat, echoboat and mixed-source failover. Two latency costs are left open. A pose stream slower than about 3 Hz, and a stream that stopped with no fallback, each add up to 0.3 s to every `/odom` with a constant WARN. Both have small fixes: skip the hold for slow or stale streams, and use separate log levels. Add tests for each. After that the plan is ready.

### Recommended Actions

- [ ] Skip the hold for a stream whose observed period exceeds `odom_max_wait`. Use the nearest sample at once, and log at DEBUG or once at INFO, not as a continuous WARN.
- [ ] Treat a stream whose newest sample is older than `sensor_timeout` as absent. Publish at once with the newest value and a throttled stale WARN.
- [ ] Add tests for a 1 Hz stream, a stopped stream, and clock offset in both signs (including one beyond `odom_max_wait`), with a controllable clock.
- [ ] Cap the histories by age, or size them for 200 Hz orientation.
- [ ] State the steady-state latency (up to the slowest pose stream's period, capped at `odom_max_wait`) in the README and the PR.

## Checkpoint
**Status**: complete
**When**: 2026-12-03 17:11 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: round-1 must-fix resolved; take the round-2 review's latency fixes, the history cap by age, its missing tests with a controllable clock, and the publish-order note. Second host revise in a row: the next plan checkpoint answer, if not proceed, is the owner's)
**After**: plan
**Decision**: revise

## Plan Authored
**Status**: complete
**When**: 2026-12-03 17:11 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Dispatch**: resumed (agent a0ee4cd8b11ef6155, resume 2 of 3)
**Plan**: `.agent/work-plans/issue-55/plan.md` at `5332a14`

Round-2 revision: a velocity is not held for a stream that is never-delivered, slow (observed period above `odom_max_wait`, DEBUG only) or stale (newest sample received more than `sensor_timeout` ago, throttled WARN); histories are capped by age (2 x `odom_max_wait`), not count; publish order is kept by a dedicated `publish_mu_`; tests run on a controllable clock and add the 1 Hz, stopped-stream, both-sign clock-offset (also beyond the wait), 200 Hz and order cases; per-boat expected latency is stated for the README and PR.

## Plan Review
**Status**: complete
**When**: 2026-12-03 17:12 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: ready
**Dispatch**: resumed (agent a3ad8bd985bf8037a, resume 2 of 3)

**Issue**: #55 — /odom pose can lag its stamp by one navigation period
**Plan**: `.agent/work-plans/issue-55/plan.md` at `5332a14`
**Branch**: `feature/issue-55`

Round 3. A narrow check of the round-2 actions (Plan Review fe6ac9b) against the revision, plan 5332a14 (Plan Authored 3291830). Entries before fe6ac9b were not re-read.

### Evaluation

| Dimension | Verdict | Notes |
|---|---|---|
| Scope | Good | Unchanged. |
| Issue alignment | Good | Every round-2 action is addressed. |
| File targeting | Good | Unchanged. |
| Consequences | Good | Steady-state latency is stated per boat. Slow and stale streams are not held. |
| Principle alignment | Good | No new parameter; reuses `sensor_timeout`. Tests are on a controllable clock. |
| ADR compliance | Good | ADR-0013 only. |
| ROS conventions | Good | Read-once parameter, sim-time-aware clocks. |

### Round-2 actions checked

1. **Slow stream** (median of the last 8 stamp gaps > `odom_max_wait`): met. A 1 Hz stream is not held and logs at DEBUG only. The median resists jitter and the occasional dropped sample.
2. **Stale stream** (newest receipt older than `sensor_timeout` on the node clock): met. Using receipt time rather than the stamp means a source clock offset cannot make a live stream look stale. It reads the existing parameter that `NavigationSensors` declares, and adds none.
3. **Age-capped history** (0.6 s behind the newest, at least two kept): met. It holds about 120 samples at 200 Hz and still keeps the sample before the stamp at 1 Hz.
4. **Tests**: met. They run on sim time with no sleeps. They cover a 1 Hz stream with no hold and no WARN, a stopped stream before and after `sensor_timeout`, clock offset in both directions (both less and more than the wait), 200 Hz orientation, and publish order.
5. **Lock order**: no deadlock. `publish_mu_` is taken only in `publishReady()`, always before `state_mu_`. No path takes `state_mu_` and then `publish_mu_`: the callbacks release `state_mu_` after pushing their sample, before they call `publishReady()`, and `resetMapFrameService` and `shouldWarnFarFromOrigin` take `state_mu_` alone. `odom_pub_->publish` does not call subscriber callbacks synchronously, so publishing while holding `publish_mu_` cannot re-enter. Building and publishing each batch is serialized, so batches cannot interleave.

### Notes for implementation (non-blocking)

- Before 8 gaps have been seen (the first about 8 s of a 1 Hz stream), the slow rule has no median. Those messages are held up to 0.3 s and can raise the after-the-wait WARN. Either use the median of the gaps seen so far (two or more), or accept this startup transient and say so in the README.
- A velocity whose stamp is older than one already published (out-of-order delivery, or a failover to a velocity source with a lagging clock) will publish after a newer stamp. Ordering is kept within the queue, not across this case. A one-line README note is enough.
- After a failover, the stamp gaps can mix two sources' clocks in one history, which can skew the median for up to 8 samples. This is harmless: the effect is at most a briefly held or unheld message.

### Summary

All round-2 asks are met, and the lock order is sound. The plan is ready for implementation.

## Checkpoint
**Status**: complete
**When**: 2026-12-03 17:12 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: round-3 plan review approved with no must-fix; its three notes go to the implementer)
**After**: plan
**Decision**: proceed

## Implementation
**Status**: complete
**When**: 2026-12-03 17:27 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Branch**: feature/issue-55 at `44a833f`
**Plan**: `.agent/work-plans/issue-55/plan.md` at `5332a14`; Plan Review `51c399b` notes handled below
**Commits**: 75b44a6 (failing test), 2494d72 (code), 0dd09da (helper tests), 44a833f (README)

- **Code** (2494d72): `odom_matching.hpp` (new, header-only, no ROS): sorted insert, nearest (ties to the earlier), at-or-after, age pruning (2 x `odom_max_wait` behind the newest, at least two kept), lower-median period, `StreamHistory` (slow / stale / warming-up), per-instance `throttleDue`. `MRUTransform`: `latest_*`/`have_*` replaced by position and orientation histories and a stamp-sorted pending queue (32); `publishReady()` under `publish_mu_` then `state_mu_`, batch published after releasing `state_mu_`. Not waited for: never delivered (defaults as before), slow, stale (receipt on the node clock vs `sensor_timeout`, read from the parameter NavigationSensors declares). Expiry and overflow force out everything up to the last expired item, in stamp order. New `odom_max_wait` (0.3 s, finite > 0, read once, runtime set refused). Throttles are per instance (not the per-call-site RCLCPP_*_THROTTLE statics), so a second node in one process is not silenced. Plain std::/rclcpp only; no new TF API.
- **Review note (a), warm-up**: slow is judged from as few as 2 gaps (lower median of up to 8). Until then a slow stream's velocities are held up to the wait as for any stream, and the release logs DEBUG, not WARN. A 1 Hz stream is held for its first ~2 s only, with no WARN (test `SlowOrientationIsNotWaitedForAndNeverWarns`).
- **Review note (b), late velocity**: a velocity stamped older than one already published is published at once with the nearest samples, after the newer one. Nothing already out is reordered. DEBUG log; README states it; test `VelocityOlderThanPublishedGoesOutAtOnce`.
- **Review note (c), failover**: stated in README. After a failover the gap window mixes two sources for up to 8 samples, so "slow" can be misjudged briefly. The effect is at most one message held or not held.
- **Deviation from the plan's test mechanics**: the test sets sim time with `rcl_set_ros_time_override` (the call TimeSource makes on /clock) instead of publishing /clock, and the node uses intra-process comms, so each publish is drained deterministically with no sleeps or discovery waits. The bound is "held ≤ `odom_max_wait` + the gap to the next callback", because there is no timer; README says so, including that velocities held when every stream stops wait for the next sample.
- **Failing test first** (75b44a6, built against the unmodified source from a scratch `git archive`): `[  FAILED  ] 11 tests` (AllSixArrivalOrders, ClockOffset, CompletionsOnOneCallback, DifferentRates, HighRate, NearerSampleArrivingLaterWins, OdomMaxWait, OutOfPhaseOrientation, QueueOverflow, StoppedStream, VelocityOlderThanPublished), `[  PASSED  ] 2 tests` (never-delivered and 1 Hz behaviour, which must not change). Example: `test_odom_stamp_alignment.cpp:268: Failure ... m.pos Which is: 0 / k Which is: 1` (velocity-first publishes the previous cycle's pose). Two test-setup fixes were folded into that commit before the code commit (priming clock, index 0 is identity), and the failure was re-confirmed after them.
- **Rolling build/test**: `colcon build --packages-up-to mru_transform --parallel-workers 4` (interfaces built in the worktree; hosted layers only sourced). No new warnings. `colcon test --packages-select mru_transform`: 119 tests, 0 errors, 0 failures. test_odom_stamp_alignment 13/13, test_odom_matching 7/7, also 3 back-to-back direct runs 13/13.
- **Live check**: the installed simulation layer lacks `asv_sim_loop_check`, so asv_sim, asv_helm and marine_simulation were built from `git archive origin/rolling` (a4e7766, after a read-only fetch) into a scratch overlay, with this mru_transform install sourced last (`ros2 pkg prefix` confirmed). Three runs, ROS_DOMAIN_ID 77, `--noise zero`: all exit 0, all assertions held. Each reported `odom pose vs /tf at the same stamp: 200 samples, {'aligned': 200, 'one_period_late': 0, 'one_period_early': 0, 'other': 0, 'unbracketed': 0}; position error max 0.000 m; yaw error max 0.00 deg`. Before this change: 720 of 1400 late. No processes left; scratch removed.
- **Jazzy**: not built here. The code uses only std:: containers, `rclcpp::Duration::from_seconds`, `Clock::get_clock_mutex`, `rcl_set_ros_time_override` and intra-process comms with the static broadcaster (supported since Iron), all present in Jazzy. deadpool's backport build is the confirmation.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-03 17:33 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**Branch**: feature/issue-55 at `608a77d`
**Base**: origin/rolling
**Depth**: Deep (reason: 9 files, +1568/-41; concurrency and timing change in code running on the vessels)
**Must-fix**: 0 | **Suggestions**: 3
**Round**: 1 | **Ship**: recommended — no must-fix findings; remaining suggestions can be applied or tracked

Specialists: static (cppcheck warning/performance/portability on the changed C++: clean; no compile_commands.json, so no clang-tidy); governance; plan drift (only deviations already recorded in the Implementation entry); Claude adversarial (fresh subagent); lead's own adversarial read. Cross-model: skipped. Codex is not available until after 18:25 local (usage limit) and the handoff said to skip it before then. Verified: Rolling build is up to date; colcon test mru_transform gives 0 errors and 0 failures. Checked and found fine: lock order (publish_mu_ before state_mu_; every other state_mu_ holder releases it before publishReady; the node runs under single-threaded rclcpp::spin); /odom frames, covariance blocks, angular source and identity fallback (unchanged apart from which sample is picked); no timer (held velocities stay only if every stream stops, which the README states); startup, slow and stale classification; no Jazzy-only or Rolling-only API.

### Findings
- [x] (suggestion) The README and the code comment describe a "late velocity / failover to a lagging velocity clock" path that cannot happen in production. selectNavigationSource only adopts a stamp newer than the last one, so every stream reaches update* with strictly increasing stamps, and a lagging source delivers nothing until its clock catches up. Correct the text and keep the branch as a defence. All tests call update* directly, bypassing NavigationSensors, so consider one test through the sensor topics. Locations: `README.md` (Odometry, "Nothing is dropped…"), `mru_transform/src/mru_transform.cpp:618-621`, `mru_transform/test/test_odom_stamp_alignment.cpp:548`
- [x] (suggestion) README: after a pose-stream failover to a device with an offset clock, the stamp match picks a sample measured up to about d earlier or later, capped near 2×odom_max_wait (0.6 s) by pruning. This is consistent with /tf, but it is a change in content, not only latency. Add one sentence. Location: `README.md` (Odometry)
- [x] (suggestion) Under use_sim_time, before the first /clock the node clock reads 0, so odom_max_wait never expires and nothing goes stale. Velocities are then held until the queue bound of 32 (about 3.2 s at 10 Hz), with a WARN that names odom_max_wait. Either treat now==0 as "do not wait" or note it in the README. Location: `mru_transform/src/mru_transform.cpp:552-555`

## Checkpoint
**Status**: complete
**When**: 2026-12-03 17:32 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: approved; the three suggestions are small and #3 is a real startup behaviour under use_sim_time, so fix all three before publishing)
**After**: publish
**Decision**: address

## Implementation
**Status**: complete
**When**: 2026-12-03 17:37 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent a5cb7c0fa1f4ccce8, resume 1 of 3)

**Branch**: feature/issue-55 at `74037a7`
**Addressed**: Local Review (Pre-Push) at `608a77d` (2026-12-03 17:33 -05:00)
**Commits**: 3da985c (tests), 6ec8315 (code), 74037a7 (README)

### Actions
- [x] (suggestion) Late-velocity text corrected. Checked against the source: `selectNavigationSource` passes a sample on only when its stamp is newer than the last one, also across a failover, so a lagging velocity clock delivers nothing until it catches up. The code comment and README now say so. The branch stays, as a defence for direct `update*` calls. New test `VelocityOlderThanTheLastIsNotPassedOnThroughTheTopics` publishes on the sensor topics through NavigationSensors: velocity before pose still gets the pose of its stamp, and an older velocity produces no /odom. It passes on the previous code too, as it pins upstream behaviour — `mru_transform/src/mru_transform.cpp` (publishReady), `README.md` Odometry, `mru_transform/test/test_odom_stamp_alignment.cpp` (6ec8315, 74037a7, 3da985c)
- [x] (suggestion) README sentence added: after a pose-stream failover to a clock offset by d, the matched sample was measured up to about d earlier or later. That changes content, not only latency. It stays consistent with /tf, and the history caps it at about 0.6 s — `README.md` Odometry (74037a7)
- [x] (suggestion) Node clock 0 (use_sim_time before the first /clock): nothing waits and nothing is logged. A receipt at 0 is not recorded (`StreamHistory::add`), so streams do not look stale when the clock starts. Test `ClockNotYetSetDoesNotWait` failed on the previous code ("held while the node clock read 0", the only failure of 15). README "Clock not yet set" paragraph added — `mru_transform/src/mru_transform.cpp` (publishReady), `mru_transform/include/mru_transform/odom_matching.hpp` (3da985c, 6ec8315, 74037a7)

Verification (Rolling, hosted layers only sourced): `colcon build/test --packages-select mru_transform --parallel-workers 4` gave 121 tests, 0 errors, 0 failures (test_odom_stamp_alignment 15/15, test_odom_matching 7/7). No new warnings. One live `asv_sim_loop_check --noise zero` run, ROS_DOMAIN_ID 77, against this install (asv_sim, asv_helm and marine_simulation from origin/rolling a4e7766 in a scratch overlay): exit 0, all checks held, odom vs /tf `200 samples, aligned 200, one_period_late 0, one_period_early 0, other 0`. No processes left; scratch removed. Not pushed.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-03 17:38 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved
**Dispatch**: resumed (agent ab130f828b9719368, resume 1 of 3)

**Branch**: feature/issue-55 at `f32e901`
**Base**: origin/rolling
**Depth**: Deep (reason: narrow re-review per handoff: round 1's three suggestions against the fix diff since aba5df1, commits 3da985c, 6ec8315, 74037a7)
**Must-fix**: 0 | **Suggestions**: 0
**Round**: 2 | **Ship**: recommended — no must-fix findings; all three round-1 suggestions addressed

Cross-model: skipped this round per handoff (the PR's Codex cold read runs after 18:25 separately). Verified: colcon build and test mru_transform pass (121 tests, 0 failures); test_odom_stamp_alignment passes 3 repeated runs (the topic-level test, which relies on a wall timer, did not flake); cppcheck is clean on the changed C++.

Round-1 suggestions, all resolved:
- **Late-path wording**: the README and the code comment now say the late branch is a defence that only a direct update* call can reach. The new topic-level test runs through NavigationSensors and shows an older velocity is dropped upstream, with no /odom and no WARN.
- **Pose failover with an offset clock**: the README sentence is accurate. It says the content changes, not only the latency, that /odom stays consistent with /tf, and that the 0.6 s history caps it.
- **Clock reading 0**: `clock_unset` publishes at once without logging, and `add()` does not record a receipt at 0, so a stream does not look stale once the clock starts. Test ClockNotYetSetDoesNotWait covers it.

Clock jumping back (sim restart, bag loop) is checked and is not a finding. The 0 rule does not cover it: `now - receipt` goes negative, so a held velocity cannot expire. But NavigationSensors already passes on no stamp older than its last one, so after such a restart nothing reaches the matching. That freeze predates #55: the old code published no /odom then either. If stamps keep rising while the clock jumps back, held velocities are still released by the next pose sample at or after their stamp. Only the expiry of a stopped stream is lost, and only until the clock passes the old receipt times.

### Findings
- [ ] No issues found. LGTM.

## Checkpoint
**Status**: complete
**When**: 2026-12-03 17:37 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: round 2 approved with nothing open; the Codex cold read runs at triage, after its usage limit resets at 18:25)
**After**: publish
**Decision**: publish

## Integrated Review
**Status**: complete
**When**: 2026-12-03 18:29 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Reviews-read**: none

**PR**: #56 at `02e334b`
**Sources**: 3 (Codex cold read @ `02e334b`, run with no prior findings; prior local timeline @ `f410130` covering the head through bookkeeping, no open findings; CI rollup)
**Cross-source confirmations**: 0
**CI**: all-pass

Codex flagged five findings as must-fix. Weighed against the code, none breaks the normal path on the boats. Findings 3, 5 and 7 are cheap, real fixes. Finding 1 needs a forward pose-stamp jump of 0.6 s or more inside one wait. Finding 2 mostly predates this PR and needs a design choice. Finding 4 is a false positive.

### Findings
- [x] (should-fix, Codex) `odom_max_wait` validation still accepts finite values that break the nanosecond conversion: 1e-10 s rounds to 0 ns, so every velocity is forced out with a WARN. A value around 5e9 s converts, but `2 * odom_max_wait_` (the prune age) then overflows int64, which is undefined behaviour. Very large values exceed the range of `llround`. Fix: in `validateOdomMaxWait`, require at least 1 ns after rounding and set a sane upper bound, for example 60 s. Add both cases to the unit test. — `mru_transform/src/mru_transform.cpp`
- [x] (should-fix, Codex) If the node clock steps back to a nonzero time (for example, chrony steps the system clock at boot, or /clock goes back), a pending velocity's `receipt` lies in the future. `now - receipt > odom_max_wait_` then cannot fire until the clock catches up, and `stale()` sees a negative age too. A lagging pose stream then holds the queue until it reaches the 32-message bound, which is about 1 to 3 s at nav rates. Fix: count `now < receipt` as expired, or clamp the age at 0 and treat a negative age as a clock reset, as `throttleDue` already does. Do the same for `stale()`. — `mru_transform/src/mru_transform.cpp`, `mru_transform/include/mru_transform/odom_matching.hpp`
- [x] (should-fix, Codex) The README's line about failover, "the effect is at most one message held or not held", overclaims. The lower median over 8 gaps stays on the old source's period for several pose samples, and several velocities can arrive between two pose samples. Fix: say that for up to about 8 pose samples velocities may be held or not held wrongly, without promising a one-message limit. — `README.md`
- [x] (suggestion, Codex) `add()` prunes samples against the stream's newest stamp. If a pose stream jumps forward by 2 x `odom_max_wait` (0.6 s) or more while a velocity waits on the other stream, which is possible on a failover to a source whose clock leads, the sample that matched that velocity exactly is pruned before it publishes. Under the README's failover note, the stamp of a source with a different clock is only comparable up to that offset anyway. Fix if wanted: never prune below the oldest pending velocity's stamp. — `mru_transform/include/mru_transform/odom_matching.hpp`
- [x] (suggestion, Codex) A warm-up DEBUG and the forced-release WARN share the `forced_warned_` throttle slot. A DEBUG at startup, even when DEBUG output is off, can delay the first real WARN by up to 5 s. Fix: give the two severities separate throttle state. — `mru_transform/src/mru_transform.cpp`
- [x] (needs owner decision, Codex) A map reset leaves `position_history_` and pending velocities in the old origin's coordinates. After the next fix re-anchors the map, a velocity stamped nearer an old fix can publish an old-origin position under `odom`. Most of this predates the PR: before it, every velocity between the reset and the next fix carried the old `latest_position_map_`. Clearing the history is not a drop-in fix, because a pending velocity with no position sample would publish 0,0,0. The choice: hold pending velocities until the first new-origin fix, or keep the current behaviour and document it. A manual operator service triggers this, so it can wait for a follow-up issue. — `mru_transform/src/mru_transform.cpp` (deferred: predates this PR (before it every velocity between a reset and the next fix carried the old position); host drafts a follow-up issue for the owner's design choice)

### False positives
- (Codex) "The stale path uses the nearest sample instead of the plan's newest, and the has_after check hides the stale WARN." Each stream reaches the matcher with strictly increasing stamps: `selectNavigationSource` passes a sample only when its stamp is newer than the last one. When a stale stream is behind the velocity, which is the case the plan describes, every sample is older than the stamp, so nearest and newest are the same sample. They differ only when the stream has a sample at or after the stamp. There nearest is the correct stamp match and nothing was waited for, so no stale WARN is owed. The code improves on the plan's wording and changes no behaviour in the case the plan describes.

## Checkpoint
**Status**: complete
**When**: 2026-12-03 18:29 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: address the three should-fix and both optional suggestions in this PR, all small and on code that runs on the boats; the map-reset history item predates the PR and becomes a follow-up issue drafted for the owner, not fixed here)
**After**: findings
**Decision**: address

## Implementation
**Status**: complete
**When**: 2026-12-03 18:34 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent a5cb7c0fa1f4ccce8, resume 2 of 3)

**PR**: #56 at `ed05ede`
**Addressed**: Integrated Review at `02e334b` (2026-12-03 18:29 -05:00)
**Commits**: c44ace0, b7be8ba (tests), 3467bad (code), ed05ede (README)

### Actions
- [x] (should-fix) `odom_max_wait` must be finite and at least 1 ns once rounded (1e-10 s is refused). Above 60 s it is clamped with a WARN naming the requested value and the limit. That keeps `2 * odom_max_wait_` and `llround` in range. Tests: `OdomMaxWaitIsValidatedAndReadOnce` (adds 1e-10) and `OdomMaxWaitAboveTheCapIsClampedWithAWarn` (61, 5e9, 1e300: one WARN each, and it behaves as a 60 s wait) — `mru_transform/src/mru_transform.cpp` (validateOdomMaxWait, constructor), `mru_transform.hpp` (3467bad, c44ace0, b7be8ba)
- [x] (should-fix) Clock stepping back to a nonzero time: a pending receipt in the future counts as expired, and `stale()` treats a receipt in the future as stale. Tests: `ClockSteppingBackDoesNotHoldTheQueue` (node) and `ReceiptInTheFutureIsStale` (helper) — `mru_transform/src/mru_transform.cpp` (publishReady), `odom_matching.hpp` (3467bad, c44ace0)
- [x] (should-fix) README failover wording: the median can stay on the old period for up to about 8 pose samples, and velocities may be held or not held wrongly during that time. There is no one-message promise any more. The README also adds the backward clock step and the odom_max_wait bounds — `README.md` (ed05ede)
- [x] (suggestion) Pruning never drops the last sample at or before the oldest waiting velocity's stamp (`pruneByAge` `keep_from`, `oldestPendingStamp()`). Tests: `ForwardStampJumpKeepsTheSampleAWaitingVelocityNeeds` (a 0.8 s forward orientation jump while a velocity waits on position) and `PruneKeepsTheSampleAtOrBeforeAWaitingStamp` — `odom_matching.hpp`, `mru_transform.cpp` (3467bad, c44ace0)
- [x] (suggestion) Separate throttle slots (`warmup_logged_` for the warm-up DEBUG, `forced_warned_` for the WARN) — `mru_transform/src/mru_transform.cpp` (3467bad)
- [x] (needs owner decision) Map reset leaves the old-origin history — `mru_transform/src/mru_transform.cpp` (deferred: predates this PR; the host drafts a follow-up issue for the owner's design choice, per the Checkpoint)

Tests first: on the previous code (head `74037a7` with these tests), 4 node tests failed (OdomMaxWaitIsValidatedAndReadOnce, OdomMaxWaitAboveTheCapIsClampedWithAWarn, ClockSteppingBackDoesNotHoldTheQueue, ForwardStampJumpKeeps..., the last with "the orientation stamped 100.2 was pruned"). The helper tests need the new `pruneByAge` argument, so c44ace0 alone does not build test_odom_matching. b7be8ba corrects the clamp test's setup (sensor_timeout above the wait) after its first run against the new code. Verification (Rolling, hosted layers only sourced): `colcon build/test --packages-select mru_transform --parallel-workers 4` gave 126 tests, 0 errors, 0 failures (test_odom_stamp_alignment 18/18, test_odom_matching 9/9), with no new warnings. One live `asv_sim_loop_check --noise zero` run, ROS_DOMAIN_ID 77, on this install (asv_sim, asv_helm and marine_simulation from origin/rolling in a scratch overlay): exit 0, all checks held, odom vs /tf `200 samples, aligned 200, one_period_late 0, one_period_early 0, other 0`. No processes left; scratch removed. Not pushed.

## Local Review
**Status**: complete
**When**: 2026-12-03 18:38 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved
**Dispatch**: resumed (agent ab130f828b9719368, resume 2 of 3)

**PR**: #56 at `9800302`
**Depth**: Deep (reason: narrow fix-round check per handoff: the fix diff since f410130 answering Integrated Review 6319e5b, commits c44ace0, b7be8ba, 3467bad, ed05ede)
**Must-fix**: 0 | **Suggestions**: 0

Cross-model: skipped per handoff (the PR's one cold read is done). CI on 9800302 passed on both build-and-test (jazzy) and build-and-test (rolling). Locally: Rolling colcon build/test mru_transform, 126 tests, 0 failures; cppcheck clean.

Each fix checked against its finding:
- **Bounds on odom_max_wait**: values below 0.5 ns, NaN and infinity are refused. Anything above 60 s is clamped with a WARN, so `2 * odom_max_wait_` and `llround` stay in range (1e300 and 5e9 come out at 60 s).
- **Negative age**: it is handled in both places. A pending velocity whose receipt lies in the future counts as expired, and `stale()` is true when `now < last_receipt`. The clock-0 rule still runs first, because `clock_unset` makes every stream ready.
- **Pruning floor**: `pruneByAge` stops popping once `history[1].stamp > keep_from`, so it keeps the last sample at or before the oldest waiting stamp. `keep_from` comes from `oldestPendingStamp()` under state_mu_. Growth is bounded by the wait (60 s at most) and by the 32-velocity queue.
- **Throttles**: `warmup_logged_` and `forced_warned_` are separate, so a warm-up DEBUG can no longer delay the first real WARN.
- **README**: the one-message promise is gone, and the new paragraphs on clock steps and the bounds match the code.
- **Map reset**: `resetMapFrameService` is untouched by this diff, so its behaviour is unchanged. It stays deferred to the follow-up issue.

### Findings
- [ ] No issues found. LGTM.

## Integrated Review
**Status**: complete
**When**: 2026-12-03 18:39 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Reviews-read**: none
**Dispatch**: resumed (agent a5fa2cba351a84dae, resume 1 of 3)

**PR**: #56 at `5c37fda`
**Sources**: 2 (Local Review @ `9800302`, which covers `5c37fda` via bookkeeping: approved, 0 open; CI rollup. The Codex cold read was already triaged in the Integrated Review at `02e334b`. There are no GitHub reviews or comments.)
**Cross-source confirmations**: 0
**CI**: pending

This round reads only the entries newer than the last Integrated Review: the findings Checkpoint, Implementation 2591e82/9800302, and Local Review 5c37fda. The Implementation entry addresses all five actionable findings from that triage. I spot-checked the fix diff:
- `odom_max_wait` is bounded: at least 1 ns once rounded, and above 60 s it is clamped with a WARN.
- A receipt in the future counts as expired for a pending velocity and as stale for a stream.
- Pruning has a `keep_from` floor at the oldest waiting stamp.
- The warm-up and forced-release logs have separate throttle slots.
- The README no longer makes the one-message promise.

The Local Review at 9800302 approved these fixes with 0 open findings. CI on 9800302 passed on build-and-test for both Jazzy and Rolling. On the head `5c37fda`, which differs from 9800302 only in progress.md, both checks were still in progress when this was written, so the value recorded is pending. `merge_pr.sh` gates the merge on CI.

Deferred note, not an action item: after a map reset, the position history and pending velocities still hold old-origin positions. This predates the PR, and the Checkpoint decided the host drafts a follow-up issue for the owner's design choice.

### Findings

### False positives

## Checkpoint
**Status**: complete
**When**: 2026-12-03 20:05 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: owner ("Merge now (Recommended)")
**After**: merge
**Decision**: merge
