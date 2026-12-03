# Plan: /odom pose can lag its stamp by one navigation period

## Issue

https://github.com/rolker/mru_transform/issues/55

## Context

`MRUTransform::updateVelocity` is the only `/odom` publisher. It stamps the message with the velocity stamp but copies position, orientation and angular velocity from `latest_*`, set by `updatePosition` / `updateOrientation`. When velocity is processed before that cycle's pose, the previous cycle's pose goes out under the new stamp (measured: 720 of 1400 samples one period late). `/tf` is correct at its stamps.

## Approach

Stamp-matched history in plain C++ (`std::deque`, no TF API, same code on Jazzy and Rolling). Decisions (host direction after the Plan Review, for the owner's veto; this replaces the earlier hold-then-drop rule, which was sized on the simulator):

**How the real boats are fed (Plan Review 4119532, checked there).** Position, orientation and velocity are independent streams on the FCU boats and come from different devices after per-stream failover, so stamps do not coincide:
- bizzyboat (FCU primary): orientation `mavros/imu/data` about 10 Hz, out of phase with position and velocity; the nearest orientation sample is routinely up to about half a period (0.05 s) from the velocity stamp. SBG fallback is 50 Hz.
- seafloor echoboat: mavros with `timesync_rate: 0.0` (stamps are receipt times); `imu/data` at 4 to 10 Hz independent of the GPS pair.
- lr30 (SBG NMEA, stamped on receipt) and mobile_lab (nmea gps, AIS fallback, slow and irregular): rates unverified.
- ben: posmv stamps match exactly; its `oem` fallback is unverified. asv_sim and VRX: one source, matching stamps.
- Failover is per stream (`NavigationSensors::updateLatest` runs once per stream), so after a partial dropout pose and velocity can come from devices with different clocks and rates, possibly a constant clock offset.
- Unverified feeds (ben `oem`, lr30 sentence rates, molab AIS): deadpool or the field checks them in a bag (`ros2 topic delay`, or comparing header stamps).

So there is no fixed tolerance and **`/odom` is never dropped: one message per accepted velocity, rate unchanged, on every boat.**

- **Match rule: nearest to the velocity stamp.** For each of position and orientation, the sample with the smallest |stamp - velocity stamp|, ties to the earlier. Not the first arrival: an older sample may be present while a nearer one is in flight.
- **Hold until the nearest is known.** A velocity waits in a bounded pending queue until each of position and orientation has a sample at or after its stamp (so the nearest is among the history: the last one before, or the first one at/after). The callback that supplies the missing sample publishes it. Several velocities can complete on one callback; they publish in stamp order.
- **Bound:** `odom_max_wait` (parameter, default 0.3 s of node clock since receipt, finite and > 0, read once like the map-origin parameters; covers a 4 Hz stream plus jitter). Queue holds at most 32 velocities; when full the oldest is published at once with what exists, never discarded. Expiry is checked in each callback, no timer.
- **After the wait, or when the queue overflows:** publish with the nearest sample available (the newest older one) and a throttled WARN (5 s) naming the stream and how far its nearest sample was. Still one message per velocity.
- **Missing stream keeps today's behaviour.** A stream that has never delivered a sample is not waited for: publish immediately with what exists (identity orientation / zero position, as now), no hold, and the README states it. A stream that delivered and then stopped shows up as the after-the-wait case: the newest sample is reused with the throttled WARN, as a stale value is today. Consumers affected if this were ever changed: `sea_surface_estimator` and Nav2; they see no change.
- **Nearest, not interpolation.** Interpolation (linear position, slerp orientation) would shave the half-period error of a 10 Hz stream, but it adds quaternion math to a fix for a stamp-mismatch defect, and the nearest rule is what the test asserts. README notes the residual (up to half the slowest pose stream's period) and names interpolation as a possible later step.
- **History:** `std::deque<{stamp, position}>` and `std::deque<{stamp, orientation, angular, angular_cov}>`, 64 samples each (more than the wait covers at 50 Hz), under `state_mu_`, searched linearly. Out-of-order or older-than-oldest stamps are inserted in place or ignored when older than the cap.

Steps:
1. Header: replace `latest_position_map_`, `latest_orientation_`, `latest_angular_*`, `have_*` with the two histories, the pending velocity queue (partial `Odometry` with the rotated twist, plus receipt time), `odom_max_wait`, and a pure helper (`odom_matching.hpp`: nearest-sample and "has a sample at or after" over a history) so the rule is unit-testable.
2. `updatePosition` / `updateOrientation`: push the sample (header stamp) and call `publishReady()`.
3. `updateVelocity`: keep the TF rotation as is, build the partial odometry, enqueue, call `publishReady()`.
4. `publishReady()`: under the lock, walk the queue oldest first; publish while ready (both streams have a sample at/after, or the stream never delivered), force-publish expired or overflowing ones with the WARN; stop at the first unready; publish collected messages after unlocking.
5. Parameter `odom_max_wait`: declare, validate, refuse a runtime set.
6. README: matching rule, `odom_max_wait`, the residual error of slow orientation, failover mixes, missing-stream behaviour, latency note.

## Files to Change

| File | Change |
|------|--------|
| `mru_transform/include/mru_transform/mru_transform.hpp` | histories, pending queue, parameters, `publishReady()` |
| `mru_transform/include/mru_transform/odom_matching.hpp` | new, header-only nearest-sample and at-or-after helpers |
| `mru_transform/src/mru_transform.cpp` | callbacks and publish path |
| `mru_transform/test/test_odom_stamp_alignment.cpp` | new node-level gtest |
| `mru_transform/CMakeLists.txt` | register the test like `test_map_origin` (own ROS_DOMAIN_ID, localhost) |
| `mru_transform/README.md` | document matching and parameters |

## Tests

`test_odom_stamp_alignment`: in-process node, a subscription to `/odom`, drives `updatePosition` / `updateOrientation` / `updateVelocity` directly with distinct stamps and poses per cycle (cycle k: position x = 10k, a yaw unique to k, stamp 1.0 + 0.2k). Cases, each asserting exactly one `/odom` per velocity, none dropped, and every pose equal to the sample nearest its stamp:
- all six arrival orders, shared stamps;
- different rates (position at 2x velocity rate, orientation at 1x);
- the bizzyboat shape: orientation at the velocity rate but offset by about half a period, with jitter;
- the failover shape: position and orientation from a source with a constant clock offset (larger than the old 0.05 s) from velocity;
- a stream that never delivers: published immediately with today's defaults, no hold;
- a stream that stops: after `odom_max_wait` the velocity publishes with the newest older sample (rate kept);
- queue overflow publishes the oldest instead of dropping;
- a nearer sample arriving after an older in-range one wins (nearest, not first).

The first six orders must fail on the current code (velocity-first publishes the previous pose); confirm by running the new test against the unmodified source first (scratch copy).

## Prior Art

Existing `lookupTransform` with `TimePointZero` fallback in `updateVelocity` (kept for the twist rotation, where the frame is quasi-static). `tf2::MessageFilter` / `message_filters::ApproximateTime` do this stamp matching, but add dependencies and API differences between Jazzy and Rolling and would restructure the three-callback design; rejected. TF-at-stamp rejected in the Issue Review (fails exactly in the velocity-first case and the pose is in `odom_frame_`). `FarFromOriginWarning` is the in-repo model for a throttled, testable warning and for read-once parameters.

## Serves

none (the project keeps no goals document); correctness of `/odom` for consumers, part of rolker/unh_marine_autonomy#415.

## Design Picture

No change to the design picture; the project has no design document.

## Principles Self-Check

| Principle | Consideration |
|---|---|
| Smallest change that builds on both distros | `std::` containers only, no TF or message_filters API; deadpool backports without edits |
| Test what changes behaviour | New node-level test, six orders, fails on current code |
| Only what's needed | Callbacks keep their shape; no interpolation, no timer |

## ADR Compliance

| ADR | Triggered | How addressed |
|---|---|---|
| ADR-0013 | Yes | Plan Authored entry in progress.md; code, tests, records in separate commits |
| Others | No | No workspace infrastructure touched |

## Consequences

| If we change... | Also update... | Included in plan? |
|---|---|---|
| `/odom` latency | PR description: a velocity can be held up to `odom_max_wait` (0.3 s) for the pose at or after its stamp; nothing is dropped; for deadpool and the field, list the unverified feeds above | Yes |
| README odometry text | `mru_transform/README.md` | Yes |
| Consumers of `/odom` (sea_surface_estimator) | Read odometry only; stamps and rate unchanged | Checked, no change |
| Simulation | Re-run `asv_sim_loop_check` (unh_marine_simulation#129); odom-skew metric should read 0 late samples | Yes, verification |

## Verification (Rolling)

Build and test with `source /opt/ros/rolling/setup.bash`, then `/home/roland/project11/rolling/underlay/install/setup.bash`, core and platforms installs; `colcon build/test --packages-select mru_transform --parallel-workers 4`. Then run `asv_sim_loop_check` from the unh_marine_simulation#120 worktree against the rebuilt package; expect 0 late odom samples.

## Open Questions

- Owner veto points: hold then nearest (never drop) as above; default `odom_max_wait` 0.3 s; nearest rather than interpolation.

## Estimated Scope

Single PR.
