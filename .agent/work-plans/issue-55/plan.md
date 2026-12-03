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
- **Hold until the nearest is known, but only for a stream that can answer in time.** A velocity waits in a bounded pending queue until each of position and orientation has a sample at or after its stamp (so the nearest is in the history). The callback that supplies the missing sample publishes it; several velocities can complete on one callback and publish in stamp order. A stream is **not waited for** (publish at once with the nearest sample so far) when it is:
  - *never delivered*: publish with today's defaults (identity orientation / zero position), as now;
  - *slow*: its observed period (median of the last 8 gaps between consecutive sample stamps) exceeds `odom_max_wait`, e.g. a 1 Hz NMEA heading on molab or lr30. The wait could not gain anything, so there is no per-message latency. Logged at DEBUG, throttled (never WARN);
  - *stale*: the newest sample was received more than `sensor_timeout` ago on the node clock (the existing `NavigationSensors` parameter, default 1 s, read from the node parameter after the sensors are built; no new parameter). It counts as absent: publish at once with the newest sample and a throttled (5 s) WARN naming the stream and its age. Receipt time on the node clock is used, not the stamp, so a source clock offset cannot make a live stream look stale.
- **Bound:** `odom_max_wait` (parameter, default 0.3 s of node clock since receipt, finite and > 0, read once like the map-origin parameters; covers a 4 Hz stream plus jitter). Queue holds at most 32 velocities; when full the oldest is published at once with what exists, never discarded. Expiry is checked in each callback, no timer.
- **After the wait, or on queue overflow, for a stream that is neither slow nor stale** (e.g. a stream whose clock runs behind velocity by more than the wait): publish with the nearest sample available and a throttled WARN (5 s) naming the stream and how far its nearest sample was. Still one message per velocity.
- **Steady-state latency** (README and PR): up to one period of the slowest pose stream that is faster than `odom_max_wait`, capped at `odom_max_wait`. Expected per boat: asv_sim, VRX, ben on posmv, SBG at 50 to 200 Hz: a few ms or less (stamps coincide, or the next sample is at most 20 ms away); bizzyboat on FCU (10 Hz attitude): up to 0.1 s, about 0.05 s on average; echoboat (4 to 10 Hz): up to 0.25 s, about 0.125 s on average; 1 Hz streams: none (not waited for); a stopped stream: none after `sensor_timeout`, and during the first second up to 0.3 s per message.
- **Publish order:** `publishReady()` takes a dedicated `publish_mu_` for its whole run (taken before `state_mu_`, never the other way), computing the batch under `state_mu_` and publishing after releasing it but still holding `publish_mu_`. Two callbacks on a MultiThreadedExecutor therefore cannot interleave batches, and `/odom` stays in velocity-stamp order, without publishing under the state lock. (The node is single-threaded today, as the header notes.)
- **Nearest, not interpolation.** Interpolation (linear position, slerp orientation) would shave the half-period error of a 10 Hz stream, but it adds quaternion math to a fix for a stamp-mismatch defect, and the nearest rule is what the test asserts. README notes the residual (up to half the slowest pose stream's period) and names interpolation as a possible later step.
- **History:** `std::deque<{stamp, receipt time, position}>` and `std::deque<{stamp, receipt time, orientation, angular, angular_cov}>`, capped by age, not count: samples older than 2 x `odom_max_wait` (0.6 s) behind the newest one are pruned, keeping at least two. That is 120 samples at the 200 Hz an SBG `imu/data` can reach, and a handful at 1 Hz. Under `state_mu_`, searched linearly. Out-of-order stamps are inserted in place.

Steps:
1. Header: replace `latest_position_map_`, `latest_orientation_`, `latest_angular_*`, `have_*` with the two histories, the pending velocity queue (partial `Odometry` with the rotated twist, plus receipt time), `odom_max_wait`, and a pure helper (`odom_matching.hpp`: nearest-sample and "has a sample at or after" over a history) so the rule is unit-testable.
2. `updatePosition` / `updateOrientation`: push the sample (header stamp) and call `publishReady()`.
3. `updateVelocity`: keep the TF rotation as is, build the partial odometry, enqueue, call `publishReady()`.
4. `publishReady()`: under `publish_mu_` then `state_mu_`, walk the queue oldest first; publish while ready (each stream has a sample at/after, or is never-delivered, slow or stale), force-publish expired or overflowing ones with the WARN; stop at the first unready; publish collected messages after unlocking.
5. Parameter `odom_max_wait`: declare, validate, refuse a runtime set. Read `sensor_timeout` for the stale limit.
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

`test_odom_stamp_alignment`: in-process node on a controllable clock (`use_sim_time` with a test-published `/clock`, as `test_map_origin` drives time; no real sleeps), a subscription to `/odom`, driving `updatePosition` / `updateOrientation` / `updateVelocity` directly with distinct stamps and poses per cycle (cycle k: position x = 10k, a yaw unique to k, stamp 1.0 + 0.2k). Cases, each asserting exactly one `/odom` per velocity, none dropped, and every pose equal to the sample nearest its stamp unless stated:
- all six arrival orders, shared stamps;
- different rates (position at 2x velocity rate, orientation at 1x);
- the bizzyboat shape: orientation at the velocity rate offset by about half a period, with jitter; the held message publishes within one orientation period of the clock;
- clock offset in both directions (pose ahead of and behind velocity), by less than and by more than `odom_max_wait`: rate kept, no message held longer than `odom_max_wait` of clock time;
- a 1 Hz orientation stream: once its period is observed, no message is held (published in the velocity callback, zero clock advance) and nothing is logged at WARN;
- a stream that never delivers: published immediately with today's defaults;
- a stream that stops: for `sensor_timeout` of clock time messages hold up to `odom_max_wait`; after it, they publish at once with the newest sample, and the stale WARN appears;
- queue overflow publishes the oldest instead of dropping;
- a nearer sample arriving after an older in-range one wins (nearest, not first);
- a 200 Hz orientation stream: the history keeps the sample before the stamp (age cap, not a count);
- publish order: two completions on one callback publish in stamp order.

The six-order cases must fail on the current code (velocity-first publishes the previous pose); confirm by running the new test against the unmodified source first (scratch copy).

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
