# Plan: /odom pose can lag its stamp by one navigation period

## Issue

https://github.com/rolker/mru_transform/issues/55

## Context

`MRUTransform::updateVelocity` is the only `/odom` publisher. It stamps the message with the velocity stamp but copies position, orientation and angular velocity from `latest_*`, set by `updatePosition` / `updateOrientation`. When velocity is processed before that cycle's pose, the previous cycle's pose goes out under the new stamp (measured: 720 of 1400 samples one period late). `/tf` is correct at its stamps.

## Approach

Stamp-matched history in plain C++ (`std::deque`, no TF API, same code on Jazzy and Rolling). Decisions (host direction, for the owner's veto):

- **Velocity-first: hold, do not publish the older sample.** A velocity whose pose has not arrived waits in a bounded pending queue; the callback that completes the set publishes. One `/odom` per accepted velocity, in velocity-stamp order, so the rate is unchanged.
- **Stamp-match tolerance:** nearest sample within `odom_match_tolerance` (parameter, default 0.05 s, read once like the map-origin parameters). Distinct sensors rarely share stamps exactly; 0.05 s is under half a period at 10 Hz, so a sample from the previous cycle (>= 0.1 s apart at 10 Hz, 0.2 s at the 5 Hz navigation rate measured) never matches. Position and orientation are matched independently.
- **Bound:** a velocity waits at most `odom_max_wait` (parameter, default 0.25 s of node clock since receipt, must be > 0), and the queue holds at most 8 velocities (oldest dropped first). Expiry is checked in every callback, no timer.
- **No matching pose within the bound: drop that odometry and log a throttled WARN (5 s) naming which stream is missing or how far its nearest sample was.** Reason: publishing the nearest older sample is the defect itself, a stale pose under a fresh stamp that consumers (Nav2, CAMP) cannot detect; a gap is detectable (stale-data timeouts, rate monitors) and a boat's controller should stop trusting odometry when a pose sensor stops. `/tf` is unaffected. Consequence: with no orientation (or position) source at all `/odom` is no longer published (previously identity/zero pose was); TF is equally absent then.
- History: `std::deque<{stamp, position}>` and `std::deque<{stamp, orientation, angular, angular_cov}>`, each capped at 32 samples (a few seconds at the navigation rates), under `state_mu_`; the capped list is searched linearly. No interpolation (not needed to fix the defect; mention in README as a possible later step).

Steps:
1. Header: replace `latest_position_map_`, `latest_orientation_`, `latest_angular_*`, `have_*` with the two histories, the pending velocity queue (partial `Odometry` already holding rotated twist, plus receipt time), the two parameters, and a small pure helper (`odom_matching.hpp`: `nearestWithin(history, stamp, tol)`) so the match rule is unit-testable.
2. `updatePosition` / `updateOrientation`: push the sample (stamp = message header stamp) and call `publishReady()`.
3. `updateVelocity`: keep the TF rotation as is, build the partial odometry, enqueue, call `publishReady()`.
4. `publishReady()`: under the lock, walk the pending queue oldest first, publish matched ones (collected, published after unlocking), drop expired ones with the throttled WARN, keep the rest.
5. Parameters `odom_match_tolerance`, `odom_max_wait`: declare, validate (finite, > 0, else the node refuses like `map_maximum_height_error`), refuse runtime set.
6. README: how `/odom` is matched, the two parameters, hold/drop behaviour and the rate/latency note.

## Files to Change

| File | Change |
|------|--------|
| `mru_transform/include/mru_transform/mru_transform.hpp` | histories, pending queue, parameters, `publishReady()` |
| `mru_transform/include/mru_transform/odom_matching.hpp` | new, header-only nearest-within-tolerance helper |
| `mru_transform/src/mru_transform.cpp` | callbacks and publish path |
| `mru_transform/test/test_odom_stamp_alignment.cpp` | new node-level gtest |
| `mru_transform/CMakeLists.txt` | register the test like `test_map_origin` (own ROS_DOMAIN_ID, localhost) |
| `mru_transform/README.md` | document matching and parameters |

## Tests

`test_odom_stamp_alignment`: in-process node, a subscription to `/odom`, drives `updatePosition` / `updateOrientation` / `updateVelocity` directly. Samples carry distinct stamps and poses per cycle (cycle k: position x = 10k, a yaw unique to k, stamp 1.0 + 0.2k), over several cycles. Cases: all six arrival orders (each assert: exactly one `/odom` per velocity, and its pose and orientation equal the sample with the same stamp); different rates (position at 2x velocity rate, orientation at 1x, with sub-tolerance stamp jitter); pose never arrives (nothing published after `odom_max_wait`, later cycles recover, nothing stale is emitted); pose outside tolerance does not match; history cap holds. It must fail on the current code (velocity-first orders publish the previous pose); confirm by running it against the unmodified source first (test commit before the code commit locally, or `git stash`-free: build the test on the old tree in a scratch copy).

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
| `/odom` latency | PR description: odometry may be delayed by up to `odom_max_wait`, and withheld when a pose stream is absent | Yes |
| README odometry text | `mru_transform/README.md` | Yes |
| Consumers of `/odom` (sea_surface_estimator) | Read odometry only; stamps and rate unchanged | Checked, no change |
| Simulation | Re-run `asv_sim_loop_check` (unh_marine_simulation#129); odom-skew metric should read 0 late samples | Yes, verification |

## Verification (Rolling)

Build and test with `source /opt/ros/rolling/setup.bash`, then `/home/roland/project11/rolling/underlay/install/setup.bash`, core and platforms installs; `colcon build/test --packages-select mru_transform --parallel-workers 4`. Then run `asv_sim_loop_check` from the unh_marine_simulation#120 worktree against the rebuilt package; expect 0 late odom samples.

## Open Questions

- Owner veto points: hold-then-drop rather than publish-nearest; defaults 0.05 s tolerance and 0.25 s wait.
- Whether any boat has a position or orientation source whose stamps differ from the velocity's by more than 0.05 s (then raise `odom_match_tolerance` there).

## Estimated Scope

Single PR.
