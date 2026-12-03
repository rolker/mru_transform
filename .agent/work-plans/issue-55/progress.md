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
