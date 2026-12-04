
## Issue Review

**Status**: complete
**When**: 2026-12-04 09:38 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)

Scope: delivering the #55 fix (PR 56 on rolling) to jazzy as 11 `-x` cherry-picks, no .agent/work-plans/ files.

- All 11 commits (75b44a6 2494d72 0dd09da 44a833f 3da985c 6ec8315 74037a7 c44ace0 b7be8ba 3467bad ed05ede) are ancestors of origin/rolling. None touch .agent/work-plans/ (files: CMakeLists.txt, README.md, mru_transform.{hpp,cpp}, new odom_matching.hpp, two new tests).
- Rolling-only APIs: none found. New code uses rclcpp::Time, tf2::getYaw/toMsg, std headers; CMake uses the same `${pkg_TARGETS}` pattern jazzy already uses. package.xml unchanged. Compile and test on Jazzy still to be confirmed by the build.
- Scratch apply onto origin/jazzy (2923782): all 11 apply cleanly in order, no conflicts, 7 files, +1407/-41. The src/include/CMake diff between jazzy and rolling is exactly the #55 change, so no other divergence in those files. Scratch worktree removed; this worktree is clean.
- Note: cherry-pick -x keeps the original author line (Roland.Arsenault+claude-code@unh.edu); cosmetic.

## Plan Authored

**Status**: complete
**When**: 2026-12-04 14:50 -04:00
**By**: Claude Code Agent (claude-sonnet-5-5)

Plan: backport rolling's #55 fix (PR 56) to jazzy as 11 `cherry-pick -x` commits, workspace records left out. Done in this phase, not pushed.

- Cherry-picks: 75b44a6 2494d72 0dd09da 44a833f 3da985c 6ec8315 74037a7 c44ace0 b7be8ba 3467bad ed05ede applied in order with no conflicts (7 files, +1407/-41). Authorship stays the original author, as noted in the Issue Review.
- Build (first on Jazzy): `MAKEFLAGS=-j4 ./build.sh --parallel-workers 2 --packages-up-to mru_transform` succeeded. Warnings: 3 on the backport, 3 on the jazzy baseline (all geodesy / unused-parameter, none new).
- Tests: `./test.sh --parallel-workers 2 --packages-select mru_transform`: 126 tests, 0 errors, 0 failures. New: `test_odom_matching` (9) and `test_odom_stamp_alignment` (18), both pass. The baseline run reported 124; its count is unreliable (stale result files from the same build tree), so treat only the zero failures as the comparison.
- Vessel-visible behaviour change: /odom pose is now matched to the velocity's stamp instead of the latest arrival, so a velocity can be held up to `odom_max_wait` waiting for a pose sample (no drop, no rate change, stamp order). Added latency is up to one pose period of the slowest pose stream faster than `odom_max_wait`. A stalled or 1 Hz stream is not waited for. A node clock reading 0 or stepping back does not hold the queue. After a failover to a device with an offset clock, the pose content can differ by up to that offset.
- README latency table: the echoboat row says up to 0.25 s (about 0.125 s average). Bag evidence (izzyboat 2025, `/home/roland/agent_workspace/.agent/scratchpad/mru_odom_latency/results.md`): stamp gaps median 0.14-0.16 s at 6.4-7 Hz, gaps > 0.3 s rare (0.15-0.43%), pose-vs-newest-orientation offset median 0.075-0.080 s, max 0.136 s, so typical added latency is under about 0.1 s, not 0.25 s. The README text carried over verbatim; it needs a correction note (on jazzy and rolling) for that row. Left unchanged here because the commits are plain picks; the Plan Review should decide whether to amend in this PR or follow up.
- Open for the host: PR body should state that jazzy had no OdomStamp code before this, so this is a first delivery, not a refresh.

## Plan Review
**Status**: complete
**When**: 2026-12-04 09:47 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: ready

**Issue**: #55 — /odom pose can lag its stamp by one navigation period
**Plan**: the `## Plan Authored` entry in `.agent/work-plans/issue-55/progress.md` at `f5d0834` (no `plan.md`: a pure backport)
**Branch**: `feature/issue-55` (jazzy backport of rolling PR 56)
**Serves**: none written in the plan; the Issue Review's line stands (no project goals document; correctness fix for `/odom` consumers, part of rolker/unh_marine_autonomy#415)

### Evaluation

| Dimension | Verdict | Notes |
|---|---|---|
| Scope | Good | 11 `cherry-pick -x` commits, 7 files. Checked: every pick carries its `(cherry picked from commit ...)` trailer, in rolling order, and `git diff dfa0ca9 origin/rolling -- . ':!.agent'` is empty, so the jazzy tree outside `.agent/` now equals rolling exactly. |
| Issue alignment | Good | Delivers the fix and both tests from PR 56. Build on Jazzy, 3 warnings = baseline, 126 tests 0 failures, the two new tests pass. The one open item the plan raised (README latency row) is decided below. |
| File targeting | Good | No hand edits beyond the picks; workspace records stay out of the picks. |
| Consequences | Good | Vessel-visible change stated (velocity held up to `odom_max_wait`, no drop, no rate change, failover-offset effect). PR body to say this is a first delivery to jazzy. Rolling must receive the README commit below. |
| Principle alignment | Good | Test what breaks: tests come with the picks. One current design: no project design doc; README carries the behaviour. |
| ADR compliance | Good | ADR-0013 timeline kept. Minor record error, finding 2. |
| ROS conventions | Good | New parameter `odom_max_wait` read once at startup, validated, runtime set refused; topic and frames unchanged. |

### Findings

1. **[Consequences] README echoboat latency row: fix in this PR, as one extra commit after the picks.** The row "seafloor echoboat, `imu/data` at 4 to 10 Hz, up to 0.25 s, about 0.125 s on average" is a bound from an assumed rate range and a uniform-phase average. The izzyboat bags (2025-04-15, `/izzy/mavros`, 6.4 to 7 Hz) show a fixed phase: the IMU stamp sits 0.075-0.08 s (median, max 0.136 s) from the fix/velocity stamp, so typical added latency is under about 0.1 s; about one period (~0.15-0.25 s) only around a dropped IMU sample (gaps over 0.3 s in 0.15-0.43% of samples), and a 0.5-0.6 s gap hits the 0.3 s cap with a `WARN`. Decision: one README-only commit here, plain (not a pick), keeping the 11 picks untouched. It should: keep the "up to one period" bound (still right for a 4 Hz feed); replace the 0.125 s average with the measured figure; name the source as the bag-check comment on issue #55 (not the machine-local scratchpad path, which is outside the repo and private); state the caveat (izzyboat April 2025, mavros at 6.4-7 Hz, not current BizzyBoat, whose 2026 bags hold only `/bizzy/odom`; inferred from header stamps, not a measured `/odom` delay). It must not imply the "bizzyboat on the FCU, 10 Hz" row is verified: the measured mavros rate does not match it. A row of its own for the measured izzyboat feed is the least ambiguous placement. Why here and not rolling first: it is docs-only, and holding a boat-side fix for a table row is not worth it. The cost is a one-row divergence from rolling until pickerel forward-ports the same commit; say that in the PR body and leave a note on #55 so it is not lost.
2. **[ADR compliance] Plan Authored `**When**` reads `2026-12-04 14:50 -04:00`.** The plan commit f5d0834 is 09:44 -05:00 and December is EST; the field is wrong in both time and offset. Record-only, no action on code; correct it in place or note it in the next entry.
3. **[Issue alignment] Plan has no `## Serves` line.** Not blocking for a backport; the Issue Review's "none" stands.

### Summary

The backport is exactly rolling's #55 tree, built and tested on Jazzy; ready. Add the one README commit described in finding 1 on top of the picks before publishing, and record the forward-port to rolling.

### Recommended Actions

- [ ] Add one README-only commit on `feature/issue-55` correcting the echoboat latency row as in finding 1 (source: the #55 bag-check comment; caveat: izzyboat 2025, not current BizzyBoat).
- [ ] PR body: first delivery to jazzy; the 11 picks are verbatim; the README commit is jazzy-first and is to be forward-ported to rolling (pickerel).
- [ ] Leave a note on #55 (or a rolling follow-up) for that forward-port.

## Checkpoint
**Status**: complete
**When**: 2026-12-04 09:49 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (plan review: ready; one docs addition agreed with the host's lean)
**After**: plan
**Decision**: proceed

Implement = one README-only commit after the 11 verbatim picks, as the Plan Review specifies: keep the "up to one period" bound; replace the echoboat row's ~0.125 s average with the measured fixed phase (IMU stamp 0.075-0.08 s from position/velocity, typical added latency under ~0.1 s; about one period only around a dropped IMU sample, 0.15-0.43% of gaps > 0.3 s; 0.5-0.6 s gaps hit the 0.3 s odom_max_wait cap with a WARN), as a separate izzyboat-measured row; leave the bizzyboat FCU 10 Hz row as is; caveats (izzyboat April 2025, mavros 6.4-7 Hz, not current BizzyBoat; derived from header stamps, not a measured /odom delay); source = the bag-check comment the host posts on #55. Records nit noted: the plan entry's **When** (14:50 -04:00) is wrong; the commit was 09:44 -05:00.

## Implementation
**Status**: complete
**When**: 2026-12-04 09:49 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)

One README-only commit 709eb53 on top of the 11 picks (untouched). Echoboat latency row keeps the "up to one period" bound (0.25 s at 4 Hz) and drops the 0.125 s average. New izzyboat mavros row: typically under about 0.1 s, about one period only around a dropped IMU sample, a 0.5 to 0.6 s gap reaches the odom_max_wait cap with a WARN. New paragraph cites the bag-check comment on #55 (issuecomment-7414905047) and states the caveats: izzyboat 2025-04-15, 6.4 to 7 Hz, not current BizzyBoat, header stamps not a measured /odom delay; the bizzyboat 10 Hz row is not verified by it. Every figure checked against the comment.

Checks: no .pre-commit-config in the repo and pre-commit is not installed, so no hooks ran. No build or tests: docs only.

Follow-up: forward-port this commit to rolling (pickerel), note it in the PR body and on #55.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-04 09:52 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**Branch**: feature/issue-55 at `067d15f`
**Base**: origin/jazzy
**Depth**: Deep (reason: ~1500 lines across 8 files, boat-side behaviour change); scoped per handoff to Jazzy-vs-Rolling differences and the README commit; cross-model = Codex only (Gemini skipped per handoff); Claude adversarial pass done by the lead, scoped the same way
**Must-fix**: 0 | **Suggestions**: 2
**Round**: 1 | **Ship**: recommended — no must-fix findings; the two suggestions apply equally to rolling and are follow-ups, not backport defects

Verified: clean rebuild on Jazzy (`--cmake-clean-first`, `MAKEFLAGS=-j4 ./build.sh --parallel-workers 2 --packages-select mru_transform`): built, 2 unique warnings, both pre-existing (geodesy header `-Wparentheses`, unused `request` in resetMapFrameService). Tests with test_results cleared first: `./test.sh --parallel-workers 2 --packages-select mru_transform` = 126 tests, 0 errors, 0 failures, 0 skipped; test_odom_matching 9/9, test_odom_stamp_alignment 18/18. cppcheck clean on the changed C++ files. Tree outside .agent/ differs from origin/rolling only by README commit 709eb53.

Jazzy vs Rolling: no difference found. The new code uses rclcpp::Time from a header stamp, Duration::from_seconds, get_clock()->now(), tf2 lookupTransform with TimePointZero fallback (unchanged), add_on_set_parameters_callback; no message_filters, no QoS change, node spins single-threaded; `sensor_timeout` is declared as a double by NavigationSensors on jazzy before MRUTransform reads it; the test's ROS time override (rcl_set_ros_time_override under get_clock_mutex) and ROS_AUTOMATIC_DISCOVERY_RANGE both work on Jazzy (compiled and passed).

README 709eb53 against issuecomment-7414905047: every figure matches (1952 s / 5375 s runs, 6.4 and 7.0 Hz, median gap 0.14-0.16 s, IMU phase median 0.075-0.08 / p95 0.085-0.089 / max 0.135 s, gaps > 0.3 s 0.43 % and 0.15 %, about one per 40 s and 100 s derived correctly, 0.5-0.6 s gaps vs measured max 0.52 / 0.63 s). The "typically under about 0.1 s" and "about one period around a dropped sample" readings follow from the matching rule (wait for a sample at or after the stamp).

Codex (6 findings, judged): its 4 "must-fix" items are rolling design, identical on both branches. Kept as suggestions: twist rotation vs matched heading (1), map reset vs history (3). Dropped: paused /clock pinning history (2) and pre-/clock receipt baseline (5) are sim-only; no wake-up timer (4) is documented in the README and harmless on a boat with live streams; README "consistent with /tf" wording (6) is rolling's text.

### Findings
- [ ] (suggestion) Linear twist is rotated with the TF at the velocity stamp, falling back to the latest TF when attitude for that stamp has not arrived yet, while the pose now carries the attitude nearest the stamp; in a turn the twist direction can lag the published heading by up to one attitude period. Not a regression (jazzy rotated the same way before); rotating at completion time would close it. Follow-up on #55 for rolling and jazzy together — `mru_transform/src/mru_transform.cpp:424`
- [ ] (suggestion) reset_map_frame leaves old-origin position samples in position_history_; a velocity stamped nearer a pre-reset fix can be published with old-frame coordinates after the new origin is broadcast. Same order of exposure as before the change (latest position also stayed old until the next fix) and reset is between missions; clearing the position history in resetMapFrameService would close it. Follow-up for both branches — `mru_transform/src/mru_transform.cpp:684`

## Checkpoint
**Status**: complete
**When**: 2026-12-04 09:53 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (round 1 approved, 0 must-fix; branch up to date with origin/jazzy)
**After**: publish
**Decision**: publish

S1 (twist rotation lags heading in a turn) and S2 (map-frame reset leaves old-origin history) are rolling's design, identical on both branches, not regressions: parked to the owner's inbox as follow-ups for both branches.

## Integrated Review
**Status**: complete
**When**: 2026-12-04 09:56 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Verdict**: no new findings; ready for owner review

**PR**: rolker/mru_transform#58 at `86a9709`
**Sources**: round-1 local pre-push review (98c0206); publish checkpoint (86a9709); GitHub PR comments and reviews (none: 0 reviews, 0 comments, 0 inline). No Copilot review requested.
**CI**: repo has CI (.github/workflows/ci.yml). build-and-test (jazzy) IN_PROGRESS at triage time; build-and-test (rolling) SKIPPED. Pending, unsettled.

PR body checked against code and progress: 11 cherry-picks with `-x` trailers match the listed SHAs; 126 tests / 9 + 18 / cppcheck match the Local Review entry; WARN throttle and odom_max_wait validation present in mru_transform.cpp. One wording note: odom_max_wait defaults to 0.3 s but is configurable (limit 60 s), so "0.3 s cap" is the default cap.

### Findings
- [ ] (suggestion, parked) S1 twist rotation lags heading in a turn: follow-up for both branches (carried from round 1)
- [ ] (suggestion, parked) S2 reset_map_frame leaves old-origin history: follow-up for both branches (carried from round 1)
- [ ] (note) README commit 709eb53 must be forward-ported to rolling
- [ ] (note) Settle CI (jazzy job) before merge

Must-fix: 0. False positives: 0.

## Checkpoint
**Status**: complete
**When**: 2026-12-04 09:59 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: owner
**After**: findings
**Decision**: merge

Owner chose "Merge". Open items deferred: S1 twist-rotation lag (parked in the owner's inbox), S2 map-reset history (already rolker/mru_transform#57), README 709eb53 forward-port (pickerel). Jazzy CI passed at 7fbea6b.
