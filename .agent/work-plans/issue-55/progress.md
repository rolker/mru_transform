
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
