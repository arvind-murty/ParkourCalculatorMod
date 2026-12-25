# Multi-jump transfers and chains of hops on one face

Status: user deferred; implement in C++ only
(`native/cpp`), with GoogleTest tests under `native/cpp/tests`. Listed as S14 in
[deferred work](../DEFERRED_WORK.md).

## Problem

Two places where the anchor search keeps the wrong alternatives, both found on generated Launchpad maps
(`research/learned-search`).

**Hop chains in an intermediate frame.** P2 seed 4, frame "reach B5 from B3". B3 is a runway under a ceiling
2 blocks above its top.
- **Arrivals:** 18 arrivals on B5 at ticks 54, 57, 63, 72, 81, ..., 198, each a 9-tick hop longer than the last.
- **Same arrival state:** from t72 on, every arrival has the same velocity (z -0.2845) and lands at the same z
  (-9.801).
- **Holds:** all 49 jumps back onto B3 failed the launch-face fit
  ([O11](ANCHOR_POLICY_DECISIONS.md#o11--jumps-back-onto-the-launch-face-must-fit-it)) and were held.
- **Releases:** 37 of the holds came back, each once the node it watched had nothing pending and no arrival below
  it. Each restored hop started a new hop cycle whose arrival is slower but has one more jump, so the priority guard
  kept it.
- **No other cut:** an intermediate frame has no best-arrival bound.

7 of the 9 P2 oracle runs that hit their deadline are head-hitter maps.

**Stepping under the single-jump latch.** In 3 of 3 P2 stepping probes, walking up the half block (`normal_step`)
arrives 8 ticks before the plain jump. Once the plain jump latches the anchor pair
([O1](ANCHOR_POLICY_DECISIONS.md#o1--hard-jump-status-is-a-solve-wide-latch)), the walk-up fails the transfer check
with `stepping_during_hard_transfer`, so the slower jump wins.

**Why a time bound is not the fix.** A slower arrival at an anchor can be the better one. Real11 frame 0 (reach B2):
- the jump at t8 arrives at t17, at speed 0.2421 along B2→B3;
- the hop at t0 plus the jump at t12 arrives at t21, 1.105 blocks further along B2→B3, at speed 0.2607;
- both reach B4 at t39, and the best 64-tick route uses the t0 hop.

Today only the guard's "more jumps" protection keeps the t21 arrival.

## Part B (first): a held same-face hop waits on its chain start

A held jump back onto the launch face watches the node where the program first landed on this face in its current
run of consecutive landings on that face (the chain start), instead of its own decision node. It comes back only when
the whole subtree from the chain start is exhausted with no validated arrival below it.
- For a first hop the chain start is its own node, so nothing changes.
- Hops that fit are generated normally, so momentum chains on a long enough runway stay first-class.
- Expected on seed 4: frame 1 keeps t54 and stops building the slower chain.

Code: `Frontier::hold_same_face` (`native/cpp/src/search/frontier.cpp`) sets the watch; `Reserves::restore`
(`native/cpp/src/search/reserves.cpp`) releases. The chain start walks the decision parents while each node landed on the same launch face (the
launch-face test O11 uses, `native/cpp/src/search/node.cpp`). Also check that every move landing back on the face
is tested, including a jump after run ticks.

## Part A (second): judge count-protected arrivals by their arrival state

Keep both checks, layered (user, 2026-11-24):
1. **Before the solve: the count rule, unchanged.** A slower arrival without more jumps or fewer run ticks (air
   ticks in a turnaround) is reserved before it costs a solve (`DfsSearch::run_bound`,
   `native/cpp/src/search/dfs_search.cpp`; `compare_candidates`, `native/cpp/src/search/comparison.cpp`).
2. **After the solve: the state check.** It applies only to arrivals the count rule kept. Such an arrival A becomes
   a restorable reserve when the frame has a validated arrival P on the same span with:
   - P's tick ≤ A's;
   - P's speed in the direction of progress ≥ A's;
   - P's position in the direction of progress ≥ A's;
   - the same landing phase.

   Details:
   - **Direction of progress:** the unit guide leg at the arrival point. P and A must share it; no leg means no
     check.
   - **Turnarounds:** no state check when A or P is in a turnaround, because the direction of progress is uncertain
     there (user, 2026-11-24). The count rule still applies.
   - **Exactness:** exact comparisons, no margins.
   - **Final frame:** unchanged (its best-finish bound applies).
3. **Unchanged:** the queue order and frame selection keep `(ticks, -jumps, run or air ticks)`. They order work and
   never cut it.

Expected:
- Real11 keeps the t21 arrival and 64 ticks.
- Seed 4 keeps t54, t63 and t72.
- Nothing is kept that today's rule cuts, and no extra solves are spent.

History: the jump and run counts replaced a position and progress comparison after the old common-clock search
compared mid-air states across schedules and vertical phases
([time and progress](TIME_PROGRESS_FRONTIER.md#selected-schedule-comparison-and-processing-rules)). Comparing at the
shared anchor landing, forward only and never in a turnaround, avoids that failure. The recorded caveat still
applies: a solved arrival's state is one sample of what its inputs can reach, so a cut stays restorable.

## Latch

Unchanged by Parts A and B. After both: measure the same cases with the latch's structural exclusion
(`DfsSearch::hard_bound`) off and both checks on, and decide on the latch from that data. A measurement before Parts
A and B (Python mode, 49 cases; only the exclusion off) gave the same ticks and solver calls on 45 cases. The 3
stepping probes were 8 ticks faster with 2.5 to 8.6 times fewer calls, and one map took 90 calls instead of 76.

## Acceptance

- C++ unit tests:
  - Part B: a second non-fitting hop whose chain start has an arrival below it never returns; a fitting second hop
    is generated; a first hop behaves as before.
  - Part A: dominated, faster, further, different leg, different landing phase and turnaround cases.
- Native runs at a fixed solver-call cap: Real11 physical and open (64 ticks), P2 seed 4, the 49 latch-experiment
  cases and the 9 P2 deadline maps. Report ticks, solver calls and the new reserve counts against the code before
  the change.
