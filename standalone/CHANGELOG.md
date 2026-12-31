# Backward search changelog

What changed in `pkc_solve --search backward`, newest first: one entry per change, under the pull request that brought it.
A change to code it shares with the forward search is here when it changes what the backward search does. How the search works
now is in [the backward search](docs/design/BACKWARD_SEARCH.md). The [open-pr skill](.agents/skills/open-pr/SKILL.md) writes the
entries and has the rules for them; the hashes are the commits to read for more.

## 2026-12-30: steps past a lower block ([#36](https://github.com/arvind-murty/ParkourCalculatorMod/pull/36))

**Moves**
- Steps, level steps and slab boosts over an edge that a lower block covers are listed; they were left out, which could cost a
  tick. On a small course, 62 of 288 starts get one tick faster. (0e449e18e)

**Checks**
- `pkc_backward_courses` leaves out anchors by default. `--anchors` puts them back and `--no-anchors` is gone. (5c8ccb48b)
- `python -m tools.profiling.instructions` compares ticks, solves and instructions of the case files with a ledger in
  `docs/PERFORMANCE.md`. (5c8ccb48b)

## 2026-12-30: a step counts by the top it ends on ([#35](https://github.com/arvind-murty/ParkourCalculatorMod/pull/35))

**Replay**
- A step or slab boost onto the goal works when the player meets a lower block's side in front of it. The replay refused it; the
  test course takes 7 ticks instead of 11. (ad3f27ead)

**Checks**
- New skill `trip-the-bug`, and `tools/probe.py` to try a small course on the solver and on a changed copy of it. (20637fcae)

## 2026-12-30: nothing is solved twice ([#34](https://github.com/arvind-murty/ParkourCalculatorMod/pull/34))

Together 23 to 36% fewer instructions on four stretches of Linkcraft II, with the same routes.

**Speed**
- Answers are kept as long as they hold: the fastest arrivals, failing endings, first paths, and whether a list's beginning always
  hits. (bd126ce4a, c63bb0ffa, b5ad5d0c2)
- A list's program is built without its keys, and once for both passes of a repair. (0cf632855, 2e500d853)

## 2026-12-30: long courses without anchors ([#33](https://github.com/arvind-murty/ParkourCalculatorMod/pull/33))

**Search**
- It tries one total of ticks after another and remembers why everything in front of a list failed, so lists that would fail for
  the same reason are skipped. (e301bdf51)
- It picks the faces most lists go through by itself and solves to them first, so anchors are optional. (4bf1e9fcf)
- Only moves that a route within a rising limit on its ticks can use are listed. The whole Linkcraft II map to b22 could not be
  listed before; now it gives the known 97 ticks. (c33a86218)
- A whole route is proven impossible at full strength, or its path found, before the slower local solve. (f326f8205)
- A whole route starts with the way past the walls it was found by; some routes that work were dropped without it. (10e6b2d1d)
- The time limit and cancelling also stop the listing of moves. (350dfff79)

**Moves and limits**
- Nobody arrives faster than the real speed limits: 0.5004 blocks a tick on the ground and 0.407 in the air. It was up to 0.7 on
  the ground. (0aecb1e25)
- A step, boost, blip, walk-off or step over is one move per edge, not one per free area beside it. (b53dd6962, f3cc28386)
- Moves whose take-off and landing are out of reach of each other are left out: 101,396 instead of 256,088 on the map around b1 to
  b22. (e72d6849d, 7db93ed35)
- A step across an inner corner that was missing is listed. (0a4995cc3)
- The rows for the earliest ticks are aimed at every face in turn; a big start face used them all up. (0f43ae629)
- A move is tried alone the first time a row goes through it, and once a run for each way to arrive. (2a046cb12, 47e18949d)

**Repair and replay**
- A hit is passed on any side of what was hit, at that tick, so no way past is left out. A repair gets 5,000 solves instead of
  400, except for a whole route. (fe9a39fb1, b4c2e9908)
- Missing floor is passed the same way, also under a step or blip that ends over it. That could stop the whole run.
  (8093dfa2e, 1935aea1e, a43fc4358)
- A run tick past a low corner is no longer taken for a step, or led around the corner as around a tall wall.
  (df8154d69, 27cb4254f)
- A list's repair begins with the way the shorter list got through. (f3747cb7a)

**Speed**
- Listing the moves of a face with many rectangles takes less time and memory. One floor of 259 rectangles took 7.5 GB for a
  moment. (148448332, 33dcae3a0)

**Report, checks and cases**
- A whole route proven impossible counts as settled in the report, not as open. (241d4b791)
- New `pkc_backward_courses quick` and `full`: random and real courses against random play, the search without its shortcuts and
  known clear paths. (26e70294b, 82eb0d263)
- New cases: the Linkcraft II map to b22 and to the first ladder, its stretches, and stretches joined together.
  (d43262765, 26e70294b)

## 2026-12-28: the backward search ([#32](https://github.com/arvind-murty/ParkourCalculatorMod/pull/32))

**Search**
- New `pkc_solve --search backward`: lists of moves from the goal back to the start, solved over the whole course at once. The
  forward search stays the default. Saving, resuming and records don't work with it. (7f1f27ed3, 9d63cdc9e, 42a3de885)
- `tools.profiling` writes a one-page report: the route move by move, the walls it is kept off, whole routes left open and what was
  tried. (42a3de885)

**Repair, shared with the forward search**
- Missing floor is a hit like a wall. Only the backward search asks for it. (bf02a3db2)
- Every opening of a wall is a way past, offered on every move, also when the player was already beside the wall's end.
  (933ee1196, b1082e057)
- A jump's run ticks count as part of it when it goes past a wall, also after a step or blip.
  (49b7872d1, 3f59037a7, 3c982f8aa)
- A corner's skipped ticks are tried again when a later hit needs one, and only a clean route rules them out.
  (a71acb140, 5fa9d2aa3, 4d9bc631e)
- Coming down past a face's end no longer holds the player in front of that face a tick too early. (d33460239)
