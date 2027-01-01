# Solver changelog

What changed in `pkc_solve`, newest first: one entry per change, under the pull request that brought it. It is about the
[backward search](docs/design/BACKWARD_SEARCH.md) and the code it shares with the forward search; what only the forward search
does is summed up in one entry at the end of a section. The [open-pr skill](.agents/skills/open-pr/SKILL.md) writes the entries
and has the rules for them; the hashes are the commits to read for more.

The backward search came with #32. Sections before that have the shared changes it still builds on, not ones replaced since.

## 2027-01-01: wall hits without the memory ([#39](https://github.com/arvind-murty/ParkourCalculatorMod/pull/39))

**Search**
- The walls a tick can hit are listed once for all moves and ticks at the same heights, not copied for each. The whole map to B22
  peaks at 2.7 GB, not 32.6, and smaller courses at about half or three quarters of what they did. Routes, ticks and solves are the
  same. (0d50e3b4e)

## 2027-01-01: wall hits on purpose and weaker key presses ([#38](https://github.com/arvind-murty/ParkourCalculatorMod/pull/38))

Five of eight real courses get 1 or 2 ticks faster, for 24% more instructions over all eight. Without hits and presses they take
28% fewer than before, with the same ticks.

**Moves**
- The player may run into a wall on purpose, which takes all speed on one axis at once. A hit is asked for only where moves fail
  without one: every wall, on every tick, also both walls of an inner corner and low walls the game doesn't step over.
  `--no-wall-hits` leaves them out. (a7aa5a417, c0924f179, 8cab22f95, 2b74e96a8)
- Where moves are impossible because every key press pushes too far, one tick may be a strafe jump or S+A without sprint.
  `--no-weaker-presses` leaves them out. (2e1790df0, 05e6b812e, 6c0400347)
- A grind reaches a ceiling up to 1.1 blocks past the floor it leaves, not 0.7. Jumping into a tunnel a little higher than the
  player behind a gap had no route. (257b48414)
- The count of ticks to the goal knows steps and slab boosts over an edge that a lower block covers, as the list of moves does since
  #36. Such a move could be left out. Both now ask one rule, and the search stops with an error if they ever disagree.
  (c8fe7d4cb, 47d07adb2)

**Search**
- A route that is impossible at full strength teaches which few moves are to blame, and no other route with them is tried.
  (dbc73a942, 1b32ada70, 4916074d4)
- A search to a face on the way first solves to faces inside its own stretch. (41994e847)

**Repair and replay**
- A step up rises no farther than under any block over the way. The replay could step into a small gap where Minecraft 1.8.9 stops
  the player. (cfbba694d)
- A step up from a floor the player should have left no longer leaves the repair without an answer. (308cbfc6c)

**Report and checks**
- The report lists repairs that ended without an answer, the dearest first: why, which moves, and how much work followed from them.
  (308cbfc6c, 8bb088697)
- `pkc_backward_courses` checks courses with wall hits too; `plain --no-wall-hits` leaves them out. (a7aa5a417, 6c0400347)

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
- A corner's skipped ticks are tried again when a later hit needs one, and only a clean route rules them out.
  (a71acb140, 5fa9d2aa3, 4d9bc631e)
- Coming down past a face's end no longer holds the player in front of that face a tick too early. (d33460239)

**Forward search only**
- Siblings are programs with the same inputs and landing, wherever they launched from, and are compared only with those aiming at
  the same landing. (32957a368, f5d971e59)

## 2026-12-27: wall repair finds the ways it missed ([#31](https://github.com/arvind-murty/ParkourCalculatorMod/pull/31))

**Forward search only**
- A way past a wall's end is offered on every move, a jump's run ticks count as part of it, and the same hit twice is first
  repaired further. The backward search has had its own ways past a hit since #33. (5c3baeda7, 727aa6475, 29f0981de)

## 2026-12-27: the missing step moves ([#30](https://github.com/arvind-murty/ParkourCalculatorMod/pull/30))

**Moves**
- A step across a gap onto a top as high as the feet, or up to 0.0784 lower. (0e528ceec, 5c0aef59d)
- A run tick can step over a notch of its own face. (9666e9a67)
- A slab boost can step up again on its landing tick: a stair of two half blocks takes two ticks instead of three. (4ecb17bb3)
- Ending just above the goal or an anchor reaches it after every blip and step, not only a blip up. (9a7cf57e6)

**Forward search only**
- Landings that a faster one beats are dropped, a move is backward only when it gives up more than 30% of the last one, and going
  past a wall aims at one of its openings. (61e602abe, 3272a084b, 80596db37)

## 2026-12-26: no arbitrary limits ([#29](https://github.com/arvind-murty/ParkourCalculatorMod/pull/29))

**Search**
- A run ends at its time limit, or at `--max-solver-calls` when given. The limits on inputs, jumps, run ticks and queued programs
  are gone; case files that set them still load. (7756b8508, 503c02a61)

**Forward search only**
- Turnarounds stop at 11 run ticks, at most three hops onto one face are held, and moves that differ only in overlapping rectangles
  are tried once. (503c02a61, 45ed8c8cb, 0c5f3f74b)

## 2026-12-26: every move is built whole ([#28](https://github.com/arvind-murty/ParkourCalculatorMod/pull/28))

**Moves**
- Every move is one choice from the ground to its landing. Ceiling hits, grinds and corner jump cancels no longer go on from
  mid-air. (5defee476, a733c17ce)
- A launch's transfer table lists every move it can make, with the rectangle or edge each one uses, and moves are built only from
  it. (54e140f78, f7aa0be72)
- Each move's heights are simulated once, for all programs that use it. (123235004, 7ff11954f)

**Forward search only**
- Siblings are solved together and only the competitive ones expanded, each landing face has its own limit on run ticks, and hops
  under a ceiling have to fit. (b2feac7f6, e4ffb6b55, 3dae2bd93, fc55b5fee)

## 2026-12-24: our own solver for relaxed solves ([#27](https://github.com/arvind-murty/ParkourCalculatorMod/pull/27))

**Numerics**
- Relaxed solves run on the tick solver, which goes through the ticks instead of factoring a matrix. No search solve calls Clarabel
  any more; the tests check against it. (e76ba7733, c011e8b7d)
- So do the full-strength answers for alarmed points, about five times faster on the same requests. (b7370ec33)
- A solve without a goal asks for the most room its limits can keep, which leaves far fewer cases undecided. (8512fdd6b)

**Speed**
- Programs and solved results no longer keep second copies of their data, and keys are hashed from typed fields.
  (442a564e4, aa3adbcb8, 5e3b9b637)

**Forward search only**
- Reports are written a piece at a time, and only runs with `--save-progress` can be resumed. (c1f1c2b3d, 97133bf77)

## 2026-12-24: moves by rectangle and edge ([#25](https://github.com/arvind-murty/ParkourCalculatorMod/pull/25))

**Moves**
- A face's places are its largest rectangles, and each one a move can use makes its own program. An L-shaped top used to be cut into
  strips. (f820d875e, 3e68ae527)
- A face is left and entered by its open edges: a walled part is no way, and a notch is one way. L and U shaped faces get walk-offs,
  which they didn't have. (aa574c2d1, 21f5fbc85, 60c3242b5)
- A slab boost is one move that lands on its higher top. (f20b18428)
- After a blip up or a corner blip, the next move starts from the height the player kept above the face. (c313a802e)
- How far a face is in reach goes by the ticks it takes to land on that face, not by the longest flight; walk-offs have their own
  reach. (02e1c96fd, 4c3c6bb1f)
- A blip up onto the goal completes it. (f8f43c2d5)

**Physics**
- Vertical speed under 0.005 counts as zero everywhere, horizontal speed never does. (86e2a4800)

**Repair and replay**
- Contacts that a program doesn't plan are found by the replay and repaired, not avoided before any solve.
  (d52ef562e, 055590ed7)
- A low ceiling over the take-off of a step, slab boost or corner jump cancel is found after the solve and repaired like any hit.
  (2e3ddd5c4, cfcb8c094)

**Forward search only**
- Backward moves are held back instead of dropped, guides are nearest edges instead of points, and node solves score the position a
  tick past the end. (cf09d037d, 6c69fe00e, 02ad7fffb)

## 2026-12-08: every hit is repaired ([#23](https://github.com/arvind-murty/ParkourCalculatorMod/pull/23))

**Repair**
- A hit on an earlier part of a program is repaired like any other. The rows a repair chose stay. (944452e46)
- A full-strength answer that clips a face is repaired; it was dropped. (64777dcaa)

**Forward search only**
- Going past a wall and staying back have fewer variants, a clip in the last movement can wait for the next one, and the learned
  search has its research tools. (048c993a1, 662ae568e, 57e7329f4)

## 2026-12-06: faces instead of blocks ([#20](https://github.com/arvind-murty/ParkourCalculatorMod/pull/20), [#21](https://github.com/arvind-murty/ParkourCalculatorMod/pull/21))

**Scene and replay**
- A scene has one table of named faces, and moves, hits, goals and reports name those instead of blocks.
  (4496fe179, 08879caa2, f48ed3037)
- The replay collides the player's position with these faces, only with those in reach of the last launch. (122c9d243, 765820743)
- Each top's faces in reach and its step neighbours are worked out once, up front. (c2ec992d6)
- A scene can have more than 64 blocks. A block with several boxes has to be given as one block per box.
  (2bfabbdf1, 8a7075822)

**Repair**
- Each face hit is avoided by itself, in a tree of repairs. (0473fb841)

## 2026-12-05: typed values ([#18](https://github.com/arvind-murty/ParkourCalculatorMod/pull/18))

**Report**
- Numbers are written as reals and empty optional fields are left out. Inside, typed structs replace JSON values. (47ffe22e3)

## 2026-11-30: search records ([#15](https://github.com/arvind-murty/ParkourCalculatorMod/pull/15))

**Forward search only**
- `pkc_solve --records` writes a line for each candidate the search checks and for what became of it. (6a3d109f1, fbcb27b32)

## 2026-11-29: the solver is C++ ([#11](https://github.com/arvind-murty/ParkourCalculatorMod/pull/11), [#13](https://github.com/arvind-murty/ParkourCalculatorMod/pull/13))

**Search**
- The Python solver is gone. `pkc_solve` runs a case, `pkc_ipopt` one fixed problem, and `pkc_report` prints a report.
  (4fe7a78ae, 9d801aeaa)
- With a case's `work_only`, only counts of work end anything, so a result doesn't depend on how busy the machine is. (9d801aeaa)

## 2026-11-23: full strength ([#12](https://github.com/arvind-murty/ParkourCalculatorMod/pull/12))

**Numerics**
- A relaxed answer with a jump tick more than 10% short of a full push is solved again until every tick is at full strength, without
  IPOPT by default. (25f7fc623, b8ec4e429)
- A route is solved at full strength before the search commits to it. (4192416fd)
- An outcome that stays unknown counts as infeasible and isn't tried again. (4b0d9f178)

## 2026-11-23: corner blips and one margin ([#10](https://github.com/arvind-murty/ParkourCalculatorMod/pull/10))

**Moves**
- New corner blip and corner blip up: past a block's corner, keeping the landing height. (aaabeb34c)
- A corner jump cancel needs a top to land on just past the corner. (77738297f)
- A blip keeps clear of the higher block; the version that hits its wall is gone. (18e0b0d48)

**Numerics**
- One margin (0.0001) for every row the solver plans and one tolerance (0.0001) for every replay check. (a2f9f1e3e)

**Forward search only**
- No backward moves at ordinary decisions, and hits on settled stretches are repaired. (513f249f9, cf175f1a5)

## 2026-11-22: merged faces ([#9](https://github.com/arvind-murty/ParkourCalculatorMod/pull/9))

**Moves**
- Touching tops at one height are one face, with one landing or step onto it instead of one per block. (e8f3d6522, 73d4489a9)

**Forward search only**
- The older searches are gone; the anchor search is the only one left. (2bd619517)

## 2026-11-21: programs share their beginnings ([#6](https://github.com/arvind-murty/ParkourCalculatorMod/pull/6), [#7](https://github.com/arvind-murty/ParkourCalculatorMod/pull/7), [#8](https://github.com/arvind-murty/ParkourCalculatorMod/pull/8))

**Speed**
- Adding a move traces only its new ticks and shares everything before them. (75a0f4c64)

**Repair**
- An obstacle is dealt with only once a solve hits it, not all of them up front. (c2b2a3d21)

**Forward search only**
- Encounter groups, a least number of run ticks per move, and jumps back onto the launch face that have to fit it.
  (e9ca522c0, 8ccc9e497, d95a7c374)

## 2026-11-19: relaxed solves ([#4](https://github.com/arvind-murty/ParkourCalculatorMod/pull/4), [#5](https://github.com/arvind-murty/ParkourCalculatorMod/pull/5))

**Numerics**
- A solve lets each tick push less than fully, in any direction. That is a quicker problem, and every route that works at full
  strength also works in it. (ad2f8d397, b031bf0da)
- Only a jump tick more than 10% short makes an answer suspect. (944bfe546)
- The search runs without Java, on tables made from the mod's own movement code. (270947b82)

## 2026-11-18: geometry of the whole scene ([#3](https://github.com/arvind-murty/ParkourCalculatorMod/pull/3))

**Moves**
- Landings, steps, ceilings and walls come from the exposed parts of the scene's merged surfaces, grown by the player's size.
  (20e581928, d44bab945, 4034945be)

## 2026-11-16: the first standalone solver ([#2](https://github.com/arvind-murty/ParkourCalculatorMod/pull/2))

**Search**
- A route solver outside Minecraft, in Python, with IPOPT for the solves and a replay to check them. (4bdd55eb9)
