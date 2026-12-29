# The backward search

A second way to search a course: from the goal back to the player's start, over the whole course at once. Code:
`search/backward/`. `pkc_solve --search backward` (`SolveCaseOptions::search`) runs it instead of the
[anchor DFS](ANCHOR_POLICY_DECISIONS.md), which is the default. One never follows the other (owner, 2026-12-28: "no
fallback").

## Places and moves

`backward/moves` makes everything the search works with, each move once, off one place at a time (`MoveLister`): a large map has
hundreds of thousands of moves, nearly all where no route within reason goes. [Within a limit](#within-a-limit) says which
places get theirs.

- **The map** (`backward/place_map`) comes first: every place there is, and the fewest ticks from it to the goal, without a
  move. `TransferTargets` (`movement/transfer_targets`) gives the targets of a place's transfer table with their fewest
  ticks, asking only whether the rectangles a move would stand in are in reach of one another. No move the table gives is
  missing there or takes fewer ticks. Where the distance to the goal takes longer, at a jump tick and an air tick in turn
  (0.5525 blocks a tick, with a block to spare), that counts: running across a face takes no tick by the moves alone.
- **A place** is a face, or a pretend face at one height (`Launch`). The height counts to every bit, since a move only goes
  on from the exact height it was made at. A pretend face is left on the next input, and at most one comes in a row
  (owner, 2026-12-26): a move from one to another counts only when some real face leads to that other as well.
- **Moves come from the launch's transfer table**, once per place, by `choices_from_anywhere` (`movement/generation`). They
  have to hold from anywhere on the place at any speed, so there is no reachability gate. They are what the open generators
  give in every rectangle of the face, standing there and one run tick later. The table limits each move to what one
  flight can reach between the two faces. Its rectangles count only when a player gets from the launch face to each of
  them, and from one to the next, in the ticks between: at the fastest anyone arrives, pushing as hard as they can
  straight ahead, on ordinary ground (`Travel`, with 0.01 to spare). That leaves out only what is impossible. The table
  asks this before it writes a rectangle's rows (`TransferReach`) and hands over one start at a time: written in full, a
  floor of 259 rectangles takes gigabytes, and few of its rectangles are in reach.
- **Moves that differ in nothing but their rectangles are one move**, held to the box around them. The parts of the box
  with no floor are the repair's to go round, like a wall. So a row of moves that is impossible with the box is impossible.
  Only the box is worked out for each pair of rectangles, and each move is built once: a large floor has millions of pairs.
- **An arrival** is a way for a row of moves to begin on a place: behind the last tick of any move that ends there (a run
  tick, a landing, a step or a blip), which starts and ends anywhere that move allows. The player's own start is one place
  and one speed and is kept apart.
- **Anchors** must be reached in their order. One passed on the way counts as reached, also from a pretend face over it. A
  move that skips one, or visits one already left, is no move from that state.

The order of places and moves is part of the contract, as ties between rows go by it: the start, the goal, then places in the
order they are found; a place's moves in the generator's order. Later ones come behind, so a number never changes.

### Within a limit

The search looks for a route of at most so many ticks, and only what such a route could use gets its moves. A place is within
the limit when its earliest tick ([Limits](#limits)) and the map's ticks to go from it are no more than the limit together.
Rows are aimed at every place found that has no moves yet, those still within the limit get theirs, and this goes on until
none is left.

**Nothing is lost:** take a route within the limit and the first place on it whose moves aren't listed. Everything before it
is listed, so the route's beginning is among the rows or past them, and the tick known for that place is no later than the
route's. The route goes on for at least the ticks to go. So the place is within the limit and gets its moves.

## Lists

A **list** (`backward/list`) is a row of moves from some place on, solved by the [tick solver](../reference/NUMERICAL_SOLVER.md#tick-solver)
with an open start: anywhere its arrival's tick can begin and end, at any speed up to the fastest arrival there. Two made-up
ticks in front of the list hold that start. A list from the player's own start is solved from that exact place and speed
instead, never with limits that close on one point: those leave the solver no room and it gives up on lists that are possible.

Each list's problem is the solver's own for the same moves as one program. Only a solve of the whole list may call it
impossible; solving its last move alone from where the shorter list ended can only say yes.

## Repairing a list

`backward/list_repair` runs the solver's [repair loop](AVOIDANCE_PASSAGES.md#the-repair-tree) with an open start; a wall hit and
missing floor are hits alike. Three verdicts:

- **Clear:** one arrival gives a path that gets past the scene.
- **Always hits:** the loop ended without one. For an unfinished list this is as good as the forward search's verdict and no
  proof: like there, only the best three ticks of each way past a hit are followed, ranked by how far back the list can start
  (`way_back`). A lone move and a whole route have every tick tried.
- **Undecided:** the tries ran out, a check failed for another reason than a hit, or the moves don't compose. An undecided
  list is kept.

A wall hit in an unfinished list's first jump **waits** for the move put in front when the player may begin on either side of
that wall (owner, 2026-12-27); from the landing on, the scene is still checked.

Running out of time or being cancelled is never a verdict: the `Timeout` passes through the loop.

## Limits

What rules a list out without a repair, or puts it later in the queue (`backward/limits`). Each only ever leaves out what no
route can use:

- **Moves that hit alone**, from the fastest start anywhere on their place with every way past tried.
- **Fastest arrivals** on each place: no more than the fastest move onto it, started no faster than the place before allows,
  and never more than an air tick leaves (`kFastest`, 0.407 x 0.91). The tick a list begins behind moves at most 0.407 in the
  air and 0.5004 on the ground (`most_moved`), so behind a run tick the player is slower. These hold on ordinary ground only.
- **Impossible runs of moves**, the shortest found, of at most eight moves.
- **Earliest ticks** for each place and each move (`EarliestTicks`): rows of moves from the player's own start and from each
  anchor on, without the scene. They are aimed at one face after another, the nearest first: the row with the least ticks so
  far plus the least own ticks still to go is made longer first, so a big start face doesn't use them up. From the start they
  are aimed as far as the goal, from an anchor only at the faces before the one after the next, whose own rows tell as much
  from there on. All faces share an anchor's rows. Each aim ends after a number of rows; past them every further move takes
  its own ticks, so a cut only makes a tick too early. No row is made that can't be on a route within the limit, and what
  can't comes never (`kNever`). The rows stay when moves are added and when the limit rises, but are made again once the first
  two limits are up to date: a row through a move that hits alone, or from too fast an arrival, makes a tick too early.

The first three hold for the ways there are to arrive on a place and the fastest of them, by the moves listed so far. When more
moves bring a place a new way to arrive or a faster one, what they ruled out from it is judged again.

## The search

`backward/search` takes the lists that end on the goal by the least total they could still have: their own ticks plus the
earliest tick their first move can begin. It puts moves in front of those that stay.

- **The limit rises by itself.** It starts at the ticks to go from the start by the map. Once every list within it is judged
  and no route works, it goes up by 4 (`kLimitStep`): the moves a longer route could use are added, the limits above are
  brought up to date, and the lists are taken from the goal again. A list that stays, stays, and one ruled out is judged again
  only as [above](#limits). The search ends without a route when no list could go on within a greater limit and no place is
  left without its moves.
- A list makes only the longer lists of the total at hand and comes back for the next total, so few lists wait.
- **A list's verdict never depends on the earliest ticks**, only on the list, its place and the fastest arrival there. So
  verdicts are kept when the search makes more rows for later ticks and starts over from the goal.
- More rows are made by counts of work, never by the clock, so a run repeats exactly.
- A list that reaches the player's own start is a **whole route** and is solved at full strength. That path goes back into the
  repair loop, which checks it and repairs on. The first route that works is the answer (owner, 2026-12-28).
- The full-strength solve is local, so its "no" means not proven, never impossible: the search goes on, and the result names
  such routes (`BackwardResult::open`).

## What can lose a route

Heuristics are kept to as few as possible, to be more sure the route found is optimal (owner, 2026-12-28). Every rule that
can leave out a possible route is listed here. The answer has the fewest ticks the moves allow, except for:

- **The best three ticks past a hit**, in an unfinished list's repair ([above](#repairing-a-list)).
  `BackwardCounts::hits_with_ticks_left_out` counts the lists dropped with ticks left out.
- **Backward edges.** For each landing rectangle the generator sorts the edges a move can cross into forward, side and
  backward (`leave_class`: the landing lies wholly past the launch face's far side), and makes the backward ones only when
  none of the others is in reach. Here in reach means a player could get there from anywhere on the face at any speed, so a
  launch rectangle seldom gets its backward ones. This holds for walk-offs, grinds, corner jump cancels and a slab boost
  that steps up again on its landing. The label ignores how long the fall is, so a long one that comes back past the face
  is left out. Kept as it is (owner, 2026-12-28).
- **The reach between faces is rounded** (`reach_radius`: 0.7 blocks for a jump tick, 0.5 for a run tick, 0.4 for an air
  tick). On ordinary ground the most is 0.698, 0.5004 and 0.407 (owner, 2026-12-28), so the rule is up to 0.012 short for
  jumps of 2 to 4 ticks and walk-offs of 2, and generous for longer ones. It doesn't hold on ice or slime.
- **The full-strength solve of a whole route is local**: it can miss one that is possible (`BackwardResult::open`).
- **A bug:** an anchor's rows for the earliest ticks start on its face only, not on a pretend face over it, so a route
  through one can be missed, or its moves never listed ([S41](../DEFERRED_WORK.md#explicit-deferrals-and-solver-follow-ups)).

So the answer isn't a proof.

Nothing else limits the inputs. Run ticks and jumps follow each other in any order and number, also hops on one face; every
way onto a step is made; none of the forward search's rules on run-ups, hops, sides or landings apply. What the moves
themselves don't cover is no route here: intentional wall hits, ladders, water, sneaking, a tick without W or sprint, two
pretend faces in a row (owner, 2026-12-26), and going back to an anchor already left.

## In a solve

`search/application` gives the search its services and turns its answer into the run's incumbent, which the same final
replay (`replay_witness`) checks as a forward one.

- **Solver calls** (`max_solver_calls`): a solve a list's repair asks for, or a whole route's at full strength. The small
  solves of the limits aren't calls.
- **A stopped run** (time, calls, cancelled) ends without a route and reports what it had: every list of fewer ticks than
  `totalTicks` was judged. Time and cancelling stop it while it makes the map too; then it has no moves.
- **`initialJumpInputs`:** a whole route whose first jump comes on another input is passed over (`within_caps`).
- **Refused with it:** `--resume`, `--save-progress`, `--records` and `--debug`. The search keeps no state to go on from.
- [What its report holds](../RESULTS_AND_DEBUGGING.md#backward-reports).
