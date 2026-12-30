# The backward search

A second way to search a course: from the goal back to the player's start, over the whole course at once. Code:
`search/backward/`. `pkc_solve --search backward` (`SolveCaseOptions::search`) runs it instead of the
[anchor DFS](ANCHOR_POLICY_DECISIONS.md), which is the default. One never follows the other (owner, 2026-12-28: "no
fallback").

## Places and moves

`backward/moves` makes everything the search works with, each move once, off one place at a time (`MoveLister`): a large map has
hundreds of thousands of moves, nearly all where no route within reason goes. [Within a limit](#within-a-limit) says which
places get theirs.

- **A run makes each move once** (`CourseMoves`, `MadeMove`), also when it [solves to faces on the way](#faces-on-the-way):
  what a move is depends on its launch alone, not on the goal or the anchors, and so do the targets the map is made of. A
  search only adds its own numbers and which anchors the move visits (`PlaceMove`). A move that ends on a pretend face over
  its goal ends on the goal there, and on the pretend face for every other search.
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
  floor of 259 rectangles takes gigabytes, and few of its rectangles are in reach. An ending has to be in reach of its start
  too, such as the spot under a ceiling where the head hits: from a small ceiling over a big floor little is.
- **Moves that differ in nothing but their rectangles are one move**, held to the box around them. The parts of the box
  with no floor are the repair's to go round, like a wall. So a row of moves that is impossible with the box is impossible.
  Only the box is worked out for each pair of rectangles, and each move is built once: a large floor has millions of pairs.
- **A way up over an edge is one move per edge** (owner, 2026-12-29): a step, a slab boost, a blip and a blip up onto a higher top
  (`entered_by_edge`, `movement/transfer_variants`). The tick before, the player is outside the edge; the tick after, in the box
  around the parts of the top within a tick's move of it. They meet its side between its two ends, as only that makes
  Minecraft step: X moves before Z, so at an edge facing x it is the z before the tick that lies between them, at one facing z
  the x after it. Edges that touch on one line are one, a gap or a wall parts them. What stands beside the edge is the
  repair's to go round, like the parts of the top without floor. A level step and a step over go onto their top the same way,
  and a corner's moves are one per corner.
- **A way off a face is one move per edge too** (owner, 2026-12-29): a walk-off, a level step and a step over
  (`ways_off_by_edge`). On the tick that takes them off, the player ends past the edge's line, in a free area along the edge
  and within a tick's move of it. The areas differ mostly farther off, so nearly every edge has one; where another part of
  the face is that near there may be more, as none may hold its floor. The player isn't held between the edge's ends: a
  walk-off meets no side, so round the end they left over the next edge and still walked off. A wall along part of an edge
  parts it like a gap: each open part is a move of its own and ends at the wall, which no run tick gets past. A move tried
  alone isn't checked on the tick that takes the player off, which is the move's before it: a wall there shows once that
  move is in front.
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
- **Always hits:** the loop ended without one. The ways past a hit leave none out, so nobody gets past the scene with these
  moves, but for [what is left to the generator](#what-can-lose-a-route).
- **Undecided:** the tries ran out (5,000 solves, 400 for a whole route at full strength), a check failed for another reason
  than a hit, or the moves don't compose. An undecided list is kept.

**The sides of what was hit, at that tick:** a way past a hit says on which of its four sides the player is on the hit's tick,
and nothing of any other tick (`ArrivalRepair::sides`). Every path that doesn't meet it on that tick is on one of the four, so
none is left out, whatever order of sides it goes past in: the next tick's side is for the next hit to say.

- **A wall** is passed by a tick whose x after is beside it, or whose z before and after are both in front of it or both behind.
  A run tick [past a low block](STEPPING_CASES.md#walking-past-a-low-corner) only needs its z after there (`walks_past`). When an
  underside leaves the path that hit no room for that, one on a side of the underside may have it, so its sides count too. When
  such a tick ends on another low block, the replay names only the first, and the sides are those of the one it ends on.
- **A top or an underside** is met by the tick's Y move, which comes first: its sides are held where the tick starts.
- **A tick that steps** has to meet some solids and miss others, at its feet and at the height the step rises to, and the replay
  names only a side it stepped from. So each of its ways puts the tick's start or its end on the other side of one side of a solid
  it passes or steps onto, back in over that solid too (`step_sides`).
- **Missing floor** is passed by the sides of the missing part, where a tick that needs floor starts, and where a step ends the
  list.

A side the list can't reach by then is left out without a solve. The same hit again at the same tick isn't the end of a branch as
it is [elsewhere](AVOIDANCE_PASSAGES.md#the-repair-tree): a way passes one block of a joined wall, or one rectangle of a missing part,
and the path may meet another.

These ways go through the loop by `RepairOptions::ways_past`: hits and ways wait in one order, by how far the rows moved the
path in all, the least first, and every one is followed. Each solve asks for any path: nothing ranks them, and where an
unfinished list starts is up to the move in front. No hit is left to a move behind the list: it is on every path of a longer one
too.

**The shorter list's way:** an unfinished list first begins with the rows the list without its first move got through with
(`RepairedList::way`), their ticks counted back from the end, for three solves per arrival. When that gives no clear path it
is repaired from scratch: the new move may need another way round. So a way can make a list clear, never drop one.
A whole route solved at full strength begins with the rows it got through with as an unfinished list in the same way, which
saves finding them again.

A wall hit in an unfinished list's first jump **waits** for the move put in front when the player may begin on either side of
that wall (owner, 2026-12-27); from the landing on, the scene is still checked.

Running out of time or being cancelled is never a verdict: the `Timeout` passes through the loop.

## Limits

What rules a list out without a repair, or puts it later in the queue (`backward/limits`). Each only ever leaves out what no
route can use, as far as "always hits" can be trusted ([below](#what-can-lose-a-route)):

- **Moves that hit alone**, from the fastest start anywhere on their place with every way past tried. The answer is kept for
  each way to arrive and holds in every search of a run (`TriedAlone`), so only a new way asks for more solves. One way that
  is clear or undecided keeps the move. The 5,000 solves are for all of a move's ways together, in the whole run. Off faces
  of up to 50 edges the most one took is 527; off a very large one it can take far more and stay undecided (S44 of the
  [deferred work](../DEFERRED_WORK.md)). A move onto the goal of a search to a face is asked by itself, as a touch counts
  there.
- **Fastest arrivals** on each place: no more than the fastest move onto it, started no faster than the place before allows,
  and never more than an air tick leaves (`kFastest`, 0.407 x 0.91). The tick a list begins behind moves at most 0.407 in the
  air and 0.5004 on the ground (`most_moved`), so behind a run tick the player is slower. These hold on ordinary ground only.
  A move is tried from many ways to arrive at once, in the box around them, and the box is halved only while it still promises
  more than any single way gives.
- **Failing beginnings** (`FailingRuns`). Of a list that is impossible or always hits, halving finds how few of its first moves
  already fail, and every list that begins with them is out. Rows that turn out impossible give impossible runs too, by the
  shortest of at most eight moves they end with.
- **Earliest ticks** for each place and each move (`EarliestTicks`): rows of moves from the player's own start and from each
  anchor on, without the scene. They are aimed at one face after another, the nearest first: the row with the least ticks so
  far plus the least own ticks still to go is made longer first, so a big start face doesn't use them up. From the start they
  are aimed as far as the goal, from an anchor only at the faces before the one after the next, whose own rows tell as much
  from there on. All faces share an anchor's rows. Each aim ends after a number of rows; past them every further move takes
  its own ticks, so a cut only makes a tick too early. No row is made that can't be on a route within the limit, and what
  can't comes never (`kNever`). No row goes through a move that hits alone, which would make a tick too early: a move is tried
  the first time a possible row would. So the rows from the player's own start stay when moves are added and when the limit
  rises. Those from an anchor are made again when the ways to arrive on it change, or the fastest of them.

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
- More rows are made by counts of work, never by the clock, so a run repeats exactly. Within a limit no more are made once
  they don't bring the goal's earliest tick up: each batch is four times the last, and what it then still leaves out are few
  lists.
- A list and a beginning that [meet](#meeting-in-the-middle) make a **whole route**. It is repaired from the player's exact start
  first, as an unfinished list is, and solved at full strength unless it always hits. That path goes back into the repair
  loop, which checks it and repairs on. The first route that works is the answer (owner, 2026-12-28).
- The full-strength solve is local, so its "no" means not proven, never impossible: the search goes on, and the result names
  such routes (`BackwardResult::open`).
- **A failed route speaks for others like it** (`splits_of`, `gets_as_far`): those with the same moves behind a landing on an
  anchor, or on [a face with a search of its own](#faces-on-the-way), whose opening up to there takes as many ticks and gets no
  farther. That is the most and least x, z, speed in x and speed in z it can end with, within 0.001. The one that failed is taken
  as far as it gets on the way round the walls its own repair found, the other as far as it would get without walls: another way
  round them may get farther than the one found, and measured too short it would be left out for one that got less far. They
  stay open without a solve of their own.

### Meeting in the middle

Making every list longer all the way back would go over the same openings again and again, mostly for lists that no real start
gets to in time. So lists stop at a tick, the **cut**, and are put behind the rows of moves from the player's own start that
get there (`backward/beginnings`).

- **Every route of a total has one move that begins before the cut and ends at it or later.** A list of that total whose next
  move in front would be that one isn't made longer. It asks for the beginnings that end with such a move, on its place, at
  the tick it begins on. Each pair is a route of exactly that total, so none is left out and none is tried twice. It needs no
  anchor or face that every route passes.
- **Only beginnings some list can still use are made longer.** From the lists that ask, the moves' own ticks give the last
  tick at which standing on each place is still of use. The beginnings are one tree, solved from the exact start without the
  scene, each at most once in a run.
- **The cut is chosen at the start of each total** (`choose_cut`) and goes later while the solves for beginnings and pairs stay
  below half of those for lists, plus some to begin with (`BackwardOptions::free_solves`). Pairs are counted before any is
  tried. On the first totals few lists ask, so any cut looks cheap: it moves at most ten ticks a total, and goes back when a
  total takes more than was left. The lists of that total are then taken from the goal again; verdicts, beginnings and the
  pairs already tried are kept.
- **A list asks again at every later total**, so with a list that stays and a start that can reach it the search has always
  something left to try. It ends without a route only when no list stays.
- **When [the limit rises](#within-a-limit)**, every route within the old one was tried, so lists ask only at greater totals. The
  beginnings are kept: one that ends on a place without its moves, or with a move that hits alone, waits, as the place may get
  its moves and the move may be judged again.

### Faces on the way

Each further tick a route needs costs 1.7 to 2 times the lists of the one before. The earliest ticks come from rows without the
scene, so behind a stretch with many walls they can be ten ticks too early, and all those ticks are paid for. So the search
finds out by itself when a player can really be on the faces its routes go through (`solve_to_faces`):

- **Which faces:** before a new total, once it has taken 100,000 solves without a route (`BackwardOptions::before_faces`).
  Of the lists that reach back at least as far as a face, at least half go through it (`kMostLists`), and they are over 2%
  of all; both are counted by the lists' solves.
- **How:** a search of its own from the player's start, with that face as the goal and only the anchors before it. It follows
  the same rules and may ask for faces itself. The faces are taken in the order a route comes to them, so one's ticks help the
  next.
- **How much work:** all of them together get as many solves as the search that asks has taken by itself. One that runs out
  stops and goes on before a later total (`Search::go_on`).
- **A blip counts as being there** (owner, 2026-12-29: a blip is normal movement). Whoever blips over a face, or steps up from
  it as they land, comes down on it at that tick, the same tick a plain landing takes. So the last landing of such a search may
  do either (`ListRepair::touch_ends`). The course's own goal has to be stood on.
- **What it tells** (`KnownTicks`): nobody comes down on the face before the tick of the first route that works, or, stopped,
  before the total it was at. A whole route whose repair ended undecided may work, so the tick never passes one. This holds in
  every search of the run, for each route that visited at least the anchors it asked for. The earliest ticks take it in
  (`EarliestTicks::take_known`), and a search begins with the limit it gives.
- **It holds for a move that blips over the face or steps up from it too**, an anchor's as well, so the move can't end sooner.
  That needs a plain landing on the face in its place: from the same place, in as many ticks, with the same pushes and with
  limits that allow each of its paths (`plain_landing`). Nearly every such move has one.
- **Where it doesn't hold:** a search to a face leaves out some routes that were over it before: those that touched it before
  the last anchor it asked for, those that came down on it by a move with no plain landing, and those that blipped over it
  but came down on a lower face. Such a route may land there again sooner than the tick says. So what holds for every route is
  the lesser of the tick and the earliest it could be back by its moves' own ticks (`lands_again`). It doesn't hold either for
  an anchor touched before a move's last tick, as in a slab boost.
- **The earliest tick the asking search has** for the face is the limit the new one begins with. From the course's own search it
  is told to all as well. From a search to a face it isn't, as that one leaves out routes over that face.

**A known route comes first** (`try_known`): once a route to a face is known, a list that begins there at just that tick is tried
behind it before any other beginning. The two may be the whole route already, and then the last total is over much sooner. It is
one of that total's pairs, so nothing is left out and it isn't tried again.

All searches of a run share its time, its solver calls, [its moves](#places-and-moves) and what those gave
[when tried alone](#limits). Each has its own places and works out its earliest ticks itself. The result's counts are the
course's own search's, its seconds are of all.

This helps where routes meet: a fast route that passes the last such face late still costs its last ticks in full. Places with
many ways round each other have no such face.

## What can lose a route

Heuristics are kept to as few as possible, to be more sure the route found is optimal (owner, 2026-12-28). Every rule that
can leave out a possible route is listed here. The answer has the fewest ticks the moves allow, except for:

- **What the ways past a hit don't cover** ([above](#repairing-a-list)): they stay 0.0001 off a side, so a path that has to pass
  closer is lost. A step that only works by meeting a solid this path misses, other than the one it steps onto, isn't offered. A
  hit that fits none of the rules gets the generator's ways, which can leave some out. So "always hits" is no proof, and one wrong
  verdict leaves out every list that begins the same way ([failing beginnings](#limits)).
- **Backward edges.** For each landing rectangle the generator sorts the edges a move can cross into forward, side and
  backward (`leave_class`: the landing lies wholly past the launch face's far side), and makes the backward ones only when
  none of the others is in reach. Here in reach means a player could get there from anywhere on the face at any speed, so a
  launch rectangle seldom gets its backward ones. This holds for walk-offs, grinds, corner jump cancels and a slab boost
  that steps up again on its landing. The label ignores how long the fall is, so a long one that comes back past the face
  is left out. Kept as it is (owner, 2026-12-28).
- **The reach between faces is rounded** (`reach_radius`: 0.7 blocks for a jump tick, 0.5 for a run tick, 0.4 for an air
  tick). On ordinary ground the most is 0.698, 0.5004 and 0.407 (owner, 2026-12-28), so the rule is up to 0.012 short for
  jumps of 2 to 4 ticks and walk-offs of 2, and generous for longer ones. It doesn't hold on ice or slime.
- **The full-strength solve of a whole route is local**: it can miss one that is possible (`BackwardResult::open`). Missed on
  the way to [a face](#faces-on-the-way), it makes that face's tick too late, for every route through it.
- **A whole route left out for [one like it](#the-search) that failed** at full strength. Its opening gets no farther in any of
  eight directions, but could still end in a way the other's can't. Of the known routes this was measured on none is lost;
  looser comparisons lose some.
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
  solves of the limits, of beginnings and of a pair before its repair aren't calls.
- **A stopped run** (time, calls, cancelled) ends without a route and reports what it had: every list of fewer ticks than
  `totalTicks` was judged. Time and cancelling stop it while it makes the map too; then it has no moves.
- **`initialJumpInputs`:** a whole route whose first jump comes on another input is passed over (`within_caps`).
- **Refused with it:** `--resume`, `--save-progress`, `--records` and `--debug`. The search keeps no state to go on from.
- [What its report holds](../RESULTS_AND_DEBUGGING.md#backward-reports).
