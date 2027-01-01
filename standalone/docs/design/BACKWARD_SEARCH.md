# The backward search

A second way to search a course: from the goal back to the player's start, over the whole course at once. Code:
`search/backward/`. `pkc_solve --search backward` (`SolveCaseOptions::search`) runs it instead of the
[anchor DFS](ANCHOR_POLICY_DECISIONS.md), which is the default. One never follows the other (owner, 2026-12-28: "no
fallback").

## Places and moves

`backward/moves` makes everything the search works with, each move once, off one place at a time (`MoveLister`): a large map has
hundreds of thousands of moves, nearly all where no route within reason goes. [Within a limit](#within-a-limit) says which
places get theirs.

- **A move** (`PlaceMove`) goes from one place to another and says which faces and anchors it visits. One that ends on a pretend
  face over the goal ends on the goal.
- **The map** (`backward/place_map`) comes first: every place there is, and the fewest ticks from it to the goal, without a
  move. `TransferTargets` (`movement/transfer_targets`) gives the targets of a place's transfer table with their fewest
  ticks, asking only whether the rectangles a move would stand in are in reach of one another. No move the table gives is
  missing there or takes fewer ticks: a place the map lacks, or puts too far away, loses every route over it. So both ask the same
  four functions which edges a kind of move may cross (`ways_off`, `ways_onto`, `start_ways` and `blip_ways`,
  `movement/transfer_variants`), and the lister holds each move it makes against the map (`PlaceMap::contradicts`): one the map
  doesn't know stops the search with an error. What a new kind of move has to touch is in
  [development](../DEVELOPMENT.md#a-new-kind-of-move). Where the distance to the goal takes longer, at a jump tick and an air tick in turn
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
  around the parts of the top within a tick's move of it. They meet its side between its two ends, or would without a lower
  block in front, whose side makes Minecraft step as well: X moves before Z, so at an edge facing x it is the z before the tick
  that lies between them, at one facing z the x after it. Edges that touch on one line are one, a gap or a wall parts them. A
  step, a level step and a slab boost go over an edge whose own side a lower block covers, too: a thin stair in front of it, or a
  block beside the top that the player meets on their way round its corner. The other moves have to meet the edge's own side, so
  theirs has to be open at the feet. What stands beside the edge is the repair's to go round, like the parts of the top without
  floor. A level step and a step over go onto their top the same way, and a corner's moves are one per corner.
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
- **Undecided:** the tries ran out (5,000 solves, 2,000 when asking whether a [wall hit](#planned-wall-hits) helps, 400 for a whole
  route at full strength), a check failed for another reason than a hit, or the moves don't compose. An undecided list is kept. `RepairedList::undecided_by` says which of these it was, and
  a report counts all such repairs by it and by their moves without hits and presses (`undecidedRepairs`), the dearest first: the
  solves they took, and the lists judged later that have those moves in them, with theirs. That is no more than following them cost,
  as some of those lists would have been judged anyway. Where it is a large part of a run's solves, settle them sooner.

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
is repaired from scratch: the new move may need another way round. So a way can make a list clear, never drop one. The path
without any rows is solved once for both, and the list's program is made once. The search has asked just before whether the
list is possible, and hands on the paths that gave (`ListRepair::first_paths`).
A whole route solved at full strength begins with the rows it got through with as an unfinished list in the same way, which
saves finding them again.

A wall hit in an unfinished list's first jump **waits** for the move put in front when the player may begin on either side of
that wall (owner, 2026-12-27); from the landing on, the scene is still checked.

Running out of time or being cancelled is never a verdict: the `Timeout` passes through the loop.

## Limits

What rules a list out without a repair, or says how soon it can begin (`backward/limits`). Each only ever leaves out what no
route can use, as far as "always hits" can be trusted ([below](#what-can-lose-a-route)):

- **Moves that hit alone**, from the fastest start anywhere on their place with every way past tried. The answer is kept for
  each way to arrive (`TriedAlone`), so only a new way asks for more solves. One way that
  is clear or undecided keeps the move. The 5,000 solves are for all of a move's ways together, in the whole run. Off faces
  of up to 50 edges the most one took is 527; off a very large one it can take far more and stay undecided (S44 of the
  [deferred work](../DEFERRED_WORK.md)).
- **Fastest arrivals** on each place: no more than the fastest move onto it, started no faster than the place before allows,
  and never more than an air tick leaves (`kFastest`, 0.407 x 0.91). The tick a list begins behind moves at most 0.407 in the
  air and 0.5004 on the ground (`most_moved`), so behind a run tick the player is slower. These hold on ordinary ground only.
  A move is tried from many ways to arrive at once, in the box around them, and the box is halved only while it still promises
  more than any single way gives. They are worked out anew for each limit, but no solve is made twice: `SolvedSpeeds` keeps each
  answer by everything the solve knows, so it holds whatever is listed later.
- **Failing beginnings** (`FailingRuns`). Of a list that is impossible or always hits, halving finds how few of its first moves
  already fail, and every list that begins with them is out. Rows that turn out impossible give impossible runs too, by the
  shortest of at most eight moves they end with. An ending found possible is asked again only for a slower start: more speed
  or another way to arrive takes no path away. Whether a beginning always hits is asked once too (`Search::beginning_hits`),
  but that answer goes when its place gains a way to arrive or a faster one, which may get past the wall. How many ways there
  are doesn't tell: a new one takes the place of those it allows all of.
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

`backward/search` looks for a route of one total of ticks after another. For each it begins at the goal and follows the lists
back to the player's start, depth first (`Search::follow`): it puts every move in front of a list that could still make the
total, judges the longer list, and goes on from it before it takes the next one. A list that is judged keeps its verdict.

- **Why nothing in front of a list works is remembered** (`Reasons`). Once everything in front of it was tried, that is a
  reason: *in this state, a list that begins with these moves can't begin before this tick*. It names only as many moves as the
  failures in front of the list needed, often none, and holds for every list there that begins with the same ones. Those are
  skipped until a total lets them begin that late. The next total is the least one a reason still allows.

  | With a move in front the list | Its tick | Moves of the list it needs |
  | --- | --- | --- |
  | begins with a [failing beginning](#limits) of some length | never | that length, less the new move |
  | can't begin in time, by the earliest ticks or a reason | that tick, and the new move's ticks | as many as that looked at, less the new move |
  | was followed, and nothing in front of it worked | the tick that came back, and the new move's ticks | what came back, less the new move |
  | is, without a move in front, a whole route that doesn't work | never | as many as fail from the player's own start |

  The least tick and the most moves of all of them make the reason. What fewest moves say comes first when a list is looked up.
  A search that is stopped on the way leaves no reason for the lists it was in.
- **The limit rises by itself.** It starts at the ticks to go from the start by the map. Once no route within it is left, it goes
  up by 4 (`kLimitStep`): the moves a longer route could use are added and the limits above are brought up to date. A list that
  stays, stays, and one ruled out is judged again only as [above](#limits).
- **A reason outlives that rise** (`Reasons::limit_rose`), but its tick is cut to the first one a route past the old limit could be
  there at: that limit and a tick more, less the ticks to go. A route that is there sooner had only moves and ways to arrive that
  were listed. "Never" stays only when nothing was left out for the limit and no place gained a way to arrive. The search ends
  without a route when the goal's own reason says never like that, and no place is left without its moves.
- **A list's verdict never depends on the earliest ticks**, only on the list, its place and the fastest arrival there.
- Rows are made by counts of work, never by the clock, so a run repeats exactly.
- A list that begins at the player's start is a **whole route**. It is repaired from the exact start first, as an unfinished
  list is, and solved at full strength unless it always hits. That path goes back into the repair loop, which checks it and
  repairs on. The first route that works is the answer (owner, 2026-12-28).
- At full strength a [proof](../reference/NUMERICAL_SOLVER.md#full-strength-proof) comes first: it finds a path or rules the
  route out on that way past the walls. Only where it is undecided does the local solve run, whose "no" proves nothing. The
  search goes on after either "no". A route is settled when every way past its walls was ruled out; the result names the others
  (`BackwardResult::open`).
- **A route ruled out so teaches which moves it fails by** (`Search::learn_at_full_strength`). Halving finds how few of its first
  moves are impossible at full strength from the player's own start: the reason in front of the route needs no more. Then, of the
  last of those, the fewest that are impossible from every way to arrive on their first place at any speed a player has there. No
  list that begins with them is followed any longer, nor any the search is in (`Search::doomed`). A route may have a
  [hit or press](#weaker-presses) among them that a list the search is in doesn't have: that one goes on. To find the fewest, rows
  are tried from short to long, as a long row past many walls can take all its tries without an answer. Each is repaired like a list, with the proof at every step
  (`ListRepair::proof`), so every way past the walls has to be impossible; undecided teaches nothing. They hold until their place
  gains a way to arrive or a faster one, like [failing beginnings](#limits). The rows for the earliest ticks don't use them.

### Faces on the way

Each further tick a route needs costs 1.7 to 2 times the lists of the one before. The earliest ticks come from rows without the
scene, so behind a stretch with many walls they can be ten ticks too early, and all those ticks are paid for. So the search
solves to the faces its routes go through, to learn when a player can really be there (`Search::solve_to_faces`):

- **Which faces:** before a new total, once it has judged 500 lists (`BackwardOptions::before_faces`), and again when those are a
  tenth more. Of the lists that reach back at least as far as a face, at least half go through it (`kMostLists`), and they are
  over 2% of all.
- **How:** it follows the lists that end there just as those that end on the goal, one total after another. Places, moves,
  earliest ticks, verdicts and reasons are the same ones. The faces are taken in the order a route comes to them, so one's
  reasons help the next.
- **What it tells is a reason like any other** ([above](#the-search)), one that needs none of a list's moves: nobody stands
  there before this tick, whatever comes behind. It speaks of standing on that face with those anchors behind, not of touching
  it, so it holds for every route that does. A face that was a bad choice costs time, never a route.
- **Faces inside:** a search to a face solves to others in the same way (`BackwardOptions::solve_inside_faces`), by its own lists and
  after 100 of them (`kBeforeInside`). One face behind a hard stretch takes most of this work, each tick of its gap about 1.7 to 2
  times the one before. Faces that most ways through the stretch share leave two short gaps in place of a long one, and the course's own
  lists never reach back to them, so nobody else asks. A face is never asked for inside a search that is on the way to it.
- **How much work:** all such faces together, those inside too, may take three times the lists the course's own have taken
  (`kFaceLists`). One that runs out leaves the reasons it has and goes on before a later total. More pays on some long courses and costs
  on short ones.
- **A whole route there whose repair ends undecided** may work, so the search to that face ends with it and the tick stays.

The result's counts are of the course's own lists, its seconds, solves and undecided repairs of all.

This helps where routes meet: a fast route that passes the last such face late still costs its last ticks in full. Places with
many ways round each other have no such face.

## Planned wall hits

Running into a wall on purpose takes all speed on one axis for free, where braking costs ticks. The search plans such hits
(`backward/wall_hits`, owner, 2027-01-01: by default). `pkc_solve --no-wall-hits` (`BackwardOptions::wall_hits`) leaves them out.
No rule says where a hit is worth it: not by direction, distance or which block (owner, 2026-12-30).

**A hit is only asked for where moves fail without one.** A route with a hit has as many ticks as the same moves without it. If those
work, the hit isn't needed. If they don't, some run of them fails, and a hit outside that run can't help it. So every failing run the
search meets is asked for the hits that make it work, and only those lists go on:

- **Each total without hits first** (`Search::solve_to`), then once more with them, unless a route was found. Lists judged before keep
  their verdict. There are two sets of [reasons](#the-search), one of lists without hits and one of all; the least tick the second
  allows is the next total.
- **A list that fails by its first moves** goes on with each hit that makes these work put in, one list for each. It is judged and
  followed like any other. When it fails again further on, the longer run is asked for one more hit, so a route may have any number.
  A reason counts at least the moves of the run whose hits it used, and what the lists with a hit needed.
- **From the player's own start** a whole route is asked the same way.
- **Moves that are impossible only at full strength** are asked for hits too, but not with `--no-weaker-presses`: with hits alone
  they aren't, and none is left out for them ([S49](../DEFERRED_WORK.md#explicit-deferrals-and-solver-follow-ups)).
- **A move that hits alone** is a failing run of one move.

**Which walls** (`WallHits::on_tick`): on every tick of a move, on the ground, in the air or on the landing tick, each wall at the
height the feet are at when the tick ends. Parts in one plane that touch there are one wall, a gap parts them. A tick can hit one wall
on each axis.

From the ground and on a landing tick the game also tries the way from two heights above where the tick starts (`StaticScene::move`),
and takes one that goes farther. The first is 0.6 higher, or as far as there is room under a ceiling over the start. The second is as
far as there is room over the whole way, also under the upper part of the wall itself. So the wall has to stop the player at those
heights as well: else they go over a low one, under one that begins above their head, or into a gap between two parts. On a tick that
steps only those heights count.

Which walls these are depends on the tick's two heights alone, so the list for them is kept once and shared by every move and tick
(`WallHits::hits_of`; [memory](../PERFORMANCE.md#memory-of-the-backward-search)). In mid-air only the walls at the tick's end count, so
there it is shared by all heights between the same two ends of walls.

A wall that stands at every height the game may lift the player to stops them from anywhere. For the others it depends on the tick: on
ceilings over its start and over its way, and on what the lifted player meets. All of that is asked as the game does it, cell by cell
(`ticks_stopped_at`, `backward/stopped_ticks`):

- **The cells.** At given heights the game's answer depends on four numbers: where the tick starts and where it would end without
  walls, in x and in z. Cut wherever a block near begins or ends, they make cells in which the two lifts are the same everywhere, and so
  is what stops the plain move and each lifted one.
- **The answer of a cell.** Lifted no farther on either axis than the plain move: the tick ends at the wall. Farther on one and at
  least as far on the other: it steps, and there is no hit. Farther on one and less far on the other: it depends on the path, see
  the low walls below.
- **The hits.** Cells with one answer are put together to boxes, and each box is a hit: the tick starts within `Hit::starts` and would
  end within `Hit::ends`. On the wall's own axis that end is how far past the wall the tick has to go, at least and at most, which the
  contact takes along to every solver.

So a half block under a ceiling 0.2 above the head is a hit for ticks that start or end under that ceiling, and two ceilings that only
together keep the player down need no rule of their own.

**In an inner corner** both walls can stop the player in one tick, and often only both together save anything: a player who slides into
it and has to go back the other way on both axes. So two walls that meet are asked for as one more hit, besides each alone. X moves
first, so the player comes to the wall facing z where the other one has its plane. From then on they are at rest on both axes. Its
cells are those of both walls, as the lifted player can get past either.

**A low wall the game steps over** stops the player after all where the step would get them less far: lifted they get past it, but a
taller wall or a ceiling's side then stops them on the other axis. That depends on the path, so such a hit says what the lifted player
meets (`Hit::lifted`, one for each of the two heights that gets past the wall), and each path is settled by it
(`ListSolver::unstepped`, `low_walls.hpp` has the rule). The game compares x² + z² of both ways, which is no limit a solve can take. For
a fixed ratio between how far the tick goes past the two walls it is two that can. So solves for ranges of that ratio either find a path
on which the game keeps the plain move, or prove for each range that there is none. The repair asks this of each path of a list with
such a hit: no path means that way is closed. What isn't settled after 40 solves, or is stepped up on all the same, is dropped, not
followed like other undecided lists: two small scenes never ended by those.

**A move with a hit** (`MoveLister::with_hit`) is the move with a contact on that tick:

- The tick ends on the wall's plane with no speed on that axis, starts in front of the wall and would go 0.0001 past it without the
  wall. The [tick solver](../reference/NUMERICAL_SOLVER.md#tick-solver) takes that as a stop. On the other axis the player is
  between the wall's two ends: at a wall facing x by the z before the tick, at one facing z by the x after it.
- On the state the hit ends in, nothing holds that keeps the player in front of the wall, also of the move behind
  (`stand_on_the_walls`). What keeps them behind it does: nobody hits a side and lands past it. The next tick may start touching the
  wall, and there is floor right at a wall that stands on it.
- A hit ends the sprint: the run tick or jump right behind it pushes less, and so does an air tick one later. That may be in the next
  move, so a list's problem works it out (`list_problem`).

**Asking is cheap because most questions are small** (`WallHits::rescue`). Each is more generous than the next, so none drops a hit
that works: arithmetic on each axis alone, the move alone, from the hit's move on, up to it, the whole run from the box around all ways
to arrive, then from single ones. After that the scene: a run that always hits something is repaired with the hit in short parts first,
as many runs share those. Answers are kept until the place gains a way to arrive or a faster one. The
[proof](../reference/NUMERICAL_SOLVER.md#tick-solver) of the last hit found impossible in the same moves is tried on the next one before
a solve.

**What the limits need for it:**

- **Fastest arrivals** (`WallHits::raise`): the same move can land faster in a direction with a hit than without. Where one does, the
  place's limit goes up, and what follows from that is asked again until nothing changes. A move that hits alone counts with the hits
  that save it.
- **Earliest ticks:** a row that is impossible goes on with each hit that makes it possible in open air (`WallHits::in_open_air`). The
  rows never look at the walls, so a repair here would cost much and could only make a tick later.
- **Moves that fall back past their own face** are all listed ([backward edges](#what-can-lose-a-route)): a hit makes such a flight
  easier.

## Weaker presses

A relaxed solve may push less than the game does, so some moves pass it and are impossible at full strength: a jump that has to go
nowhere much, say. Less push on one tick makes most of them work, and the search tries that (owner, 2027-01-01: by default).
`pkc_solve --no-weaker-presses` (`BackwardOptions::weaker_presses`) leaves it out, with or without wall hits.

| Press (`WeakerPress`) | On | Push | Instead of |
| --- | --- | --- | --- |
| `strafe_jump`: W+A, sprint and jump | a jump tick | 0.30605, 17.5 degrees off the facing | 0.3274 |
| `no_sprint`: S+A, with jump | a jump tick | 0.1, and 0.02 on the air tick right behind | 0.3274, and 0.026 |
| `no_sprint`: S+A | a run tick | 0.1, and 0.02 on an air tick right behind (a walk-off) | 0.13, and 0.026 |

Letting go of the sprint key doesn't end a sprint while W is held, so W goes. The pushes and facings are the game's, from the
[generated tables](../RUNBOOK.md#java-movement-compiler-only-for-table-regeneration-and-replayexport). Every press left out is in [S47](../DEFERRED_WORK.md#explicit-deferrals-and-solver-follow-ups).

- **Only asked for where moves are impossible at full strength without one.** A route with a press has as many ticks as the same moves
  without it, so each total is searched without first, then once more with [hits](#planned-wall-hits) and presses, whichever are on.
  With presses alone the second search is left out until some route has failed at full strength: it would find the same.
- **What is asked** (`Search::fixed_at_full_strength`): the moves the search [learned](#the-search) are impossible at full strength
  from anywhere, once for all routes with them, and else the first moves of a route that are from the player's own start.
- **Which ticks:** those on the ground that lack over 0.1% of their push when every push is pulled as far out as the limits let it
  (`FullStrengthPushes::short_ticks`), on any way past the walls. Nearly always it is one or two. That was enough on every one of the
  2,055 whole routes past their walls on B1 to B22+706 and 455 on the ladder+449 that a press on any tick helped.
- **Which presses stay:** those with which the moves aren't proven impossible any more. The list with each goes on in place of the one
  without, is judged, repaired and followed like any other, and may be asked again for another run of moves that fails.
- **With wall hits on as well** the same moves are asked for a hit on every tick, after the presses: a wall can take a push that no
  press makes small enough. The arithmetic and the hit's move alone come first (`WallHits::in_reach`), then the proof with the hit in,
  which has the scene in it. The other questions for hits solve relaxed, so they would pass nearly all.
- **Behind a wall hit** the sprint has ended, so moves that are impossible from every way to arrive may work there after all. S+A on
  their first tick leaves the same push: a run tick has 0.1 either way and the air tick behind it 0.02, a jump 0.1 for 0.098. So with
  hits on that press is always tried, also where the tick doesn't lack push, and the list with it stands for the one behind a hit. Moves
  that only work with 0.098 would be lost ([S47](../DEFERRED_WORK.md#explicit-deferrals-and-solver-follow-ups)).
- **One press or hit per run of moves that fails:** a run that needs two, neither enough alone, is lost. So short runs matter: without
  `learn_full_strength` the whole route is one, and B1 to B22+706 takes 181 ticks instead of 180, whose route has two presses.
- **A move with a press** (`MoveLister::with_press`) is the same move but for its keys (`Profile::pressed_ticks`), so the pushes of the
  list, the program, the final replay and the facings all come from one place. The first tick of a move is always on the ground,
  so S+A never weakens the next move.
- **The [limits](#limits) hold as they are:** a press gives less push than the relaxed solve allows, so nobody arrives sooner or faster.

## What can lose a route

Heuristics are kept to as few as possible, to be more sure the route found is optimal (owner, 2026-12-28). Every rule that
can leave out a possible route is listed here. The answer has the fewest ticks the moves allow, except for:

- **What the ways past a hit don't cover** ([above](#repairing-a-list)): they stay 0.0001 off a side, so a path that has to pass
  closer is lost. A step that only works by meeting a solid this path misses, other than the one it steps onto, isn't offered. A
  hit that fits none of the rules gets the generator's ways, which can leave some out. So "always hits" is no proof, and one wrong
  verdict leaves out every list that begins the same way ([failing beginnings](#limits)).
- **Moves that only work because the game drops very small speeds.** The [proof](../reference/NUMERICAL_SOLVER.md#full-strength-proof)
  doesn't know that rule, so they are impossible to it, and so is every route with them. Known: one of Real11 in 97 ticks, by 0.00011.
- **Backward edges.** For each landing rectangle the generator sorts the edges a move can cross into forward, side and
  backward (`leave_class`: the landing lies wholly past the launch face's far side), and makes the backward ones only when
  none of the others is in reach. Here in reach means a player could get there from anywhere on the face at any speed, so a
  launch rectangle seldom gets its backward ones. This holds for walk-offs, grinds, corner jump cancels and a slab boost
  that steps up again on its landing. The label ignores how long the fall is, so a long one that comes back past the face
  is left out. That is so with `--no-wall-hits` only (owner, 2026-12-28): for [planned wall hits](#planned-wall-hits) all are listed.
- **Planned wall hits** find one hit per failing run, or both walls of an inner corner: a run that needs two others, neither enough
  alone, is lost ([S48](../DEFERRED_WORK.md#explicit-deferrals-and-solver-follow-ups)), and so is, without weaker presses, a route that only a hit
  makes possible at full strength ([S49](../DEFERRED_WORK.md#explicit-deferrals-and-solver-follow-ups)). A list that begins right
  behind a hit on a landing tick is judged from where plain moves land, which ends 0.0001 before the wall.
- **The reach between faces is rounded** (`reach_radius`: 0.7 blocks for a jump tick, 0.5 for a run tick, 0.4 for an air
  tick). On ordinary ground the most is 0.698, 0.5004 and 0.407 (owner, 2026-12-28), so the rule is up to 0.012 short for
  jumps of 2 to 4 ticks and walk-offs of 2, and generous for longer ones. It doesn't hold on ice or slime.
- **The full-strength solve of a whole route is local** where [the proof](../reference/NUMERICAL_SOLVER.md#full-strength-proof)
  is undecided: it can miss one that is possible (`BackwardResult::open`). Missed on the way to [a face](#faces-on-the-way), it
  makes that face's tick too late, for every route through it.
- **A bug:** an anchor's rows for the earliest ticks start on its face only, not on a pretend face over it, so a route
  through one can be missed, or its moves never listed ([S41](../DEFERRED_WORK.md#explicit-deferrals-and-solver-follow-ups)).

So the answer isn't a proof.

Nothing else limits the inputs. Run ticks and jumps follow each other in any order and number, also hops on one face; every
way onto a step is made; none of the forward search's rules on run-ups, hops, sides or landings apply. What the moves
themselves don't cover is no route here: ladders, water, sneaking, a tick without W or sprint other than the
[weaker presses](#weaker-presses), two
pretend faces in a row (owner, 2026-12-26), and going back to an anchor already left.

## In a solve

`search/application` gives the search its services and turns its answer into the run's incumbent, which the same final
replay (`replay_witness`) checks as a forward one.

- **Solver calls** (`max_solver_calls`): a solve a list's repair asks for, or a whole route's at full strength. The small
  solves of the limits, of a list before its repair and inside a full-strength proof aren't calls.
- **A stopped run** (time, calls, cancelled) ends without a route and reports what it had: every list of fewer ticks than
  `totalTicks` was judged. Time and cancelling stop it while it makes the map too; then it has no moves.
- **`initialJumpInputs`:** a whole route whose first jump comes on another input is passed over (`within_caps`).
- **Refused with it:** `--resume`, `--save-progress`, `--records` and `--debug`. The search keeps no state to go on from.
- [What its report holds](../RESULTS_AND_DEBUGGING.md#backward-reports).
