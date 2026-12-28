# The backward search

A second way to search a course: from the goal back to the player's start, over the whole course at once. Code:
`search/backward/`. **Nothing calls it yet**; `pkc_solve` runs the [anchor DFS](ANCHOR_POLICY_DECISIONS.md) only.

## Places and moves

`backward/moves` makes everything the search works with, once per course.

- **A place** is a face, or a pretend face at one height (`Launch`). The height counts to every bit, since a move only goes
  on from the exact height it was made at. A pretend face is left on the next input, and at most one comes in a row
  (owner, 2026-12-26).
- **Moves are the generator's**, from the launch's transfer table, made once per place. They have to hold from anywhere on
  the place at any speed, so they are the one production use of the generator without the reachability gate:
  `GenerationContext::any_start`. Without a gate and without that flag generation throws. The table still limits each move
  to what one flight can reach.
- **Every rectangle of a face is asked**, standing in it and one run tick later, since the generator offers run ticks and
  walk-offs only from the rectangle the player is in or can cross to.
- **Moves that differ in nothing but their rectangles are one move**, held to the box around them. The parts of the box
  with no floor are the repair's to go round, like a wall. So a row of moves that is impossible with the box is impossible.
- **An arrival** is a way for a row of moves to begin on a place: behind the last tick of any move that ends there (a run
  tick, a landing, a step or a blip), which starts and ends anywhere that move allows. The player's own start is one place
  and one speed and is kept apart.
- **Anchors** must be reached in their order. One passed on the way counts as reached, also from a pretend face over it. A
  move that skips one, or visits one already left, is no move from that state.

The order of places and moves is part of the contract, as ties between rows go by it: places in the order they are found,
those with the fewest pretend faces first; a place's moves in the generator's order.
