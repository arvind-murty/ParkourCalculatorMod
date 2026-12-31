---
name: trip-the-bug
description: >-
  Builds a small course that would show a suspected solver bug, and changes it step by step until the bug shows or the rule
  is shown to be right. Use before any random courses, test set or long solve: when a rule of the search, repair, limits or
  movement is changed, doubted or reviewed, when asked to make sure that a change loses or regresses nothing, when a route is
  lost, wrong or slower than it should be, when asked whether the solver handles some situation, and when a bug needs a
  reproduction or a regression test.
---

# Trip the Bug

Work out what would break the rule, build that course, and iterate on it. Random courses and the test sets rarely meet one
rule's condition, and a run that never met it looks just like a run that passed. Work from `standalone/`.

## 1. Say what could go wrong

Write one sentence for each suspect: where the player is, what they do, and what the solver would wrongly answer.

- **A change to check:** take every condition the diff touches, also in a tidy-up, and compare what it lets through before and
  after. Each difference is a suspect. A passing suite clears none of them.
- **Only a symptom:** read the code that decides it. Each rule that could cause it is a suspect, the likeliest first.

## 2. Read the condition

Read the rule and its owning doc (table in `AGENTS.md`). List each part of the condition and where it switches: a height, a
side of a face, a tick. For movement, write the move out tick by tick in the
[tick terminology](../../../docs/design/STEPPING_CASES.md#tick-terminology). You need a course on each side of every switch that
matters to your sentence.

## 3. Build the smallest course

Two to four blocks, with sizes worked out from step 2 in player space. Before running anything, write down why each size is what
it is and where the player should be at the tick that counts; a course drawn at random has no such reason. Take the setup from the nearest test of that source
file; `native/cpp/tests/support/backward.hpp` has `course` and lists its moves. The solver's own code does every solve, repair
and movement.

```sh
python -m tools.probe start NAME --change src/FILE.cpp      # build/probes/NAME, with a copy of the rule's file
python -m tools.probe run NAME --reach src/FILE.cpp:FIRST-LAST
```

Write `build/probes/NAME/probe.cpp`, a GoogleTest file that prints one line per course and move. Put the other version of the
rule in the copy: the earlier one (`git show REVISION:PATH`) when checking a change, else a broken one. `run` prints the output of
the solver as it is, of the one with the copy (`changed`), and how often each line of the range, and each side of its conditions,
ran.

A run takes a minute at most, both versions together, and only one runs at a time, also when it isn't through `probe`. If it needs
longer, cut courses or narrow the grid; don't raise the limit. A few courses built for the rule answer in seconds. A loop over
sizes or seeds counts as one run. Don't turn to random courses when the first ones show nothing: go back to step 2 and work out
what they missed.

## 4. Show that the course reaches the rule

Until the side you want has run, a pass says nothing: change the course, not the conclusion. When no course can reach it, stop
and report which part can't be met and why.

## 5. Go from the rule outwards

Look first at what the rule itself returns, then at one move, then at that move with the one before or after it, then at the
whole search. A wrong answer often gets made up for by a later step. Find what saved it and take that away: close the other way
round, narrow the floor, move the goal to where only this path arrives in time.

Change one number at a time, towards the switch and past it. When this course reaches the rule and the right size still isn't
clear, let the probe go through a grid of one or two of its sizes and print where the two versions differ. Mirror a course that
reaches the rule: a fault on one side often doesn't show on the other.

## 6. Get the right answer from elsewhere

Judge by something that owes nothing to the rule: a path that passes the scene check (`path_past_the_hits` and `attack_moves` in
`native/cpp/tests/support/backward_checks.hpp` look for one on your course), or a player's keys through the game-tick simulation
(`fastest_play` in `random_player.hpp`). A route that `pkc_solve` replays to the end is real. Hold both versions against it: where
both are worse, there is an older bug, to be reported on its own.

A course proves something only when the right version passes and the wrong one fails. Go on to the next suspect when it does, or
when both sides of every switch are shown right.

**Before you name the cause or fix it,** take the right path and follow it tick by tick: first through the game-tick simulation,
then through each check of the solver. The first check that refuses it is the cause. A change elsewhere that makes the course pass
is a workaround.

## 7. Report

Give the sentence, the faces with their coordinates, what the solver answers and what is right, and for each suspect whether it
was shown wrong, shown right, or not shown. When the task is to change code, add the course to the test file of the rule's
source, with a guard that it reached the rule (`EXPECT_GT(reached, 0)`); else offer it. Delete the probe's folder.

Only now run `pkc_backward_courses quick` ([test sets](../../../docs/TESTING.md#many-courses)), once, for what nobody thought of. It
is never evidence for one rule. `full` is only for code about to be merged or pushed, never for answering a question.
