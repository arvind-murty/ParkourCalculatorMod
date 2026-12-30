---
name: trip-the-bug
description: >-
  Builds a small course that would show a suspected solver bug, and changes it step by step until the bug shows or the rule
  is shown to be right. Use before any random courses, test set or long solve: when a rule of the search, repair, limits or
  movement is changed, doubted or reviewed, when a route is lost, wrong or slower than it should be, when asked whether the
  solver handles some situation, and when a bug needs a reproduction or a regression test.
---

# Trip the Bug

Work out what would break the rule, build that course, and iterate on it. Random courses rarely meet a particular rule's
condition, and a run that never met it looks just like a run that passed. Work from `standalone/`.

## 1. Say what would go wrong

Write one sentence: where the player is, what they do, and what the solver would wrongly answer. With only a symptom to go on,
read the code that decides it and write one such sentence for each rule that could cause it, the likeliest first.

## 2. Read the condition

Open the rule and its [owning doc](../../../AGENTS.md#keeping-docs-current). List every part of its condition and the number
at which it switches: a height, a side of a face, a tick. For movement, write the move out tick by tick in the
[tick terminology](../../../docs/design/STEPPING_CASES.md#tick-terminology). This list says which courses you need: one on each
side of each switch that matters to your sentence.

## 3. Build the smallest course

Two to four blocks, with sizes worked out from step 2 in player space (the box is 0.6 wide and 1.8 tall). Take the setup from
the nearest existing test of that source file; `native/cpp/tests/support/backward.hpp` has `course` and lists its moves.

```sh
python -m tools.probe start NAME [--change src/FILE.cpp]   # makes build/probes/NAME; write its probe.cpp
python -m tools.probe run NAME --reach src/FILE.cpp:FIRST-LAST
```

`probe.cpp` is a GoogleTest file. The solver's own code does every solve, repair and movement in it.

## 4. Show that the course reaches the rule

`--reach` prints how often each line ran, and how often each part of a condition was true and false. Until the side you want
has run, a pass says nothing: change the course, not the conclusion. When no course can reach it, stop and report which part
can't be met and why.

## 5. Judge the rule's own answer

Look at what the rule returns, not only at the final route: a later step often makes up for a wrong answer, until a course
where it can't. Take the right answer from something that owes nothing to the rule: a path that passes the scene check
(`path_past_the_hits` and `attack_moves` in `native/cpp/tests/support/backward_checks.hpp` look for one on your course), or a
player's keys through the game-tick simulation (`fastest_play` in `random_player.hpp`).

## 6. Iterate

Change one number at a time, towards the switch and past it, and note what each run showed. Follow the result: if the rule
answers wrongly but the route survives, take away what saved it (block the other way round, narrow the floor). Go on to the
next sentence of step 1 when both sides of every switch are shown right.

## 7. Check the course against the opposite

A course proves something only if it fails when the rule is wrong and passes when it is right. Use `start NAME --change` for
the copy: break the rule there when the tree is right, repair it there when the tree is wrong. `run` prints both side by side.

## 8. Keep it

Add the course to the test file of the rule's source as a small named test, with a guard that it did reach the rule
(`EXPECT_GT(reached, 0)`), and delete the probe's folder. Report the sentence, the course's faces with their coordinates, what
the solver answers and what is right, and which sides were reached. Say "not shown" for the rest.

Only now run the [random sets](../../../docs/TESTING.md#many-courses), for what nobody thought of. They are never evidence for
one particular rule.
