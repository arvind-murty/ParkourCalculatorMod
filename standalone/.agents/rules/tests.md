---
trigger: model_decision
description: "Which tests to run when, small courses over random ones, and speed in instructions; read before running or writing any test or comparing speed."
---
Testing and measuring contracts. Read the linked section before running or writing a test, or comparing speed.

- Which tests to run when, and which belong to the changed area: `docs/TESTING.md#when-to-run-what`.
- For a suspected bug or a changed rule, build a small course that trips it; random courses come after that and are never the
  evidence for one rule: `docs/TESTING.md#writing-tests`.
- A change to what the backward search lists, repairs, rules out or skips needs a course set: `docs/TESTING.md#many-courses`.
- Speed is recorded and compared in instructions, never CPU or wall time: `docs/PERFORMANCE.md#measuring`.
- A failing test means the code is wrong until shown otherwise: fix the code, not the expectation.
