---
name: standalone-checks
description: >-
  Build and verify standalone C++ solver changes and documentation updates
  across release, UBSan, and ASan trees plus layout/doc tools, and compare the
  speed of two versions. Use after editing C++ code, tests, fixtures, or
  standalone docs before wrapping up work, and before any speed comparison.
---

# Standalone Build, Test, and Doc Checks

Follow [testing](../../../docs/TESTING.md), [the runbook](../../../docs/RUNBOOK.md#build),
and [development](../../../docs/DEVELOPMENT.md#keeping-the-codebase-clean) from `standalone/`.

## 1. Build Trees (when needed)

```sh
cmake -S native/cpp -B build/native/cpp
cmake -S native/cpp -B build/native/cpp-sanitize -DPKC_SANITIZE=ON
cmake -S native/cpp -B build/native/cpp-address -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_CXX_FLAGS='-fsanitize=address -fno-omit-frame-pointer' -DCMAKE_EXE_LINKER_FLAGS=-fsanitize=address
cmake --build build/native/cpp -j2
```

Or build/record provenance with `python -m tools.native_cpp build [--variant sanitize|address]`.

## 2. Test Tiers

- **Each C++ change:** run focused tests in release and `cpp-sanitize`:
  ```sh
  ctest --test-dir build/native/cpp --output-on-failure -R <pattern>
  ctest --test-dir build/native/cpp-sanitize --output-on-failure -R <pattern>
  ```
- **A change to what the backward search lists, repairs, rules out, skips or replays:** first the `trip-the-bug` skill for each rule it touches, as the sets below can miss a wrong rule. Then `pkc_backward_courses quick` ([many courses](../../../docs/TESTING.md#many-courses)), and `full` once, only before it is merged or pushed. Don't run either on the old version too: they judge each course by itself. Both leave out anchors; when the change touches anchors, run them with `--anchors` as well. Report what each showed, and which rules were not shown right.
- **Milestones / before commit or push / orchestration, worker, replay, or persistence edits:** run the full suite in all three trees (`build/native/cpp`, `build/native/cpp-sanitize`, `build/native/cpp-address`).
- Note: `LadderRegionTests.DISABLED_RepeatedLadderCeilingEventsRegenerateTheCompleteSchedule` in `movement/ladder/episodes_test.cpp` is a known disabled test; report it if encountered without fixing unrelated ladder behavior.

## 3. Speed

Compare instructions, never CPU or wall time. After a change to the solver, `python -m tools.profiling.instructions` solves the
case files and compares them with the [ledger](../../../docs/PERFORMANCE.md#instructions-per-solve); `--record` writes the new
numbers, to be committed with the change. For any other input run the old and the new `pkc_solve` once each under
`/usr/bin/time -l` and compare "instructions retired" ([measuring](../../../docs/PERFORMANCE.md#measuring)).

## 4. Documentation & Layout Checks

- After adding, moving, or renaming tracked files: `python -m tools.docs_index`
- After editing documentation: `python -m tools.check_docs`
- Before completing any feature: `python -m tools.validate_layout`
- Docs-only changes need the doc/layout checks, not C++ solver reruns.
