# Real11 cases

The maintained Real11 inputs. What each task asks and how to run it is in the [Real11 guide](../../docs/REAL11_GUIDE.md).

## `physical-anchors.json`

Derived from [the anchor-feasibility fixture](../../research/anchor-feasibility/real11-anchors.json). It declares
ordered anchors B2/B3/B4/B5, the finite extended B7, the original state, the movement domain and budgets. It has no
`initialJumpInputs`: reachability, hard-anchor tick comparison and finish bounds select the initial preparation. The
movement domain is `normal`, `stepping` and `ceiling` with `ceilingHits: true`; all seven supplied boxes start at
Y=0, so their undersides give no head-hit opportunity on the above-ground transfers. The case carries retired
settings (`beam_width`, `unknown_slots`, `objective_gap`, `spatial_*`), which the solve entry drops.

## `extended-anchors.json` and `extended-geometry.json`

The longer course: unit B6 and B7, the additions B8 to B22 (including B9a/B9b and the B13a/B13b stair), anchors
B2/B3/B4/B5/B7/B20 and terminal B22 ([extended geometry](../../docs/REAL11_EXTENDED_GEOMETRY.md)).
`extended-geometry.json` is the geometry alone and supplies no task. The task carries retired settings and the
obsolete cap fields `maxContactBranches` and `maxPassageCandidates`, which normalization strips.

The [fixed-B5 experiment](../../research/real11-long-solve/README.md) reuses initial-0 movement decisions through B5@55
while re-solving all facings from the original B1 state; it validates B7@64 and has no B20/B22 finish.

## Changing a case

Copy the case to a new path for local budget or domain experiments and record the change. A domain change gives a new
search context, so a checkpoint resumes only with the input it was saved from. Supplied-scene acceptance and
actual-world/executable-angle replay are separate checks.
