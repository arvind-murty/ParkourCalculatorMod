# Linkcraft II cases

Stretches of the full Linkcraft II map. The boxes are the map's own 1.8.9 collision boxes, joined where two share a whole side:
the whole map's, or every one within one block of the 810-tick competition route.

| Case | From | Goal | Boxes |
| --- | --- | --- | --- |
| `map-to-b22.json` | The start of the course, where the [Real11 cases](../real11/README.md) start too | Real11's B22, here `b9`: the slab at (731, 8.5, -1095) | The whole map: 1,544 |
| `to-first-ladder.json` | The start of the course | The last landing before the first ladder, `b15`: the block at (732, 12, -1095) | 56 |
| `209-to-280.json`, `449-to-534.json`, `706-to-792.json` | Where that route is at the first tick, with its speed | Where it lands at the second | 19, 13, 32 |

The first two have no anchors, so the search has to find its own way. The other three name some of the blocks that route uses.

**Ticks known from elsewhere.** All are routes somebody found, so a search that needs more is wrong, and one that needs as many
may still not have the fewest. The mod's own route search ran on the whole map, from the same starts, without anchors.

| Case | The competition route | The mod's route search |
| --- | --- | --- |
| `map-to-b22.json` | 99 | 97 |
| `to-first-ladder.json` | 132 | not run |
| `209-to-280.json` | 71 | 71 |
| `449-to-534.json` | 85 | 82 |
| `706-to-792.json` | 86 | 86 |

The competition route touches the ladder at (734, 14, -1096) from tick 136 of the course on.

The backward search finds `b15` at tick 128 in `to-first-ladder.json`, without anchors
(`--search backward`, [faces on the way](../../docs/design/BACKWARD_SEARCH.md#faces-on-the-way)). The replay passes.

**Not modelled:** a ladder is a thin solid box, ice and slime are ordinary floor, water and cobwebs are empty air. A route
that touches one of them proves nothing.

For `to-first-ladder.json` with anchors, set `anchorSearch.anchors` to `b26, b3, b4, b5, b28, b9, b10, b42`: Real11's
B2/B3/B4/B5/B7/B20, its B22, and the block at (733, 11, -1093).

## `joined/`

Made-up long courses: the stretches in a file's name one after the other, each turned and moved so that it starts on the goal
of the one before (`b22` is the course up to B22, `ladder` the one up to the first ladder). They show how a solve grows with
its length. Their anchors are the stretches' own and the goals in between, but for those that the fastest route found without
anchors goes past: where two stretches meet there can be a faster way than either has alone. `pkc_backward_courses ticks` solves
without them, and with `--anchors` with them ([testing](../../docs/TESTING.md#many-courses)). No ticks are known from elsewhere.
