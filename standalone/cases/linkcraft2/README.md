# Linkcraft II cases

Stretches of the full Linkcraft II map, from the start of the course (where the [Real11 cases](../real11/README.md) start
too). The boxes are the map's own 1.8.9 collision boxes, joined where two share a whole side. Neither case has anchors, so the
search has to find its own way.

| Case | Goal | Boxes |
| --- | --- | --- |
| `map-to-b22.json` | Real11's B22, here `b9`: the slab at (731, 8.5, -1095) | The whole map: 1,544 |
| `to-first-ladder.json` | The last landing before the first ladder, `b15`: the block at (732, 12, -1095) | 56: every block within one block of the 810-tick competition route |

That route lands on B22 at tick 99 and on `b15` at tick 132. It touches the ladder at (734, 14, -1096) from tick 136 on.

The backward search finds `b15` at tick 128 in `to-first-ladder.json`, in about a minute, without anchors
(`--search backward`, [faces on the way](../../docs/design/BACKWARD_SEARCH.md#faces-on-the-way)). The replay passes.

**Not modelled:** a ladder is a thin solid box, ice and slime are ordinary floor, water and cobwebs are empty air. A route
that touches one of them proves nothing.

For `to-first-ladder.json` with anchors, set `anchorSearch.anchors` to `b26, b3, b4, b5, b28, b9, b10, b42`: Real11's
B2/B3/B4/B5/B7/B20, its B22, and the block at (733, 11, -1093).
