// Free rectangles and the scene geometry's face table.
#include "pkc/spatial/surfaces.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <numeric>
#include <set>
#include <string>
#include <tuple>

#include "../schema.hpp"
#include "../value_ops.hpp"
#include "pkc/canonical.hpp"
#include "pkc/spatial/regions.hpp"
#include "surface_records.hpp"
#include "pkc/vertical.hpp"
#include "sorted_set.hpp"

namespace pkc {
namespace {

const double kMinFreeWidth = .012;  // the narrowest free gap kept
const double kHalfWidth = f32(0.6) / 2;
const double kBodyHeight = f32(1.8);
const int kTangentAxes[3][2] = {{1, 2}, {0, 2}, {0, 1}};

bool thin(double width) { return width < kMinFreeWidth / 2; }

double max_of(double a, double b) { return b > a ? b : a; }  // `a` on ties
double min_of(double a, double b) { return b < a ? b : a; }  // `a` on ties

NumBox embed(const Rect& r) { return {r[0], 0.0, r[1], r[2], 0.0, r[3]}; }
Rect project(const NumBox& b) { return {b[0], b[2], b[3], b[5]}; }

std::vector<Rect> cover(const std::vector<Rect>& rectangles) {
    std::vector<NumBox> embedded;
    for (const auto& r : rectangles) embedded.push_back(embed(r));
    std::vector<Rect> out;
    for (const auto& b : canonical_cover(embedded)) out.push_back(project(b));
    return out;
}

std::optional<Rect> overlap(const Rect& a, const Rect& b, bool positive_area = true) {
    Rect r{max_of(a[0], b[0]), max_of(a[1], b[1]), min_of(a[2], b[2]), min_of(a[3], b[3])};
    if (positive_area) {
        if (r[0] < r[2] && r[1] < r[3]) return r;
    } else if (r[0] <= r[2] && r[1] <= r[3]) {
        return r;
    }
    return std::nullopt;
}

bool adjacent(const Rect& a, const Rect& b) {
    double gap_u = std::max(a[0], b[0]) - std::min(a[2], b[2]);
    double gap_v = std::max(a[1], b[1]) - std::min(a[3], b[3]);
    return gap_u < kMinFreeWidth && gap_v < kMinFreeWidth && (gap_u < 0 || gap_v < 0);
}

using Fragment = std::pair<std::int64_t, Rect>;  // (owner solid, rect)

// Edge-connected fragment groups as (cover, owners in first-seen order).
std::vector<std::pair<std::vector<Rect>, std::vector<std::int64_t>>> components(const std::vector<Fragment>& fragments) {
    std::set<std::size_t> pending;
    for (std::size_t i = 0; i < fragments.size(); ++i) pending.insert(i);
    std::vector<std::pair<std::vector<Rect>, std::vector<std::int64_t>>> result;
    while (!pending.empty()) {
        const std::size_t first = *pending.begin();
        pending.erase(pending.begin());
        std::vector<std::size_t> work{first}, component;
        while (!work.empty()) {
            const std::size_t at = work.back();
            work.pop_back();
            component.push_back(at);
            const std::vector<std::size_t> snapshot(pending.begin(), pending.end());
            for (std::size_t other : snapshot)
                if (adjacent(fragments[at].second, fragments[other].second)) {
                    pending.erase(other);
                    work.push_back(other);
                }
        }
        std::vector<Rect> rects;
        std::vector<std::int64_t> owners;
        for (std::size_t index : component) {
            rects.push_back(fragments[index].second);
            if (std::find(owners.begin(), owners.end(), fragments[index].first) == owners.end())
                owners.push_back(fragments[index].first);
        }
        result.emplace_back(cover(rects), owners);
    }
    return result;
}

std::vector<Rect> maximal_rectangles(const std::vector<Rect>& cover_rects) {
    std::vector<double> u_values, v_values;
    for (const auto& r : cover_rects) u_values.push_back(r[0]);
    for (const auto& r : cover_rects) u_values.push_back(r[2]);
    for (const auto& r : cover_rects) v_values.push_back(r[1]);
    for (const auto& r : cover_rects) v_values.push_back(r[3]);
    const std::vector<double> us = sorted_set(u_values), vs = sorted_set(v_values);
    const std::size_t nu = us.size(), nv = vs.size();
    std::vector<std::vector<bool>> filled(nu ? nu - 1 : 0, std::vector<bool>(nv ? nv - 1 : 0, false));
    for (std::size_t i = 0; i + 1 < nu; ++i)
        for (std::size_t j = 0; j + 1 < nv; ++j) {
            const double mu = (us[i] + us[i + 1]) / 2, mv = (vs[j] + vs[j + 1]) / 2;
            filled[i][j] = std::any_of(cover_rects.begin(), cover_rects.end(), [&](const Rect& r) {
                return r[0] <= mu && mu <= r[2] && r[1] <= mv && mv <= r[3];
            });
        }
    auto runs = [&](std::size_t i0, std::size_t i1) {
        std::vector<std::pair<std::size_t, std::size_t>> rows;
        std::optional<std::size_t> start;
        for (std::size_t j = 0; j + 1 < nv; ++j) {
            bool all = true;
            for (std::size_t i = i0; i < i1; ++i) all = all && filled[i][j];
            if (all) {
                if (!start) start = j;
            } else if (start) {
                rows.emplace_back(*start, j);
                start.reset();
            }
        }
        if (start) rows.emplace_back(*start, nv - 1);
        return rows;
    };
    std::vector<Rect> result;
    for (std::size_t i0 = 0; i0 < nu; ++i0)
        for (std::size_t i1 = i0 + 1; i1 < nu; ++i1)
            for (const auto& [j0, j1] : runs(i0, i1)) {
                bool wider = false;
                for (long i : {static_cast<long>(i0) - 1, static_cast<long>(i1)}) {
                    if (i < 0 || i >= static_cast<long>(nu) - 1) continue;
                    bool all = true;
                    for (std::size_t j = j0; j < j1; ++j) all = all && filled[i][j];
                    wider = wider || all;
                }
                if (!wider) result.push_back({us[i0], vs[j0], us[i1], vs[j1]});
            }
    return result;
}

// The maximal rectangles of the cover shrunk by `shrink`, sorted: each is one of the cover's maximal rectangles shrunk (a
// rectangle inside the shrunk cover grows back to one inside the cover), so they are the largest placement options and
// may overlap. A piece thin on either side is dropped, as the strips of a canonical cover are.
std::vector<Rect> erode(const std::vector<Rect>& cover_rects, const std::array<double, 2>& shrink) {
    std::vector<Rect> pieces;
    for (const auto& r : maximal_rectangles(cover_rects)) {
        Rect piece{r[0] + shrink[0], r[1] + shrink[1], r[2] - shrink[0], r[3] - shrink[1]};
        if (!thin(piece[2] - piece[0]) && !thin(piece[3] - piece[1])) pieces.push_back(piece);
    }
    return sorted_set(pieces);
}

Value rect_value(const Rect& r) { return array({value(r[0]), value(r[1]), value(r[2]), value(r[3])}); }

}  // namespace

std::vector<Rect> free_rectangles(const std::vector<NumBox>& boxes) {
    std::vector<double> edge_values;
    for (const auto& b : boxes) {
        edge_values.push_back(b[0]);
        edge_values.push_back(b[3]);
    }
    std::vector<double> xs{-INFINITY};
    for (double x : sorted_set(edge_values)) xs.push_back(x);
    xs.push_back(INFINITY);
    auto empty = [&](double x0, double x1, double z0, double z1) {
        return std::none_of(boxes.begin(), boxes.end(), [&](const NumBox& b) {
            return b[0] < x1 && x0 < b[3] && b[2] < z1 && z0 < b[5];
        });
    };
    std::vector<Rect> result;
    for (std::size_t i = 0; i < xs.size(); ++i)
        for (std::size_t j = i + 1; j < xs.size(); ++j) {
            const double xa = xs[i], xb = xs[j];
            if (thin(xb - xa)) continue;
            std::vector<std::array<double, 2>> spans;
            for (const auto& b : boxes)
                if (b[0] < xb && xa < b[3]) spans.push_back({b[2], b[5]});
            std::stable_sort(spans.begin(), spans.end());
            double start = -INFINITY;
            std::vector<std::array<double, 2>> free;
            for (const auto& [lo, hi] : spans) {
                if (lo > start) free.push_back({start, lo});
                start = max_of(start, hi);
            }
            free.push_back({start, INFINITY});
            for (const auto& [za, zb] : free) {
                if (thin(zb - za)) continue;
                if ((i > 0 && empty(xs[i - 1], xb, za, zb)) ||
                    (j < xs.size() - 1 && empty(xa, xs[j + 1], za, zb)))
                    continue;
                result.push_back({xa, za, xb, zb});
            }
        }
    return result;
}

namespace {

SideBound bound(int axis, std::int64_t direction, double plane) {
    return SideBound{static_cast<Axis>(axis), direction, plane};
}

// A free X/Z rectangle beside a top or underside with its finite sides as bounds.
FaceSide free_side(const Rect& region) {
    std::vector<SideBound> bounds;
    if (!std::isinf(region[0])) bounds.push_back(bound(0, 1, region[0]));
    if (!std::isinf(region[2])) bounds.push_back(bound(0, -1, region[2]));
    if (!std::isinf(region[1])) bounds.push_back(bound(2, 1, region[1]));
    if (!std::isinf(region[3])) bounds.push_back(bound(2, -1, region[3]));
    return {std::move(bounds), region};
}

}  // namespace

std::vector<FaceSide> face_sides(const Face& face, const std::vector<Rect>& cover) {
    const double low = -INFINITY, high = INFINITY;
    std::vector<FaceSide> out;
    if (face.axis == 1) {  // tangents X, Z
        std::vector<NumBox> boxes;
        for (const Rect& r : cover) boxes.push_back(embed(r));
        for (const Rect& region : free_rectangles(boxes)) out.push_back(free_side(region));
        return out;
    }
    Rect own{low, low, high, high};
    own[static_cast<std::size_t>(face.axis / 2 + (face.sign < 0 ? 2 : 0))] = face.plane;
    out.push_back({{bound(face.axis, face.sign, face.plane)}, own});
    // The horizontal tangent: Z for an X face (tangents Y, Z), X for a Z face (tangents X, Y).
    const int along = face.axis == 0 ? 2 : 0;
    const std::size_t at = face.axis == 0 ? 1 : 0;
    std::vector<std::array<double, 2>> spans;
    for (const Rect& rect : cover) spans.push_back({rect[at], rect[at + 2]});
    if (spans.empty()) return out;
    std::stable_sort(spans.begin(), spans.end());
    std::vector<std::array<double, 2>> merged{spans.front()};
    for (const auto& s : spans)
        if (s[0] <= merged.back()[1])
            merged.back()[1] = max_of(merged.back()[1], s[1]);
        else
            merged.push_back(s);
    auto between = [&](double lo, double hi) {
        Rect r{low, low, high, high};
        r[static_cast<std::size_t>(along / 2)] = lo;
        r[static_cast<std::size_t>(along / 2 + 2)] = hi;
        return r;
    };
    out.push_back({{bound(along, -1, merged.front()[0])}, between(low, merged.front()[0])});
    for (std::size_t i = 0; i + 1 < merged.size(); ++i)
        if (!thin(merged[i + 1][0] - merged[i][1]))
            out.push_back({{bound(along, -1, merged[i + 1][0]), bound(along, 1, merged[i][1])},
                           between(merged[i][1], merged[i + 1][0])});
    out.push_back({{bound(along, 1, merged.back()[1])}, between(merged.back()[1], high)});
    return out;
}

std::vector<FaceSide> openings(const Face& side, double y_lo, double y_hi) {
    std::vector<std::size_t> beside;
    std::vector<Rect> cover;
    for (std::size_t k = 0; k < side.cover.size(); ++k)
        if (at_height(side, k, y_lo, y_hi)) {
            beside.push_back(k);
            cover.push_back(side.cover[k]);
        }
    const std::size_t along = side.axis == 0 ? 1 : 0;  // the horizontal tangent
    const auto closed = [&](const SideBound& b) {
        const std::size_t edge = b.direction < 0 ? along : along + 2;
        return std::none_of(beside.begin(), beside.end(), [&](std::size_t k) {
            return side.cover[k][edge] == b.plane && !side.closed.at(k)[edge];
        });
    };
    std::vector<FaceSide> out = face_sides(side, cover);
    out.erase(out.begin());  // its own side
    out.erase(std::remove_if(out.begin(), out.end(),
                             [&](const FaceSide& s) { return std::all_of(s.bounds.begin(), s.bounds.end(), closed); }),
              out.end());
    return out;
}

SceneGeometry::SceneGeometry(const std::vector<Box>& solids) {
    for (const Box& s : solids)
        boxes_.push_back({s[0] - kHalfWidth, s[1] - kBodyHeight, s[2] - kHalfWidth,
                          s[3] + kHalfWidth, s[4], s[5] + kHalfWidth});
    table_id_ = "faces:" + digest(codec::encode(all_faces()));
}

namespace {

// One connected component of the faces of `members` on one plane, clipped by every box.
struct Component {
    std::string id;
    double plane{};
    std::vector<std::int64_t> members;  // sorted
    std::vector<Rect> cover, regions;   // cover: maximal rectangles; regions: those shrunk (erode), may be empty
    std::vector<std::array<bool, 4>> closed;  // each cover rectangle's [u0, v0, u1, v1] edge: whether it is closed
};

std::vector<Component> components_of(const std::vector<NumBox>& boxes, int axis, std::int64_t sign, double clearance,
                                     std::vector<std::int64_t> members) {
    std::sort(members.begin(), members.end());
    const int u = kTangentAxes[axis][0], v = kTangentAxes[axis][1];
    // dicts keyed by plane value, keeping the first key object seen
    std::vector<double> planes;
    std::vector<std::vector<Fragment>> buckets;
    auto slot = [&](double plane) {
        for (std::size_t k = 0; k < planes.size(); ++k)
            if (planes[k] == plane) return k;
        planes.push_back(plane);
        buckets.emplace_back();
        return planes.size() - 1;
    };
    for (auto i : members) {
        const NumBox& box = boxes[i];
        const Rect rect{box[u], box[v], box[u + 3], box[v + 3]};
        const double plane = box[sign < 0 ? axis : axis + 3];
        const std::size_t k = slot(plane);
        std::vector<NumBox> pieces{embed(rect)};
        for (const NumBox& other : boxes) {
            const Rect cut{other[u], other[v], other[u + 3], other[v + 3]};
            if (!(other[axis] < plane && plane < other[axis + 3]) || !overlap(rect, cut))
                continue;
            const NumBox cutter{cut[0], -1.0, cut[1], cut[2], 1.0, cut[3]};
            std::vector<NumBox> next;
            for (const auto& piece : pieces)
                for (const auto& b : subtract_open(piece, cutter))
                    if (b[0] < b[3] && b[2] < b[5]) next.push_back(b);
            pieces = std::move(next);
        }
        std::vector<Rect> projected;
        for (const auto& b : pieces) projected.push_back(project(b));
        for (const auto& r : cover(projected)) buckets[k].emplace_back(i, r);
    }
    const std::array<double, 2> shrink{u == 1 ? 0. : clearance, v == 1 ? 0. : clearance};
    std::vector<std::size_t> order(planes.size());
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(order.begin(), order.end(),
                     [&](std::size_t a, std::size_t b) { return planes[a] < planes[b]; });
    std::vector<Component> result;
    for (std::size_t k : order) {
        const double plane = planes[k];
        for (const auto& [component_cover, contributors] : components(buckets[k])) {
            std::vector<std::int64_t> owners = contributors;
            std::sort(owners.begin(), owners.end());
            // The cover as maximal rectangles: a point strictly inside the face is strictly inside one of them (a point
            // on the line between two strips is strictly inside neither).
            const std::vector<Rect> maximal = maximal_rectangles(component_cover);
            Array cover_values;
            for (const auto& r : maximal) cover_values.push_back(rect_value(r));
            const std::string key = geometry_key(array({integer_value(axis), integer_value(sign), value(plane),
                                                        array(cover_values)}));
            // An edge is open where it is a member's own edge (the player standing on a top, with its head against an
            // underside, or beside a block, is not at the face) and closed where another block hides the face beyond
            // it. An own edge and a cut edge facing the same way never share a line: they differ by the half-width or
            // the body height.
            std::vector<std::array<bool, 4>> closed;
            for (const auto& r : maximal) {
                std::array<bool, 4> edge{true, true, true, true};
                for (auto i : owners) {
                    const NumBox& b = boxes[i];
                    for (std::size_t t = 0; t < 2; ++t) {  // the edges across tangent t, over the other tangent's span
                        const int along = t == 0 ? v : u, across = t == 0 ? u : v;
                        const std::size_t o = 1 - t;
                        if (!(std::max(b[along], r[o]) < std::min(b[along + 3], r[o + 2])))
                            continue;
                        edge[t] = edge[t] && b[across] != r[t];
                        edge[t + 2] = edge[t + 2] && b[across + 3] != r[t + 2];
                    }
                }
                closed.push_back(edge);
            }
            // Every edge keeps the margin, a neighbour's cut included: a region is where the solver may place the player.
            result.push_back({"surface:" + key, plane, owners, maximal, erode(component_cover, shrink),
                              std::move(closed)});
        }
    }
    return result;
}

std::size_t direction(int axis, std::int64_t sign) { return static_cast<std::size_t>(2 * axis + (sign > 0)); }

}  // namespace

std::vector<ContactOption> SceneGeometry::contact_options(int axis, std::int64_t sign, double clearance,
                                                          std::vector<std::int64_t> members) const {
    std::vector<ContactOption> result;
    for (auto& c : components_of(boxes_, axis, sign, clearance, std::move(members))) {
        if (c.regions.empty()) continue;
        result.push_back({c.id, c.plane, std::move(c.members), std::move(c.regions)});
    }
    return result;
}

SceneGeometry::SceneGeometry(const std::vector<Box>& solids, std::vector<std::string> block_ids)
    : SceneGeometry(solids) {
    if (block_ids.size() != boxes_.size()) fail("The face table needs one block id per solid");
    block_ids_ = std::move(block_ids);
    table_ = true;
    build_faces();
    table_id_ = "faces:" + digest(codec::encode(all_faces()));
}

void SceneGeometry::build_faces() {
    std::vector<std::int64_t> all(boxes_.size());
    std::iota(all.begin(), all.end(), 0);
    for (int axis = 0; axis < 3; ++axis)
        for (std::int64_t sign : {-1, 1}) {
            static const char* const kSides[3][2] = {{" X-", " X+"}, {" under", ""}, {" Z-", " Z+"}};
            const std::size_t d = direction(axis, sign);
            const int u = kTangentAxes[axis][0], v = kTangentAxes[axis][1];
            std::vector<Face>& out = faces_[d];
            std::vector<std::array<double, 4>> order_keys;  // plane, then the cover's lowest world X, Z and Y
            for (auto& c : components_of(boxes_, axis, sign, kSolverMargin, all)) {
                std::set<std::string> ids;  // byte order is code-point order for UTF-8
                for (auto m : c.members) ids.insert(block_ids_[static_cast<std::size_t>(m)]);
                std::string name;
                for (const auto& id : ids) name += (name.empty() ? "" : "+") + id;
                std::array<double, 3> low{INFINITY, INFINITY, INFINITY};
                low[static_cast<std::size_t>(axis)] = c.plane;
                for (const auto& r : c.cover) {
                    low[static_cast<std::size_t>(u)] = std::min(low[static_cast<std::size_t>(u)], r[0]);
                    low[static_cast<std::size_t>(v)] = std::min(low[static_cast<std::size_t>(v)], r[1]);
                }
                order_keys.push_back({c.plane, low[0], low[2], low[1]});
                out.push_back({name + kSides[axis][sign > 0], std::move(c.id), axis, sign, c.plane,
                               std::move(c.members), std::move(c.cover), std::move(c.regions), std::move(c.closed)});
            }
            std::map<std::string, std::vector<std::size_t>> same;
            for (std::size_t i = 0; i < out.size(); ++i) same[out[i].name].push_back(i);
            for (auto& [_, indices] : same) {
                if (indices.size() < 2) continue;
                std::stable_sort(indices.begin(), indices.end(),
                                 [&](std::size_t a, std::size_t b) { return order_keys[a] < order_keys[b]; });
                for (std::size_t k = 0; k < indices.size(); ++k) out[indices[k]].name += "#" + std::to_string(k + 1);
            }
            for (std::size_t i = 0; i < out.size(); ++i) {
                by_name_.emplace(out[i].name, std::pair{d, i});
                by_id_.emplace(out[i].id, std::pair{d, i});
            }
        }
    for (std::size_t d = 0; d < faces_.size(); ++d)
        for (const Face& f : faces_[d])
            if (!f.regions.empty()) contact_faces_[d].push_back(&f);
    build_properties();
    build_missing_floor();
    build_reach();
}

void SceneGeometry::build_missing_floor() {
    constexpr double kLow = 1e-3;     // a floor edge's height either way: less than any retained height above a top
    constexpr double kBeside = .01;   // past an edge's end or line, wider than kEdgeTolerance
    for (const Face& top : faces_[direction(1, 1)]) {
        if (top.cover.size() < 2) continue;
        Rect box = top.cover.front();
        for (const Rect& r : top.cover)
            box = {min_of(box[0], r[0]), min_of(box[1], r[1]), max_of(box[2], r[2]), max_of(box[3], r[3])};
        const auto on_floor = [&](double x, double z) {
            return std::any_of(top.cover.begin(), top.cover.end(),
                               [&](const Rect& r) { return r[0] < x && x < r[2] && r[1] < z && z < r[3]; });
        };
        const auto outer = [&](const Edge& e) {  // on the box itself: past it there is nothing to go round
            const std::size_t side = (e.axis == 0 ? 0 : 1) + (e.sign > 0 ? 2 : 0);
            return std::fabs(e.coordinate - box[side]) <= kEdgeTolerance;
        };
        MissingFloor missing;
        std::map<std::string, int> count;
        for (const Edge& e : top.edges) {
            if (outer(e)) continue;
            static const char* const kSides[2][2] = {{" floor X+", " floor X-"}, {" floor Z+", " floor Z-"}};
            Face wall;
            wall.floor_edge = true;
            wall.name = top.name + kSides[e.axis == 0 ? 0 : 1][e.sign > 0];
            wall.name += "#" + std::to_string(++count[wall.name]);
            wall.axis = e.axis;
            wall.sign = -e.sign;  // toward the floor
            wall.plane = e.coordinate;
            // An end is a way past when there is floor beyond it on the missing side of the line.
            const auto closed = [&](double end, double way) {
                const double across = e.coordinate + static_cast<double>(e.sign) * kBeside, along = end + way * kBeside;
                return e.axis == 0 ? !on_floor(across, along) : !on_floor(along, across);
            };
            const bool lo = closed(e.lo, -1.), hi = closed(e.hi, 1.);
            const double under = top.plane - kLow, over = top.plane + kLow;
            wall.cover = {e.axis == 0 ? Rect{under, e.lo, over, e.hi} : Rect{e.lo, under, e.hi, over}};
            wall.closed = {e.axis == 0 ? std::array<bool, 4>{true, lo, true, hi} : std::array<bool, 4>{lo, true, hi, true}};
            missing.edges.push_back(std::move(wall));
        }
        // The parts left out, as the cells of the cover's own lines.
        std::vector<double> xs, zs;
        for (const Rect& r : top.cover) {
            xs.insert(xs.end(), {r[0], r[2]});
            zs.insert(zs.end(), {r[1], r[3]});
        }
        xs = sorted_set(xs);
        zs = sorted_set(zs);
        std::vector<Fragment> cells;
        for (std::size_t i = 0; i + 1 < xs.size(); ++i)
            for (std::size_t j = 0; j + 1 < zs.size(); ++j)
                if (!thin(xs[i + 1] - xs[i]) && !thin(zs[j + 1] - zs[j]) &&
                    !on_floor((xs[i] + xs[i + 1]) / 2, (zs[j] + zs[j + 1]) / 2))
                    cells.push_back({0, {xs[i], zs[j], xs[i + 1], zs[j + 1]}});
        for (auto& [cover_rects, _] : components(cells)) {
            Face part;
            part.name = top.name + " floor missing#" + std::to_string(missing.tops.size() + 1);
            part.axis = 1;
            part.sign = 1;
            part.plane = top.plane;
            part.cover = maximal_rectangles(cover_rects);
            part.closed.assign(part.cover.size(), {});
            for (Edge& e : pkc::edges(part))
                if (!outer(e)) part.edges.push_back(std::move(e));
            part.ways = ways_off(part);
            missing.tops.push_back(std::move(part));
        }
        if (missing.edges.empty()) continue;
        MissingFloor& kept = missing_floor_.emplace(top.name, std::move(missing)).first->second;
        const auto line = [](const Face& f) {  // [x0, z0, x1, z1]
            const auto [y0, y1, lo, hi] = side_extent(f, 0);
            return f.axis == 0 ? Rect{f.plane, lo, f.plane, hi} : Rect{lo, f.plane, hi, f.plane};
        };
        for (Face& a : kept.edges)
            for (const Face& b : kept.edges) {
                const Rect p = line(a), q = line(b);
                if (&a != &b && thin(std::max(p[0], q[0]) - std::min(p[2], q[2])) &&
                    thin(std::max(p[1], q[1]) - std::min(p[3], q[3])))
                    a.touching.push_back(&b);
            }
        for (const Face& f : kept.edges) missing_by_name_.emplace(f.name, &f);
        for (const Face& f : kept.tops) missing_by_name_.emplace(f.name, &f);
    }
}

namespace {

// Each cover rectangle as a flat box [x0, y0, z0, x1, y1, z1] at the face's plane.
std::vector<std::array<double, 6>> sheets(const Face& f) {
    std::vector<std::array<double, 6>> out;
    for (const Rect& r : f.cover) {
        std::array<double, 6> s{};
        s[f.axis] = s[f.axis + 3] = f.plane;
        s[kTangentAxes[f.axis][0]] = r[0];
        s[kTangentAxes[f.axis][1]] = r[1];
        s[kTangentAxes[f.axis][0] + 3] = r[2];
        s[kTangentAxes[f.axis][1] + 3] = r[3];
        out.push_back(s);
    }
    return out;
}

// Whether two boxes are within the touching gap of each other on every axis.
bool near_boxes(const std::array<double, 6>& a, const std::array<double, 6>& b) {
    for (int k = 0; k < 3; ++k)
        if (!thin(std::max(a[k], b[k]) - std::min(a[k + 3], b[k + 3]))) return false;
    return true;
}

}  // namespace

void SceneGeometry::build_properties() {
    // Every face in table order (direction, then index), with its sheets and their bounding box.
    std::vector<Face*> all;
    for (auto& direction_faces : faces_)
        for (Face& f : direction_faces) all.push_back(&f);
    std::vector<std::vector<std::array<double, 6>>> sheet(all.size());
    std::vector<std::array<double, 6>> box(all.size());
    for (std::size_t i = 0; i < all.size(); ++i) {
        sheet[i] = sheets(*all[i]);
        box[i] = {INFINITY, INFINITY, INFINITY, -INFINITY, -INFINITY, -INFINITY};
        for (const auto& s : sheet[i])
            for (int k = 0; k < 3; ++k) {
                box[i][k] = std::min(box[i][k], s[k]);
                box[i][k + 3] = std::max(box[i][k + 3], s[k + 3]);
            }
    }
    // Touching: sweep along X by the boxes' low ends, then compare sheets.
    std::vector<std::size_t> by_x(all.size());
    std::iota(by_x.begin(), by_x.end(), 0);
    std::sort(by_x.begin(), by_x.end(), [&](std::size_t a, std::size_t b) { return box[a][0] < box[b][0]; });
    std::vector<std::vector<std::size_t>> touching(all.size());
    for (std::size_t p = 0; p < by_x.size(); ++p)
        for (std::size_t q = p + 1; q < by_x.size(); ++q) {
            const std::size_t a = by_x[p], b = by_x[q];
            if (!thin(box[b][0] - box[a][3])) break;
            if (!near_boxes(box[a], box[b])) continue;
            bool touches = false;
            for (const auto& s : sheet[a])
                for (const auto& t : sheet[b]) touches = touches || near_boxes(s, t);
            if (!touches) continue;
            touching[a].push_back(b);
            touching[b].push_back(a);
        }
    for (std::size_t i = 0; i < all.size(); ++i) {
        std::sort(touching[i].begin(), touching[i].end());
        for (std::size_t j : touching[i]) all[i]->touching.push_back(all[j]);
    }
    // Edges: the side faces of a direction, ordered by plane, give the ones on an edge's line.
    std::array<std::vector<const Face*>, 6> by_plane;
    for (std::size_t d = 0; d < faces_.size(); ++d) {
        for (const Face& f : faces_[d]) by_plane[d].push_back(&f);
        std::stable_sort(by_plane[d].begin(), by_plane[d].end(),
                         [](const Face* a, const Face* b) { return a->plane < b->plane; });
    }
    // The faces of `direction` on the line `coordinate` with a cover rectangle overlapping [lo, hi], in table order.
    auto along = [&](std::size_t d, const Edge& edge) {
        const std::vector<const Face*>& sorted = by_plane[d];
        auto it = std::lower_bound(sorted.begin(), sorted.end(), edge.coordinate - kEdgeTolerance,
                                   [](const Face* f, double v) { return f->plane < v; });
        std::vector<const Face*> out;
        for (; it != sorted.end() && (*it)->plane <= edge.coordinate + kEdgeTolerance; ++it)
            for (std::size_t k = 0; k < (*it)->cover.size(); ++k) {
                const auto [y0, y1, h0, h1] = side_extent(**it, k);
                if (std::min(h1, edge.hi) - std::max(h0, edge.lo) > kEdgeTolerance) {
                    out.push_back(*it);
                    break;
                }
            }
        const Face* first = faces_[d].data();
        std::sort(out.begin(), out.end(), [&](const Face* a, const Face* b) { return a - first < b - first; });
        return out;
    };
    for (int axis : {1})
        for (std::int64_t sign : {-1, 1})
            for (Face& f : faces_[direction(axis, sign)]) {
                f.edges = edges(f);
                for (Edge& e : f.edges) {
                    e.sides = along(direction(e.axis, e.sign), e);
                    e.walls = along(direction(e.axis, -e.sign), e);
                }
                f.ways = ways_off(f);
            }
}

const NumBox* SceneGeometry::lowest_over(double feet, double top, const std::array<double, 2>& from, const std::array<double, 2>& to) const {
    const NumBox* lowest = nullptr;
    for (const NumBox& b : boxes_)
        if (feet <= b[1] && b[1] < (lowest ? (*lowest)[1] : top) && b[0] < std::max(from[0], to[0]) && std::min(from[0], to[0]) < b[3] &&
            b[2] < std::max(from[1], to[1]) && std::min(from[1], to[1]) < b[5])
            lowest = &b;
    return lowest;
}

const std::vector<Face>& SceneGeometry::faces(int axis, std::int64_t sign) const {
    if (!table_) fail("This scene geometry has no face table");
    return faces_[direction(axis, sign)];
}

const std::vector<const Face*>& SceneGeometry::contact_faces(int axis, std::int64_t sign) const {
    if (!table_) fail("This scene geometry has no face table");
    return contact_faces_[direction(axis, sign)];
}

const Face* SceneGeometry::find_face(const std::string& name) const {
    const auto found = by_name_.find(name);
    if (found != by_name_.end()) return &faces_[found->second.first][found->second.second];
    const auto missing = missing_by_name_.find(name);
    return missing == missing_by_name_.end() ? nullptr : missing->second;
}

const SceneGeometry::MissingFloor* SceneGeometry::missing_floor(const std::string& top) const {
    const auto found = missing_floor_.find(top);
    return found == missing_floor_.end() ? nullptr : &found->second;
}

const Face& SceneGeometry::face(const std::string& name) const {
    if (const Face* found = find_face(name)) return *found;
    fail("No face named '" + name + "'");
}

const Face* SceneGeometry::face_by_id(const std::string& id) const {
    const auto found = by_id_.find(id);
    return found == by_id_.end() ? nullptr : &faces_[found->second.first][found->second.second];
}

std::array<double, 4> side_extent(const Face& side, std::size_t rectangle) {
    const Rect& r = side.cover.at(rectangle);  // tangents Y, Z for an X face, X, Y for a Z face
    return side.axis == 0 ? std::array<double, 4>{r[0], r[2], r[1], r[3]}
                          : std::array<double, 4>{r[1], r[3], r[0], r[2]};
}

std::vector<Edge> edges(const Face& face) {
    if (face.axis != 1) fail("Only a top or underside has edges");
    const std::vector<Rect>& rects = face.cover;
    std::vector<Edge> pieces;
    for (int axis : {0, 2})
        for (std::int64_t sign : {-1, 1}) {
            const std::size_t at = axis == 0 ? (sign > 0 ? 2 : 0) : (sign > 0 ? 3 : 1);  // the edge's coordinate
            const std::size_t lo = axis == 0 ? 1 : 0;                                 // its extent along the other axis
            for (const Rect& r : rects) {
                const double c = r[at];
                // The parts of the edge no other rectangle continues past.
                std::vector<std::array<double, 2>> free{{r[lo], r[lo + 2]}};
                for (const Rect& o : rects) {
                    const double near = o[at == 0 || at == 1 ? at + 2 : at - 2], far = o[at];
                    const bool beyond = sign > 0 ? near <= c + kEdgeTolerance && far > c + kEdgeTolerance
                                                 : near >= c - kEdgeTolerance && far < c - kEdgeTolerance;
                    if (!beyond) continue;
                    std::vector<std::array<double, 2>> next;
                    for (const auto& [a, b] : free) {
                        if (o[lo] > a) next.push_back({a, min_of(b, o[lo])});
                        if (o[lo + 2] < b) next.push_back({max_of(a, o[lo + 2]), b});
                    }
                    free.clear();
                    for (const auto& s : next)
                        if (s[1] - s[0] > kEdgeTolerance) free.push_back(s);
                }
                for (const auto& [a, b] : free) pieces.push_back({axis, sign, r[at], a, b});
            }
        }
    std::stable_sort(pieces.begin(), pieces.end(), [](const Edge& a, const Edge& b) {
        return std::make_tuple(a.axis, a.sign, a.coordinate, a.lo) <
               std::make_tuple(b.axis, b.sign, b.coordinate, b.lo);
    });
    std::vector<Edge> out;
    for (const Edge& e : pieces) {
        if (!out.empty()) {
            Edge& last = out.back();
            if (last.axis == e.axis && last.sign == e.sign &&
                std::fabs(last.coordinate - e.coordinate) <= kEdgeTolerance &&
                e.lo <= last.hi + kEdgeTolerance) {
                last.hi = max_of(last.hi, e.hi);
                continue;
            }
        }
        out.push_back(e);
    }
    return out;
}

bool at_height(const Face& side, std::size_t rectangle, double y_lo, double y_hi) {
    const auto [y0, y1, h0, h1] = side_extent(side, rectangle);
    const std::array<bool, 4>& closed = side.closed.at(rectangle);
    const std::size_t y = side.axis == 0 ? 0 : 1;  // the height tangent: u for an X face, v for a Z face
    return (closed[y] ? y0 <= y_hi : y0 < y_hi) && (closed[y + 2] ? y_lo <= y1 : y_lo < y1);
}

bool overlaps(const Face& face, const std::array<double, 4>& region) {
    for (std::size_t k = 0; k < face.cover.size(); ++k) {
        const Rect& r = face.cover[k];
        const std::array<bool, 4>& closed = face.closed.at(k);
        bool all = true;
        for (std::size_t t = 0; t < 2 && all; ++t)
            all = (closed[t] ? region[t + 2] >= r[t] : region[t + 2] > r[t]) &&
                  (closed[t + 2] ? region[t] <= r[t + 2] : region[t] < r[t + 2]);
        if (all) return true;
    }
    return false;
}

std::size_t cover_rectangle(const Face& face, double u, double v) {
    for (std::size_t k = 0; k < face.cover.size(); ++k) {
        const Rect& r = face.cover[k];
        if (r[0] <= u && u <= r[2] && r[1] <= v && v <= r[3]) return k;
    }
    fail("No cover rectangle of face '" + face.name + "' holds the point");
}

NumBox contact_region(const Face& face, std::size_t rectangle) {
    if (face.axis != 1) fail("Only a top or underside has a contact region");
    const Rect& r = face.cover.at(rectangle);
    return face.sign > 0 ? NumBox{r[0], face.plane - kBodyHeight, r[1], r[2], face.plane, r[3]}
                         : NumBox{r[0], face.plane, r[1], r[2], face.plane + kBodyHeight, r[3]};
}

std::vector<std::array<double, 2>> blocked(const Edge& edge, double y) {
    std::vector<std::array<double, 2>> parts;
    for (const Face* wall : edge.walls)
        for (std::size_t k = 0; k < wall->cover.size(); ++k) {
            const auto [y0, y1, h0, h1] = side_extent(*wall, k);
            const double lo = std::max(h0, edge.lo), hi = std::min(h1, edge.hi);
            if (hi - lo > kEdgeTolerance && at_height(*wall, k, y, y)) parts.push_back({lo, hi});
        }
    std::sort(parts.begin(), parts.end());
    std::vector<std::array<double, 2>> out;
    for (const auto& p : parts)
        if (!out.empty() && p[0] <= out.back()[1] + kEdgeTolerance)
            out.back()[1] = std::max(out.back()[1], p[1]);
        else
            out.push_back(p);
    return out;
}

std::vector<std::array<double, 2>> open_parts(const Edge& edge, double y) {
    std::vector<std::array<double, 2>> out;
    double from = edge.lo;
    for (const auto& [lo, hi] : blocked(edge, y)) {
        if (lo - from > kEdgeTolerance) out.push_back({from, lo});
        from = std::max(from, hi);
    }
    if (edge.hi - from > kEdgeTolerance) out.push_back({from, edge.hi});
    return out;
}

std::vector<const Edge*> touched_edges(const Face& face, const Rect& region) {
    std::vector<const Edge*> out;
    for (const Edge& e : face.edges) {
        const std::size_t side = e.axis == 0 ? (e.sign > 0 ? 0 : 2) : (e.sign > 0 ? 1 : 3);  // the side on its line
        const std::size_t along = e.axis == 0 ? 1 : 0;
        if (std::fabs(region[side] - e.coordinate) <= kEdgeTolerance &&
            std::min(region[along + 2], e.hi) - std::max(region[along], e.lo) > kEdgeTolerance)
            out.push_back(&e);
    }
    return out;
}

bool borders(const Edge& edge, const Rect& rectangle, const Rect& region) {
    const std::size_t k = edge.axis == 0 ? 0 : 1, along = 1 - k;
    if (std::fabs(rectangle[edge.sign > 0 ? k + 2 : k] - edge.coordinate) > kEdgeTolerance) return false;
    const double lo = std::max({edge.lo, region[along], rectangle[along]}),
                 hi = std::min({edge.hi, region[along + 2], rectangle[along + 2]});
    return hi - lo > kEdgeTolerance;
}

std::vector<FaceSide> ways_off(const Face& face) {
    if (face.axis != 1) fail("Only a top or underside has ways off");
    std::vector<Rect> ways;
    for (const FaceSide& free : face_sides(face, face.cover))
        for (const Edge* e : touched_edges(face, free.region)) {
            const std::size_t along = e->axis == 0 ? 1 : 0;
            for (const auto& [lo, hi] : open_parts(*e, face.plane)) {
                if (std::min(free.region[along + 2], hi) - std::max(free.region[along], lo) <= kEdgeTolerance) continue;
                // Cut back along the edge where the open part ends at a wall rather than at the edge's own end.
                Rect way = free.region;
                if (lo > e->lo) way[along] = max_of(way[along], lo);
                if (hi < e->hi) way[along + 2] = min_of(way[along + 2], hi);
                ways.push_back(way);
            }
        }
    // One way per rectangle (a notch is touched by two or three edges), none inside another.
    auto within = [](const Rect& a, const Rect& b) { return a[0] >= b[0] && a[1] >= b[1] && a[2] <= b[2] && a[3] <= b[3]; };
    std::vector<FaceSide> out;
    for (std::size_t i = 0; i < ways.size(); ++i) {
        bool dropped = false;
        for (std::size_t j = 0; j < ways.size() && !dropped; ++j)
            dropped = j != i && within(ways[i], ways[j]) && (ways[i] != ways[j] || j < i);
        if (!dropped) out.push_back(free_side(ways[i]));
    }
    return out;
}

std::shared_ptr<const SceneGeometry> build_scene_geometry(const Scene& scene) {
    const CollisionScene& collision = scene.collision_scene.value();
    std::vector<std::string> ids(collision.solids.size());
    for (const Support& block : scene.blocks) ids.at(static_cast<std::size_t>(block.solid_index.value())) = block.id;
    return std::make_shared<const SceneGeometry>(collision.solids, std::move(ids));
}

const SceneGeometry& scene_geometry(const Scene& scene) {
    if (!scene.geometry) fail("The scene has no face table: only collision_boxes scenes have one");
    return *scene.geometry;
}

const Face& SceneGeometry::block_top(const std::string& block) const {
    const auto solid = std::find(block_ids_.begin(), block_ids_.end(), block);
    if (solid == block_ids_.end()) fail("No block '" + block + "'");
    std::vector<const Face*> tops;
    for (const Face& f : faces(1, 1))
        if (std::binary_search(f.members.begin(), f.members.end(), solid - block_ids_.begin())) tops.push_back(&f);
    if (tops.size() != 1) fail("Block '" + block + "' has " + std::to_string(tops.size()) + " top faces; expected one");
    return *tops.front();
}

const Face& SceneGeometry::start_face(const Scene& scene) const {
    return scene.start_face ? face(*scene.start_face) : block_top(scene.start_block);
}

const Face& SceneGeometry::goal_face(const Scene& scene) const {
    return scene.goal_face ? face(*scene.goal_face) : block_top(scene.goal_block);
}

std::vector<Face> SceneGeometry::all_faces() const {
    std::vector<Face> out;
    for (const auto& direction_faces : faces_) out.insert(out.end(), direction_faces.begin(), direction_faces.end());
    return out;
}

std::string SceneGeometry::table_id() const { return table_id_; }

}  // namespace pkc
