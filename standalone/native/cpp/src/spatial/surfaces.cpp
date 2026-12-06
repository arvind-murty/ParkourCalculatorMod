// Free rectangles and the scene geometry's contact faces and clusters. Coordinates keep their
// integer and real kinds (canonical digests tell 1 from 1.0), since contact options are named by a key over them.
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
#include "pkc/spatial/regions.hpp"
#include "pkc/vertical.hpp"
#include "sorted_set.hpp"

namespace pkc {
namespace {

const double kMinFreeWidth = .012;  // the narrowest free gap kept
const double kHalfWidth = f32(0.6) / 2;
const double kBodyHeight = f32(1.8);
const int kTangentAxes[3][2] = {{1, 2}, {0, 2}, {0, 1}};

bool thin(double width) { return width < kMinFreeWidth / 2; }

Num number_of(const Value& v) {
    if (auto* i = std::get_if<std::int64_t>(&v.data)) return whole(*i);
    return flt(std::get<double>(v.data));
}

Num max_of(const Num& a, const Num& b) { return b.value > a.value ? b : a; }  // `a` on ties
Num min_of(const Num& a, const Num& b) { return b.value < a.value ? b : a; }  // `a` on ties

NumBox embed(const Rect& r) { return {r[0], flt(0.0), r[1], r[2], flt(0.0), r[3]}; }
Rect project(const NumBox& b) { return {b[0], b[2], b[3], b[5]}; }

std::vector<Rect> cover(const std::vector<Rect>& rectangles) {  // _cover
    std::vector<NumBox> embedded;
    for (const auto& r : rectangles) embedded.push_back(embed(r));
    std::vector<Rect> out;
    for (const auto& b : canonical_cover(embedded)) out.push_back(project(b));
    return out;
}

std::optional<Rect> overlap(const Rect& a, const Rect& b, bool positive_area = true) {
    Rect r{max_of(a[0], b[0]), max_of(a[1], b[1]), min_of(a[2], b[2]), min_of(a[3], b[3])};
    if (positive_area) {
        if (r[0].value < r[2].value && r[1].value < r[3].value) return r;
    } else if (r[0].value <= r[2].value && r[1].value <= r[3].value) {
        return r;
    }
    return std::nullopt;
}

bool adjacent(const Rect& a, const Rect& b) {  // _adjacent
    double gap_u = std::max(a[0].value, b[0].value) - std::min(a[2].value, b[2].value);
    double gap_v = std::max(a[1].value, b[1].value) - std::min(a[3].value, b[3].value);
    return gap_u < kMinFreeWidth && gap_v < kMinFreeWidth && (gap_u < 0 || gap_v < 0);
}

using Fragment = std::pair<std::int64_t, Rect>;  // (owner solid, rect)

// _components: edge-connected fragment groups as (cover, owners in first-seen order).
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

std::vector<Rect> maximal_rectangles(const std::vector<Rect>& cover_rects) {  // _maximal_rectangles
    std::vector<Num> u_values, v_values;
    for (const auto& r : cover_rects) u_values.push_back(r[0]);
    for (const auto& r : cover_rects) u_values.push_back(r[2]);
    for (const auto& r : cover_rects) v_values.push_back(r[1]);
    for (const auto& r : cover_rects) v_values.push_back(r[3]);
    const std::vector<Num> us = sorted_set(u_values), vs = sorted_set(v_values);
    const std::size_t nu = us.size(), nv = vs.size();
    std::vector<std::vector<bool>> filled(nu ? nu - 1 : 0, std::vector<bool>(nv ? nv - 1 : 0, false));
    for (std::size_t i = 0; i + 1 < nu; ++i)
        for (std::size_t j = 0; j + 1 < nv; ++j) {
            const double mu = (us[i].value + us[i + 1].value) / 2, mv = (vs[j].value + vs[j + 1].value) / 2;
            filled[i][j] = std::any_of(cover_rects.begin(), cover_rects.end(), [&](const Rect& r) {
                return r[0].value <= mu && mu <= r[2].value && r[1].value <= mv && mv <= r[3].value;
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

std::vector<Rect> erode(const std::vector<Rect>& cover_rects, const std::array<Num, 2>& shrink) {  // _erode
    std::vector<Rect> pieces;
    for (const auto& r : maximal_rectangles(cover_rects)) {
        Rect piece{add(r[0], shrink[0]), add(r[1], shrink[1]), sub(r[2], shrink[0]), sub(r[3], shrink[1])};
        if (piece[0].value < piece[2].value && piece[1].value < piece[3].value) pieces.push_back(piece);
    }
    return cover(pieces);
}

Value rect_value(const Rect& r) { return array({value(r[0]), value(r[1]), value(r[2]), value(r[3])}); }

Value ints(const std::vector<std::int64_t>& values) {
    Array out;
    for (auto v : values) out.push_back(integer_value(v));
    return array(std::move(out));
}

}  // namespace

std::vector<Rect> free_rectangles(const std::vector<NumBox>& boxes) {
    std::vector<Num> edge_values;
    for (const auto& b : boxes) {
        edge_values.push_back(b[0]);
        edge_values.push_back(b[3]);
    }
    std::vector<Num> xs{flt(-INFINITY)};
    for (const Num& x : sorted_set(edge_values)) xs.push_back(x);
    xs.push_back(flt(INFINITY));
    auto empty = [&](double x0, double x1, double z0, double z1) {
        return std::none_of(boxes.begin(), boxes.end(), [&](const NumBox& b) {
            return b[0].value < x1 && x0 < b[3].value && b[2].value < z1 && z0 < b[5].value;
        });
    };
    std::vector<Rect> result;
    for (std::size_t i = 0; i < xs.size(); ++i)
        for (std::size_t j = i + 1; j < xs.size(); ++j) {
            const Num xa = xs[i], xb = xs[j];
            if (thin(xb.value - xa.value)) continue;
            std::vector<std::array<Num, 2>> spans;
            for (const auto& b : boxes)
                if (b[0].value < xb.value && xa.value < b[3].value) spans.push_back({b[2], b[5]});
            std::stable_sort(spans.begin(), spans.end(), value_less<2>);
            Num start = flt(-INFINITY);
            std::vector<std::array<Num, 2>> free;
            for (const auto& [lo, hi] : spans) {
                if (lo.value > start.value) free.push_back({start, lo});
                start = max_of(start, hi);
            }
            free.push_back({start, flt(INFINITY)});
            for (const auto& [za, zb] : free) {
                if (thin(zb.value - za.value)) continue;
                if ((i > 0 && empty(xs[i - 1].value, xb.value, za.value, zb.value)) ||
                    (j < xs.size() - 1 && empty(xa.value, xs[j + 1].value, za.value, zb.value)))
                    continue;
                result.push_back({xa, za, xb, zb});
            }
        }
    return result;
}

Value face_sides(const Face& face, const Array& cover) {
    const Num low = flt(-INFINITY), high = flt(INFINITY);
    auto bound = [](int axis, std::int64_t direction, const Num& plane) {
        return array({text(std::string(1, "XYZ"[axis])), integer_value(direction), value(plane)});
    };
    Array out;
    auto side = [&](Array bounds, const Rect& region) { out.push_back(array({array(std::move(bounds)), rect_value(region)})); };
    auto rect_of = [](const Value& r) {
        const Array& v = items(r);
        return Rect{number_of(v[0]), number_of(v[1]), number_of(v[2]), number_of(v[3])};
    };
    if (face.axis == 1) {  // tangents X, Z
        std::vector<NumBox> boxes;
        for (const auto& r : cover) boxes.push_back(embed(rect_of(r)));
        for (const Rect& region : free_rectangles(boxes)) {
            Array bounds;
            if (!std::isinf(region[0].value)) bounds.push_back(bound(0, 1, region[0]));
            if (!std::isinf(region[2].value)) bounds.push_back(bound(0, -1, region[2]));
            if (!std::isinf(region[1].value)) bounds.push_back(bound(2, 1, region[1]));
            if (!std::isinf(region[3].value)) bounds.push_back(bound(2, -1, region[3]));
            side(std::move(bounds), region);
        }
        return array(std::move(out));
    }
    const Num plane = number_of(face.plane);
    Rect own{low, low, high, high};
    own[static_cast<std::size_t>(face.axis / 2 + (face.sign < 0 ? 2 : 0))] = plane;
    side({bound(face.axis, face.sign, plane)}, own);
    // The horizontal tangent: Z for an X face (tangents Y, Z), X for a Z face (tangents X, Y).
    const int along = face.axis == 0 ? 2 : 0;
    const std::size_t at = face.axis == 0 ? 1 : 0;
    std::vector<std::array<Num, 2>> spans;
    for (const auto& r : cover) {
        const Rect rect = rect_of(r);
        spans.push_back({rect[at], rect[at + 2]});
    }
    if (spans.empty()) return array(std::move(out));
    std::stable_sort(spans.begin(), spans.end(), value_less<2>);
    std::vector<std::array<Num, 2>> merged{spans.front()};
    for (const auto& s : spans)
        if (s[0].value <= merged.back()[1].value)
            merged.back()[1] = max_of(merged.back()[1], s[1]);
        else
            merged.push_back(s);
    auto between = [&](const Num& lo, const Num& hi) {
        Rect r{low, low, high, high};
        r[static_cast<std::size_t>(along / 2)] = lo;
        r[static_cast<std::size_t>(along / 2 + 2)] = hi;
        return r;
    };
    side({bound(along, -1, merged.front()[0])}, between(low, merged.front()[0]));
    for (std::size_t i = 0; i + 1 < merged.size(); ++i)
        if (!thin(merged[i + 1][0].value - merged[i][1].value))
            side({bound(along, -1, merged[i + 1][0]), bound(along, 1, merged[i][1])}, between(merged[i][1], merged[i + 1][0]));
    side({bound(along, 1, merged.back()[1])}, between(merged.back()[1], high));
    return array(std::move(out));
}

Value free_rectangles(const Value& boxes_value) {
    std::vector<NumBox> boxes;
    for (const auto& b : items(boxes_value)) {
        NumBox box;
        for (int i = 0; i < 6; ++i) box[i] = number_of(items(b)[i]);
        boxes.push_back(box);
    }
    Array out;
    for (const auto& r : free_rectangles(boxes)) out.push_back(rect_value(r));
    return array(std::move(out));
}

SceneGeometry::SceneGeometry(const Value& solids) {
    for (const auto& solid : items(solids)) {
        const Array& s = items(solid);
        boxes_.push_back({sub(number_of(s[0]), flt(kHalfWidth)), sub(number_of(s[1]), flt(kBodyHeight)),
                          sub(number_of(s[2]), flt(kHalfWidth)), add(number_of(s[3]), flt(kHalfWidth)),
                          number_of(s[4]), add(number_of(s[5]), flt(kHalfWidth))});
    }
}

namespace {

// One connected component of the faces of `members` on one plane, clipped by every box.
struct Component {
    std::string id;
    Num plane;
    std::vector<std::int64_t> members;  // sorted
    std::vector<Rect> cover, regions;   // cover: maximal rectangles; regions: disjoint strips, may be empty
    std::vector<std::array<bool, 4>> closed;  // each cover rectangle's [u0, v0, u1, v1] edge: whether it is closed
};

std::vector<Component> components_of(const std::vector<NumBox>& boxes, int axis, std::int64_t sign, const Num& clearance,
                                     std::vector<std::int64_t> members) {
    std::sort(members.begin(), members.end());
    const int u = kTangentAxes[axis][0], v = kTangentAxes[axis][1];
    // dicts keyed by plane value, keeping the first key object seen
    std::vector<Num> planes;
    std::vector<std::vector<Fragment>> buckets;
    auto slot = [&](const Num& plane) {
        for (std::size_t k = 0; k < planes.size(); ++k)
            if (planes[k].value == plane.value) return k;
        planes.push_back(plane);
        buckets.emplace_back();
        return planes.size() - 1;
    };
    for (auto i : members) {
        const NumBox& box = boxes[i];
        const Rect rect{box[u], box[v], box[u + 3], box[v + 3]};
        const Num plane = box[sign < 0 ? axis : axis + 3];
        const std::size_t k = slot(plane);
        std::vector<NumBox> pieces{embed(rect)};
        for (const NumBox& other : boxes) {
            const Rect cut{other[u], other[v], other[u + 3], other[v + 3]};
            if (!(other[axis].value < plane.value && plane.value < other[axis + 3].value) || !overlap(rect, cut))
                continue;
            const NumBox cutter{cut[0], flt(-1.0), cut[1], cut[2], flt(1.0), cut[3]};
            std::vector<NumBox> next;
            for (const auto& piece : pieces)
                for (const auto& b : subtract_open(piece, cutter))
                    if (b[0].value < b[3].value && b[2].value < b[5].value) next.push_back(b);
            pieces = std::move(next);
        }
        std::vector<Rect> projected;
        for (const auto& b : pieces) projected.push_back(project(b));
        for (const auto& r : cover(projected)) buckets[k].emplace_back(i, r);
    }
    const std::array<Num, 2> shrink{u == 1 ? whole(0) : clearance, v == 1 ? whole(0) : clearance};
    std::vector<std::size_t> order(planes.size());
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(order.begin(), order.end(),
                     [&](std::size_t a, std::size_t b) { return planes[a].value < planes[b].value; });
    std::vector<Component> result;
    for (std::size_t k : order) {
        const Num& plane = planes[k];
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
                        if (!(std::max(b[along].value, r[o].value) < std::min(b[along + 3].value, r[o + 2].value)))
                            continue;
                        edge[t] = edge[t] && b[across].value != r[t].value;
                        edge[t + 2] = edge[t + 2] && b[across + 3].value != r[t + 2].value;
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

Array rect_values(const std::vector<Rect>& rects) {
    Array out;
    for (const auto& r : rects) out.push_back(rect_value(r));
    return out;
}

std::size_t direction(int axis, std::int64_t sign) { return static_cast<std::size_t>(2 * axis + (sign > 0)); }

}  // namespace

Value SceneGeometry::contact_options(int axis, std::int64_t sign, const Value& clearance_value,
                                     std::vector<std::int64_t> members) const {
    Array result;
    for (auto& c : components_of(boxes_, axis, sign, number_of(clearance_value), std::move(members))) {
        if (c.regions.empty()) continue;
        result.push_back(array({text(c.id), value(c.plane), ints(c.members), array(rect_values(c.regions))}));
    }
    return array(std::move(result));
}

SceneGeometry::SceneGeometry(const Value& solids, std::vector<std::string> block_ids)
    : SceneGeometry(solids) {
    if (block_ids.size() != boxes_.size()) fail("The face table needs one block id per solid");
    block_ids_ = std::move(block_ids);
    table_ = true;
    build_faces();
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
            for (auto& c : components_of(boxes_, axis, sign, flt(kSolverMargin), all)) {
                std::set<std::string> ids;  // byte order is code-point order for UTF-8
                for (auto m : c.members) ids.insert(block_ids_[static_cast<std::size_t>(m)]);
                std::string name;
                for (const auto& id : ids) name += (name.empty() ? "" : "+") + id;
                Face face{name + kSides[axis][sign > 0], c.id, axis, sign, value(c.plane), c.members,
                          rect_values(c.cover), rect_values(c.regions), c.closed};
                std::array<double, 3> low{INFINITY, INFINITY, INFINITY};
                low[static_cast<std::size_t>(axis)] = c.plane.value;
                for (const auto& r : c.cover) {
                    low[static_cast<std::size_t>(u)] = std::min(low[static_cast<std::size_t>(u)], r[0].value);
                    low[static_cast<std::size_t>(v)] = std::min(low[static_cast<std::size_t>(v)], r[1].value);
                }
                order_keys.push_back({c.plane.value, low[0], low[2], low[1]});
                out.push_back(std::move(face));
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
                if (!out[i].regions.empty()) contact_faces_[d].push_back(out[i]);
            }
        }
}

const std::vector<Face>& SceneGeometry::faces(int axis, std::int64_t sign) const {
    if (!table_) fail("This scene geometry has no face table");
    return faces_[direction(axis, sign)];
}

const std::vector<Face>& SceneGeometry::contact_faces(int axis, std::int64_t sign) const {
    if (!table_) fail("This scene geometry has no face table");
    return contact_faces_[direction(axis, sign)];
}

const Face* SceneGeometry::find_face(const std::string& name) const {
    const auto found = by_name_.find(name);
    return found == by_name_.end() ? nullptr : &faces_[found->second.first][found->second.second];
}

const Face& SceneGeometry::face(const std::string& name) const {
    if (const Face* found = find_face(name)) return *found;
    fail("No face named '" + name + "'");
}

const Face* SceneGeometry::face_by_id(const std::string& id) const {
    const auto found = by_id_.find(id);
    return found == by_id_.end() ? nullptr : &faces_[found->second.first][found->second.second];
}

namespace {

Rect rect_at(const Face& face, std::size_t k) {
    const Array& r = items(face.cover.at(k));
    return {number_of(r[0]), number_of(r[1]), number_of(r[2]), number_of(r[3])};
}

}  // namespace

std::array<double, 4> side_extent(const Face& side, std::size_t rectangle) {
    const Rect r = rect_at(side, rectangle);  // tangents Y, Z for an X face, X, Y for a Z face
    return side.axis == 0 ? std::array<double, 4>{r[0].value, r[2].value, r[1].value, r[3].value}
                          : std::array<double, 4>{r[1].value, r[3].value, r[0].value, r[2].value};
}

std::vector<Edge> edges(const Face& face) {
    if (face.axis != 1) fail("Only a top or underside has edges");
    std::vector<Rect> rects;
    for (std::size_t k = 0; k < face.cover.size(); ++k) rects.push_back(rect_at(face, k));
    std::vector<Edge> pieces;
    for (int axis : {0, 2})
        for (std::int64_t sign : {-1, 1}) {
            const std::size_t at = axis == 0 ? (sign > 0 ? 2 : 0) : (sign > 0 ? 3 : 1);  // the edge's coordinate
            const std::size_t lo = axis == 0 ? 1 : 0;                                 // its extent along the other axis
            for (const Rect& r : rects) {
                const double c = r[at].value;
                // The parts of the edge no other rectangle continues past.
                std::vector<std::array<Num, 2>> free{{r[lo], r[lo + 2]}};
                for (const Rect& o : rects) {
                    const double near = o[at == 0 || at == 1 ? at + 2 : at - 2].value, far = o[at].value;
                    const bool beyond = sign > 0 ? near <= c + kEdgeTolerance && far > c + kEdgeTolerance
                                                 : near >= c - kEdgeTolerance && far < c - kEdgeTolerance;
                    if (!beyond) continue;
                    std::vector<std::array<Num, 2>> next;
                    for (const auto& [a, b] : free) {
                        if (o[lo].value > a.value) next.push_back({a, min_of(b, o[lo])});
                        if (o[lo + 2].value < b.value) next.push_back({max_of(a, o[lo + 2]), b});
                    }
                    free.clear();
                    for (const auto& s : next)
                        if (s[1].value - s[0].value > kEdgeTolerance) free.push_back(s);
                }
                for (const auto& [a, b] : free) pieces.push_back({axis, sign, r[at], a, b});
            }
        }
    std::stable_sort(pieces.begin(), pieces.end(), [](const Edge& a, const Edge& b) {
        return std::make_tuple(a.axis, a.sign, a.coordinate.value, a.lo.value) <
               std::make_tuple(b.axis, b.sign, b.coordinate.value, b.lo.value);
    });
    std::vector<Edge> out;
    for (const Edge& e : pieces) {
        if (!out.empty()) {
            Edge& last = out.back();
            if (last.axis == e.axis && last.sign == e.sign &&
                std::fabs(last.coordinate.value - e.coordinate.value) <= kEdgeTolerance &&
                e.lo.value <= last.hi.value + kEdgeTolerance) {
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
        const Rect r = rect_at(face, k);
        const std::array<bool, 4>& closed = face.closed.at(k);
        bool all = true;
        for (std::size_t t = 0; t < 2 && all; ++t)
            all = (closed[t] ? region[t + 2] >= r[t].value : region[t + 2] > r[t].value) &&
                  (closed[t + 2] ? region[t] <= r[t + 2].value : region[t] < r[t + 2].value);
        if (all) return true;
    }
    return false;
}

std::size_t cover_rectangle(const Face& face, double u, double v) {
    for (std::size_t k = 0; k < face.cover.size(); ++k) {
        const Rect r = rect_at(face, k);
        if (r[0].value <= u && u <= r[2].value && r[1].value <= v && v <= r[3].value) return k;
    }
    fail("No cover rectangle of face '" + face.name + "' holds the point");
}

NumBox contact_region(const Face& face, std::size_t rectangle) {
    if (face.axis != 1) fail("Only a top or underside has a contact region");
    const Rect r = rect_at(face, rectangle);
    const Num plane = number_of(face.plane);
    return face.sign > 0 ? NumBox{r[0], sub(plane, flt(kBodyHeight)), r[1], r[2], plane, r[3]}
                         : NumBox{r[0], plane, r[1], r[2], add(plane, flt(kBodyHeight)), r[3]};
}

std::vector<const Face*> SceneGeometry::sides(const Face& face, const Edge& edge) const {
    if (face.axis != 1) fail("Only a top or underside has sides");
    std::vector<const Face*> out;
    for (const Face& side : faces(edge.axis, edge.sign)) {
        if (std::fabs(number_of(side.plane).value - edge.coordinate.value) > kEdgeTolerance) continue;
        for (std::size_t k = 0; k < side.cover.size(); ++k) {
            const auto [y0, y1, h0, h1] = side_extent(side, k);
            if (std::min(h1, edge.hi.value) - std::max(h0, edge.lo.value) > kEdgeTolerance) {
                out.push_back(&side);
                break;
            }
        }
    }
    return out;
}

std::vector<std::array<double, 2>> SceneGeometry::blocked(const Edge& edge, double y) const {
    std::vector<std::array<double, 2>> parts;
    for (const Face& wall : faces(edge.axis, -edge.sign)) {
        if (std::fabs(number_of(wall.plane).value - edge.coordinate.value) > kEdgeTolerance) continue;
        for (std::size_t k = 0; k < wall.cover.size(); ++k) {
            const auto [y0, y1, h0, h1] = side_extent(wall, k);
            const double lo = std::max(h0, edge.lo.value), hi = std::min(h1, edge.hi.value);
            if (hi - lo > kEdgeTolerance && at_height(wall, k, y, y)) parts.push_back({lo, hi});
        }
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

std::vector<const Face*> SceneGeometry::touching_faces(const Face& face) const {
    // Each cover rectangle as a flat box at the face's plane.
    auto sheets = [](const Face& f) {
        std::vector<std::array<double, 6>> out;
        const double plane = number_of(f.plane).value;
        for (std::size_t k = 0; k < f.cover.size(); ++k) {
            const Rect r = rect_at(f, k);
            std::array<double, 6> s{};
            s[f.axis] = s[f.axis + 3] = plane;
            s[kTangentAxes[f.axis][0]] = r[0].value;
            s[kTangentAxes[f.axis][1]] = r[1].value;
            s[kTangentAxes[f.axis][0] + 3] = r[2].value;
            s[kTangentAxes[f.axis][1] + 3] = r[3].value;
            out.push_back(s);
        }
        return out;
    };
    const auto own = sheets(face);
    std::vector<const Face*> out;
    for (const auto& direction_faces : faces_)
        for (const Face& other : direction_faces) {
            if (&other == &face) continue;
            bool touches = false;
            for (const auto& a : own)
                for (const auto& b : sheets(other)) {
                    bool near = true;
                    for (int k = 0; k < 3; ++k) near = near && thin(std::max(a[k], b[k]) - std::min(a[k + 3], b[k + 3]));
                    touches = touches || near;
                }
            if (touches) out.push_back(&other);
        }
    return out;
}

SceneGeometry scene_geometry(const Value& scene) {
    const Value& solids = at(fields(at(fields(scene), "collisionScene")), "solids");
    std::vector<std::string> ids(items(solids).size());
    for (const auto& b : items(at(fields(scene), "blocks"))) {
        const Object& block = fields(b);
        ids.at(static_cast<std::size_t>(as_int(at(block, "solidIndex")))) = as_text(at(block, "id"));
    }
    return SceneGeometry(solids, std::move(ids));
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

const Face& SceneGeometry::start_face(const Value& scene) const {
    if (const Value* face = get(fields(scene), "startFace")) return this->face(as_text(*face));
    return block_top(as_text(at(fields(scene), "startBlock")));
}

const Face& SceneGeometry::goal_face(const Value& scene) const {
    if (const Value* face = get(fields(scene), "goalFace")) return this->face(as_text(*face));
    return block_top(as_text(at(fields(scene), "goalBlock")));
}

Value SceneGeometry::faces_value() const {
    Array out;
    for (const auto& direction_faces : faces_)
        for (const Face& f : direction_faces) {
            Array members;
            for (auto m : f.members) members.push_back(text(block_ids_[static_cast<std::size_t>(m)]));
            out.push_back(object({{"name", text(f.name)},
                                  {"id", text(f.id)},
                                  {"axis", text(std::string(1, "XYZ"[f.axis]))},
                                  {"sign", integer_value(f.sign)},
                                  {"plane", f.plane},
                                  {"members", array(std::move(members))},
                                  {"cover", array(f.cover)},
                                  {"regions", array(f.regions)}}));
        }
    return array(std::move(out));
}

}  // namespace pkc
