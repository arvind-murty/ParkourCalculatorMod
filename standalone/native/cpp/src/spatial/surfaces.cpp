// Free rectangles and the scene geometry's contact faces and clusters.
#include "pkc/spatial/surfaces.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <numeric>
#include <set>
#include <string>
#include <tuple>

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

std::vector<Rect> erode(const std::vector<Rect>& cover_rects, const std::array<double, 2>& shrink) {
    std::vector<Rect> pieces;
    for (const auto& r : maximal_rectangles(cover_rects)) {
        Rect piece{r[0] + shrink[0], r[1] + shrink[1], r[2] - shrink[0], r[3] - shrink[1]};
        if (piece[0] < piece[2] && piece[1] < piece[3]) pieces.push_back(piece);
    }
    return cover(pieces);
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
            std::stable_sort(spans.begin(), spans.end(), value_less<2>);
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

SceneGeometry::SceneGeometry(const std::vector<Box>& solids) {
    for (const Box& s : solids)
        boxes_.push_back({s[0] - kHalfWidth, s[1] - kBodyHeight, s[2] - kHalfWidth,
                          s[3] + kHalfWidth, s[4], s[5] + kHalfWidth});
}

std::vector<std::int64_t> SceneGeometry::touching(std::int64_t index, const std::vector<std::int64_t>& indices) const {
    // Every box overlapping the reach rectangle.
    const NumBox& box = boxes_[index];
    const double reach = kMinFreeWidth / 2;
    const double x0 = box[0] - reach, z0 = box[2] - reach, x1 = box[3] + reach,
                 z1 = box[5] + reach;
    std::vector<std::int64_t> result;
    for (std::int64_t b = 0; b < static_cast<std::int64_t>(boxes_.size()); ++b) {
        const NumBox& other = boxes_[b];
        if (!(other[0] <= x1 && x0 <= other[3] && other[2] <= z1 && z0 <= other[5])) continue;
        if (b == index || !std::binary_search(indices.begin(), indices.end(), b)) continue;
        bool touches = true;
        for (int k = 0; k < 3; ++k)
            touches = touches && thin(std::max(box[k], other[k]) - std::min(box[k + 3], other[k + 3]));
        if (touches) result.push_back(b);
    }
    return result;
}

std::vector<std::vector<std::int64_t>> SceneGeometry::cluster_groups(std::vector<std::int64_t> indices) const {
    std::sort(indices.begin(), indices.end());  // repeats stay
    std::map<std::int64_t, std::int64_t> parent;
    for (auto i : indices) parent[i] = i;
    auto root = [&](std::int64_t i) {
        while (parent[i] != i) {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        return i;
    };
    for (auto a : indices)
        for (auto b : touching(a, indices))
            if (b > a) parent[root(b)] = root(a);
    std::map<std::int64_t, std::vector<std::int64_t>> groups;
    std::vector<std::int64_t> order;
    for (auto i : indices) {
        const auto r = root(i);
        if (!groups.count(r)) order.push_back(r);
        groups[r].push_back(i);
    }
    std::vector<std::vector<std::int64_t>> result;
    for (auto r : order) result.push_back(groups[r]);
    std::sort(result.begin(), result.end());
    return result;
}

std::vector<ClusterSide> SceneGeometry::sides(const std::vector<std::int64_t>& members,
                                              const std::vector<std::int64_t>& active) const {
    std::vector<NumBox> boxes;
    for (auto k : active) boxes.push_back(boxes_[members[k]]);
    auto bound_less = [](const SideBound& a, const SideBound& b) {
        if (a.axis != b.axis) return a.axis < b.axis;
        if (a.direction != b.direction) return a.direction < b.direction;
        if (a.plane != b.plane) return a.plane < b.plane;
        return a.owners < b.owners;
    };
    std::vector<ClusterSide> sides;
    for (const Rect& region : free_rectangles(boxes)) {
        std::vector<SideBound> bounds;
        const std::tuple<Axis, int, std::int64_t, double> edges[4] = {
            {Axis::x, 3, 1, region[0]}, {Axis::x, 0, -1, region[2]}, {Axis::z, 5, 1, region[1]}, {Axis::z, 2, -1, region[3]}};
        for (const auto& [axis, edge, direction, plane] : edges) {
            if (std::isinf(plane)) continue;
            const bool x = axis == Axis::x;
            const int other[4] = {x ? 2 : 0, x ? 5 : 3, x ? 1 : 0, x ? 3 : 2};
            std::vector<std::int64_t> owners;
            for (std::size_t n = 0; n < active.size(); ++n) {
                const NumBox& b = boxes[n];
                if (b[edge] == plane && b[other[0]] <= region[other[3]] &&
                    region[other[2]] <= b[other[1]])
                    owners.push_back(members[active[n]]);
            }
            bounds.push_back({axis, direction, plane, owners});
        }
        std::stable_sort(bounds.begin(), bounds.end(), bound_less);
        sides.push_back({bounds, region});
    }
    std::stable_sort(sides.begin(), sides.end(), [](const ClusterSide& a, const ClusterSide& b) {
        // sides sorted by bounds: (axis, direction, plane) tuples compared in order
        for (std::size_t i = 0; i < std::min(a.bounds.size(), b.bounds.size()); ++i) {
            const SideBound &x = a.bounds[i], &y = b.bounds[i];
            if (x.axis != y.axis) return x.axis < y.axis;
            if (x.direction != y.direction) return x.direction < y.direction;
            if (x.plane != y.plane) return x.plane < y.plane;
        }
        return a.bounds.size() < b.bounds.size();
    });
    return sides;
}

std::vector<ContactOption> SceneGeometry::contact_options(int axis, std::int64_t sign, double clearance,
                                                          std::vector<std::int64_t> members) const {
    std::sort(members.begin(), members.end());
    const int u = kTangentAxes[axis][0], v = kTangentAxes[axis][1];
    // dicts keyed by plane value, keeping the first key object seen
    std::vector<double> planes;
    std::vector<std::vector<Fragment>> buckets;
    std::vector<std::vector<Rect>> faces;
    auto slot = [&](double plane) {
        for (std::size_t k = 0; k < planes.size(); ++k)
            if (planes[k] == plane) return k;
        planes.push_back(plane);
        buckets.emplace_back();
        faces.emplace_back();
        return planes.size() - 1;
    };
    for (auto i : members) {
        const NumBox& box = boxes_[i];
        const Rect rect{box[u], box[v], box[u + 3], box[v + 3]};
        const double plane = box[sign < 0 ? axis : axis + 3];
        const std::size_t k = slot(plane);
        faces[k].push_back(rect);
        std::vector<NumBox> pieces{embed(rect)};
        for (const NumBox& other : boxes_) {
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
    std::vector<ContactOption> result;
    for (std::size_t k : order) {
        double plane = planes[k];
        const std::vector<Rect> inner = erode(cover(faces[k]), shrink);
        for (const auto& [component_cover, contributors] : components(buckets[k])) {
            std::vector<Rect> overlaps;
            for (const auto& a : inner)
                for (const auto& b : component_cover)
                    if (auto o = overlap(a, b)) overlaps.push_back(*o);
            const std::vector<Rect> regions = cover(overlaps);
            if (regions.empty()) continue;
            std::vector<std::int64_t> owners = contributors;
            std::sort(owners.begin(), owners.end());
            Array cover_values;
            for (const auto& r : component_cover) cover_values.push_back(rect_value(r));
            const std::string key = geometry_key(array({integer_value(axis), integer_value(sign), value(plane),
                                                        array(cover_values)}));
            result.push_back({"surface:" + key, plane, std::move(owners), regions});
        }
    }
    return result;
}

std::vector<std::int64_t> SceneGeometry::near(double x0, double z0, double x1, double z1) const {
    std::vector<std::int64_t> found;
    for (std::size_t i = 0; i < boxes_.size(); ++i) {
        const NumBox& b = boxes_[i];
        if (b[0] <= x1 && x0 <= b[3] && b[2] <= z1 && z0 <= b[5])
            found.push_back(static_cast<std::int64_t>(i));
    }
    return found;
}

}  // namespace pkc
