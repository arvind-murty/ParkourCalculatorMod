// Box helpers, including a cover's nearest point and nearest set.
#include "pkc/spatial/cells.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

#include "../value_ops.hpp"

namespace pkc {

std::vector<NumBox> subtract_open(const NumBox& box, const NumBox& obstacle, bool boundaries) {
    for (int a = 0; a < 3; ++a)
        if (box[a] == box[a + 3] &&
            !(obstacle[a] < box[a] && box[a] < obstacle[a + 3]))
            return {box};
    for (int a = 0; a < 3; ++a)
        if (box[a] < box[a + 3] &&
            (box[a + 3] <= obstacle[a] || box[a] >= obstacle[a + 3]))
            return {box};
    NumBox middle = box;
    std::vector<NumBox> pieces;
    for (int axis = 0; axis < 3; ++axis) {
        if (middle[axis] == middle[axis + 3]) continue;
        const double lo = obstacle[axis] > middle[axis] ? obstacle[axis] : middle[axis];
        const double hi = obstacle[axis + 3] < middle[axis + 3] ? obstacle[axis + 3] : middle[axis + 3];
        if (middle[axis] < lo ||
            (boundaries && middle[axis] == lo && lo == obstacle[axis])) {
            NumBox piece = middle;
            piece[axis + 3] = lo;
            pieces.push_back(piece);
        }
        if (hi < middle[axis + 3] ||
            (boundaries && hi == middle[axis + 3] && middle[axis + 3] == obstacle[axis + 3])) {
            NumBox piece = middle;
            piece[axis] = hi;
            pieces.push_back(piece);
        }
        middle[axis] = lo;
        middle[axis + 3] = hi;
    }
    return pieces;
}

std::vector<Rect> outside(const Rect& a, const Rect& b) {
    std::vector<Rect> pieces;
    for (const NumBox& p : subtract_open({a[0], 0., a[1], a[2], 0., a[3]}, {b[0], -1., b[1], b[2], 1., b[3]}))
        pieces.push_back({p[0], p[2], p[3], p[5]});
    return pieces;
}

namespace {

double dist(const std::array<double, 3>& p, const std::array<double, 3>& point) {  // Euclidean distance
    return std::hypot(p[0] - point[0], p[1] - point[1], p[2] - point[2]);
}

bool point_less(const std::array<double, 3>& a, const std::array<double, 3>& b) {  // lexicographic by value
    for (std::size_t i = 0; i < 3; ++i)
        if (a[i] != b[i]) return a[i] < b[i];
    return false;
}

bool inside(const NumBox& a, const NumBox& b) {  // a within b
    for (std::size_t k = 0; k < 3; ++k)
        if (a[k] < b[k] || b[k + 3] < a[k + 3]) return false;
    return true;
}

// Boxes that touch and share their extent on two axes, joined into one; else none.
std::optional<NumBox> joined(const NumBox& a, const NumBox& b) {
    int shared = 0;
    for (std::size_t k = 0; k < 3; ++k) {
        if (a[k] > b[k + 3] || b[k] > a[k + 3]) return std::nullopt;
        shared += a[k] == b[k] && a[k + 3] == b[k + 3];
    }
    if (shared < 2) return std::nullopt;
    NumBox out{};
    for (std::size_t k = 0; k < 3; ++k) {
        out[k] = std::min(a[k], b[k]);
        out[k + 3] = std::max(a[k + 3], b[k + 3]);
    }
    return out;
}

}  // namespace

std::array<double, 3> nearest(const std::vector<NumBox>& cover, const std::array<double, 3>& point) {
    if (cover.empty()) fail("Anchor has no exposed landing region");
    std::array<double, 3> best{};
    double best_distance = 0.;
    bool found = false;
    for (const NumBox& b : cover) {
        std::array<double, 3> p{};
        for (std::size_t a = 0; a < 3; ++a) p[a] = std::min(std::max(point[a], b[a]), b[a + 3]);
        const double distance = dist(p, point);
        // min by (distance, p): a tie keeps the smaller point, then the first.
        if (!found || distance < best_distance || (distance == best_distance && point_less(p, best))) {
            best = p;
            best_distance = distance;
            found = true;
        }
    }
    return best;
}

NumBox point_box(const std::array<double, 3>& p) { return {p[0], p[1], p[2], p[0], p[1], p[2]}; }

std::vector<NumBox> merged(std::vector<NumBox> pieces) {
    for (bool changed = true; changed;) {
        changed = false;
        for (std::size_t a = 0; a < pieces.size() && !changed; ++a)
            for (std::size_t b = 0; b < pieces.size() && !changed; ++b) {
                if (a == b) continue;
                if (inside(pieces[b], pieces[a])) {
                    pieces.erase(pieces.begin() + static_cast<std::ptrdiff_t>(b));
                    changed = true;
                } else if (const std::optional<NumBox> j = joined(pieces[a], pieces[b])) {
                    pieces[a] = *j;
                    pieces.erase(pieces.begin() + static_cast<std::ptrdiff_t>(b));
                    changed = true;
                }
            }
    }
    return pieces;
}

std::vector<NumBox> nearest_set(const std::vector<NumBox>& region, const std::vector<NumBox>& target) {
    if (region.empty()) fail("Anchor has no exposed landing region");
    std::vector<NumBox> pieces;
    double best = 0.;
    for (const NumBox& r : region)
        for (const NumBox& t : target) {
            NumBox piece{};
            std::array<double, 3> gap{};
            for (std::size_t k = 0; k < 3; ++k) {
                const double lo = std::max(r[k], t[k]), hi = std::min(r[k + 3], t[k + 3]);
                if (lo <= hi) {  // overlap
                    piece[k] = lo;
                    piece[k + 3] = hi;
                } else {  // r's end nearest t
                    piece[k] = piece[k + 3] = r[k + 3] < t[k] ? r[k + 3] : r[k];
                    gap[k] = lo - hi;
                }
            }
            const double distance = std::hypot(gap[0], gap[1], gap[2]);
            if (pieces.empty() || distance < best) {
                pieces = {piece};
                best = distance;
            } else if (distance == best) {
                pieces.push_back(piece);
            }
        }
    return merged(std::move(pieces));
}

}  // namespace pkc
