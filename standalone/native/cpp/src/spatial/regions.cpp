// Geometry keys and canonical covers.
#include "pkc/spatial/regions.hpp"

#include <algorithm>
#include <stdexcept>
#include <tuple>

#include "../value_ops.hpp"
#include "pkc/canonical.hpp"
#include "sorted_set.hpp"

namespace pkc {
namespace {

const double kMinFreeWidth = .012;  // the narrowest free gap kept
bool thin(double width) { return width < kMinFreeWidth / 2; }

}  // namespace

std::string geometry_key(const Value& value) { return sha256_hex(dumps(value, true, true)); }

std::vector<NumBox> canonical_cover(const std::vector<NumBox>& input) {
    const std::vector<NumBox> boxes = sorted_set(input);
    if (boxes.empty()) return {};
    const double height = boxes[0][1];
    for (const auto& b : boxes)
        if (b[1] != height || b[4] != height)
            fail("A support cover must lie on one horizontal plane");
    std::vector<NumBox> areas;
    for (const auto& b : boxes)
        if (b[0] < b[3] && b[2] < b[5]) areas.push_back(b);
    std::vector<double> edge_values;
    for (const auto& b : areas) {
        edge_values.push_back(b[0]);
        edge_values.push_back(b[3]);
    }
    const std::vector<double> edges = sorted_set(edge_values);
    using Interval = std::array<double, 2>;
    struct Strip {
        double x{}, xx{};
        std::vector<Interval> coverage;
    };
    auto same = [](const std::vector<Interval>& a, const std::vector<Interval>& b) {
        if (a.size() != b.size()) return false;
        for (std::size_t i = 0; i < a.size(); ++i)
            if (a[i][0] != b[i][0] || a[i][1] != b[i][1]) return false;
        return true;
    };
    std::vector<Strip> strips;
    for (std::size_t k = 0; k + 1 < edges.size(); ++k) {
        const double x = edges[k], xx = edges[k + 1];
        std::vector<Interval> intervals;
        for (const auto& b : areas)
            if (b[0] <= x && xx <= b[3]) intervals.push_back({b[2], b[5]});
        std::stable_sort(intervals.begin(), intervals.end());
        std::vector<Interval> merged;
        for (const auto& [lo, hi] : intervals) {
            if (!merged.empty() && lo <= merged.back()[1]) {
                const double prior = merged.back()[1];
                merged.back()[1] = prior > hi ? prior : hi;
            } else {
                merged.push_back({lo, hi});
            }
        }
        if (!strips.empty() && strips.back().xx == x && same(strips.back().coverage, merged)) {
            strips.back().xx = xx;
        } else if (!merged.empty()) {
            strips.push_back({x, xx, merged});
        }
    }
    std::vector<NumBox> result;
    for (const auto& strip : strips)
        for (const auto& [z, zz] : strip.coverage)
            if (!thin(strip.xx - strip.x) && !thin(zz - z))
                result.push_back({strip.x, height, z, strip.xx, height, zz});
    return sorted_set(result);
}

}  // namespace pkc
