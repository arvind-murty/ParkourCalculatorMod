// Equivalent numerical rows. Group keys compare numbers by value (1 == 1.0), in first-seen order.
#include "pkc/numerics/constraints.hpp"

#include <optional>
#include <string>
#include <tuple>
#include <vector>

#include "../schema.hpp"

namespace pkc {

ReducedWalls reduce_walls(const std::vector<ConstraintRow>& walls) {
    using Key = std::tuple<std::string, std::optional<std::int64_t>, std::optional<std::int64_t>,
                           std::optional<std::string>, std::string, std::optional<double>>;
    struct Group {
        Key key;
        std::size_t representative;
        Array sources;
    };
    std::vector<Group> groups;
    for (std::size_t index = 0; index < walls.size(); ++index) {
        const ConstraintRow& wall = walls[index];
        const std::string& cmp = wall.cmp;
        const bool simple = (wall.mode == "X" || wall.mode == "Z") && !wall.t2 && (cmp == "GE" || cmp == "LE");
        // Facing residuals wrap, so different facing bounds are not ordered like
        // scalar X/Z bounds. Relative and cross-axis rows only deduplicate exact
        // expressions; no coordinate rounding or algebraic relaxation occurs.
        const bool relative = wall.t2 && wall.mode != "DXZ" && wall.mode != "DZX";
        Key key{wall.mode, wall.t1, wall.t2,
                relative ? std::optional<std::string>(wall.op.value_or("PLUS")) : std::nullopt, cmp,
                simple ? std::nullopt : std::optional<double>(wall.rhs.value)};
        Group* group = nullptr;
        for (auto& candidate : groups)
            if (candidate.key == key) group = &candidate;
        if (!group) group = &groups.emplace_back(Group{std::move(key), index, {}});
        group->sources.push_back(integer_value(static_cast<std::int64_t>(index)));
        if (simple) {
            const double old = walls[group->representative].rhs.value;
            if (cmp == "GE" ? wall.rhs.value > old : wall.rhs.value < old) group->representative = index;
        }
    }
    ReducedWalls out;
    Array representatives, sources;
    for (const auto& group : groups) {
        out.walls.push_back(walls[group.representative]);
        representatives.push_back(integer_value(static_cast<std::int64_t>(group.representative)));
        sources.push_back(array(group.sources));
    }
    const auto retained = static_cast<std::int64_t>(groups.size());
    out.audit = object({{"original", integer_value(static_cast<std::int64_t>(walls.size()))},
                        {"retained", integer_value(retained)},
                        {"representatives", array(std::move(representatives))},
                        {"sourceIndices", array(std::move(sources))}});
    return out;
}

}  // namespace pkc
