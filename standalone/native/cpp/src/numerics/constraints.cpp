// Equivalent numerical rows. Group keys compare numbers by value (1 == 1.0), in first-seen order.
#include "pkc/numerics/constraints.hpp"

#include <optional>
#include <string>
#include <tuple>
#include <vector>

namespace pkc {

ReducedWalls reduce_walls(const std::vector<ConstraintRow>& walls) {
    using Key = std::tuple<ConstraintMode, std::optional<std::int64_t>, std::optional<std::int64_t>,
                           std::optional<RowOperation>, Comparison, std::optional<double>>;
    struct Group {
        Key key;
        std::size_t representative;
        std::vector<std::int64_t> sources;
    };
    std::vector<Group> groups;
    for (std::size_t index = 0; index < walls.size(); ++index) {
        const ConstraintRow& wall = walls[index];
        const Comparison cmp = wall.cmp;
        const bool simple = (wall.mode == ConstraintMode::x || wall.mode == ConstraintMode::z) && !wall.t2 &&
                            (cmp == Comparison::greater_equal || cmp == Comparison::less_equal);
        // Facing residuals wrap, so different facing bounds are not ordered like
        // scalar X/Z bounds. Relative and cross-axis rows only deduplicate exact
        // expressions; no coordinate rounding or algebraic relaxation occurs.
        const bool relative = wall.t2 && wall.mode != ConstraintMode::dxz && wall.mode != ConstraintMode::dzx;
        Key key{wall.mode, wall.t1, wall.t2,
                relative ? std::optional<RowOperation>(wall.op.value_or(RowOperation::plus)) : std::nullopt, cmp,
                simple ? std::nullopt : std::optional<double>(wall.rhs.value)};
        Group* group = nullptr;
        for (auto& candidate : groups)
            if (candidate.key == key) group = &candidate;
        if (!group) group = &groups.emplace_back(Group{std::move(key), index, {}});
        group->sources.push_back(static_cast<std::int64_t>(index));
        if (simple) {
            const double old = walls[group->representative].rhs.value;
            if (cmp == Comparison::greater_equal ? wall.rhs.value > old : wall.rhs.value < old) group->representative = index;
        }
    }
    ReducedWalls out;
    out.audit.original = static_cast<std::int64_t>(walls.size());
    out.audit.retained = static_cast<std::int64_t>(groups.size());
    for (auto& group : groups) {
        out.walls.push_back(walls[group.representative]);
        out.audit.representatives.push_back(static_cast<std::int64_t>(group.representative));
        out.audit.source_indices.push_back(std::move(group.sources));
    }
    return out;
}

}  // namespace pkc
