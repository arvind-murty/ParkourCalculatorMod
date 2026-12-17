#include "pkc/heuristics/stepping.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "../value_ops.hpp"
#include "pkc/spatial/surfaces.hpp"

namespace pkc {
namespace {

After after_of(MovementCase movement_case) {
    switch (movement_case) {
        case MovementCase::normal_step:
        case MovementCase::slab_boost:
        case MovementCase::blip:
        case MovementCase::blip_up: return After::top;
        case MovementCase::corner_blip:
        case MovementCase::corner_blip_up:
        case MovementCase::corner_jump_cancel: return After::corner;
        case MovementCase::grind:
        case MovementCase::ceiling_hit: return After::underside;
    }
    return After::top;  // unreachable: every case is listed
}

// The horizontal rows among `rows` held at `state` alone whose name `named` accepts.
template <class Named>
std::vector<ConstraintRow> rows_at(const std::vector<ConstraintRow>& rows, std::int64_t state, Named named) {
    std::vector<ConstraintRow> out;
    for (const ConstraintRow& r : rows)
        if (r.t1 == state && (!r.t2 || *r.t2 == state) && r.mode != ConstraintMode::y && r.name && named(*r.name))
            out.push_back(r);
    return out;
}

}  // namespace

Stepping stepping(const CaseEvent& event) {
    Stepping out;
    // Only the flight cases record a lower face (movement/generation).
    if (event.lower_face) out.landing = CaseLanding{*event.lower_face, event.input};
    out.after = after_of(event.movement_case);
    out.face = event.face;
    out.state = event.input + 1;
    return out;
}

const char* region_rows(After after) {
    switch (after) {
        case After::top: return "case:region";
        case After::underside: return "case:finite";
        case After::corner: break;
    }
    fail("A corner's position after has no region rows");
}

std::vector<ConstraintRow> tick_rows(const std::vector<ConstraintRow>& rows, std::int64_t state) {
    std::vector<ConstraintRow> out;
    for (const ConstraintRow& r : rows)
        if (r.t1 == state && (!r.t2 || *r.t2 == state) && (r.mode == ConstraintMode::x || r.mode == ConstraintMode::z))
            out.push_back(r);
    return out;
}

std::vector<ConstraintRow> after_rows(const CaseEvent& event, const std::vector<ConstraintRow>& rows) {
    return tick_rows(rows, stepping(event).state);
}

std::vector<ConstraintRow> landing_rows(const CaseEvent& event, const std::vector<ConstraintRow>& rows) {
    const Stepping s = stepping(event);
    if (!s.landing) return {};
    return tick_rows(rows, s.landing->input);
}

std::vector<ConstraintRow> before_rows(const CaseEvent& event, const std::vector<ConstraintRow>& rows) {
    if (stepping(event).landing) return {};
    return rows_at(rows, event.input, [](const std::string& name) {
        return name == "case:outside" || name == "case:finite";
    });
}

Region before_region(const std::vector<ConstraintRow>& rows) {
    Region out = rows_region(rows);
    for (const ConstraintRow& r : rows) {
        if (r.name != "case:outside") continue;
        const std::size_t axis = r.mode == ConstraintMode::x ? 0 : 1;
        if (r.cmp == Comparison::less_equal) out[axis] = std::max(out[axis], r.rhs - kJumpTick);
        else out[axis + 2] = std::min(out[axis + 2], r.rhs + kJumpTick);
    }
    return out;
}

Region rows_region(const std::vector<ConstraintRow>& rows) {
    constexpr double inf = std::numeric_limits<double>::infinity();
    Region out{-inf, -inf, inf, inf};
    for (const ConstraintRow& r : rows) {
        const std::size_t axis = r.mode == ConstraintMode::x ? 0 : 1;
        if (r.cmp == Comparison::greater_equal) out[axis] = std::max(out[axis], r.rhs);
        else out[axis + 2] = std::min(out[axis + 2], r.rhs);
    }
    return out;
}

Region rows_region(const std::vector<ConstraintRow>& rows, const SpaceBox& reach) {
    return closed_region(rows_region(rows), reach);
}

Region closed_region(Region region, const SpaceBox& reach) {
    for (std::size_t i = 0; i < 2; ++i) {
        const Interval& range = i == 0 ? reach.x : reach.z;
        if (std::isinf(region[i])) region[i] = range[0];
        if (std::isinf(region[i + 2])) region[i + 2] = range[1];
    }
    return region;
}

std::optional<Region> within(Region region, const Region& bounds) {
    for (std::size_t i = 0; i < 2; ++i) {
        region[i] = std::max(region[i], bounds[i]);
        region[i + 2] = std::min(region[i + 2], bounds[i + 2]);
    }
    if (region[0] > region[2] || region[1] > region[3]) return std::nullopt;
    return region;
}

std::optional<Region> within(const Region& region, const SpaceBox& reach) {
    return within(region, Region{reach.x[0], reach.z[0], reach.x[1], reach.z[1]});
}

}  // namespace pkc
