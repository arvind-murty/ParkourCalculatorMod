#include "pkc/heuristics/stepping.hpp"

#include <algorithm>
#include <limits>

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

std::vector<ConstraintRow> after_rows(const CaseEvent& event, const std::vector<ConstraintRow>& rows) {
    const Stepping s = stepping(event);
    return rows_at(rows, s.state, [&](const std::string& name) {
        switch (s.after) {
            case After::top: return name == "case:region";
            case After::corner: return name == "case:cross_x" || name == "case:outside";
            case After::underside: return name == "case:finite";
        }
        return false;
    });
}

std::vector<ConstraintRow> landing_rows(const CaseEvent& event, const std::vector<ConstraintRow>& rows) {
    const Stepping s = stepping(event);
    if (!s.landing) return {};
    return rows_at(rows, s.landing->input, [](const std::string& name) { return name == "case:lower_landing"; });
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

}  // namespace pkc
