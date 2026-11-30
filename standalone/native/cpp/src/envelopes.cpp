// Reachable interval envelopes. Bounds keep integer and real kinds (canonical digests tell 1 from 1.0), and
// max/min keep the first operand on ties.
#include "pkc/envelopes.hpp"
#include "envelopes_internal.hpp"


#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <limits>
#include <map>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "codec.hpp"
#include "numerics/records.hpp"
#include "pkc/numerics/disk.hpp"
#include "pkc/vertical.hpp"
#include "value_ops.hpp"

namespace pkc::codec {

PKC_RECORD(SpaceBox);
PKC_RECORD(PhaseBoxes);
PKC_RECORD(Envelopes);

template <class R, class V>
void describe(R& b, V& v, SpaceBox*) {
    v.req("X", b.x);
    v.req("Y", b.y);
    v.req("Z", b.z);
}

template <class R, class V>
void describe(R& p, V& v, PhaseBoxes*) {
    v.req("Y", p.y);
    v.req("X", p.x);
    v.req("Z", p.z);
}

template <class R, class V>
void describe(R& e, V& v, Envelopes*) {
    v.req("states", e.states);
    v.req("phases", e.phases);
    v.req("velocities", e.velocities);
    v.req("contradiction", e.contradiction);
    v.req("radii", e.radii);
    v.req("origin", e.origin);
    v.opt("model", e.model);
    v.opt("modelKey", e.model_key);
}

}  // namespace pkc::codec

namespace pkc {

Value to_value(const Envelopes& envelopes) { return codec::encode(envelopes); }
Envelopes envelopes_from_value(const Value& value) { return codec::from_value<Envelopes>(value, "envelopes"); }

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

using StateBox = std::array<Interval, 3>;  // X, Z, Y

std::int64_t integer_of(const Value& value) { return std::get<std::int64_t>(value.data); }

Num num(const Value& value) {  // an integer or real operand
    if (auto* integer = std::get_if<std::int64_t>(&value.data)) return whole(*integer);
    if (auto* real_value = std::get_if<double>(&value.data)) return flt(*real_value);
    fail("expected a number");
}

Num clamp(const Num& value) { return num_max(flt(-kCap), num_min(flt(kCap), value)); }  // the vertical clamp

SpaceBox space(const StateBox& box) { return {box[0], box[2], box[1]}; }

const Interval& axis_of(const SpaceBox& box, const std::string& axis) {
    return axis == "X" ? box.x : axis == "Y" ? box.y : box.z;
}

const SpaceBox& phase_of(const PhaseBoxes& boxes, const std::string& phase) {
    return phase == "Y" ? boxes.y : phase == "X" ? boxes.x : boxes.z;
}

Value reason(std::int64_t state, int axis, const char* why) {
    return object({{"state", integer_value(state)}, {"axis", integer_value(axis)}, {"reason", text(why)}});
}

}  // namespace

// The cumulative travel radius after each tick (0 first) from `speed`, each tick's move padded by `margin`.
std::vector<double> travel_radii(double speed, const std::vector<Num>& magnitudes, const std::vector<Num>& frictions,
                                 double margin) {
    std::vector<double> radii = {0.};
    for (std::size_t t = 0; t < std::min(magnitudes.size(), frictions.size()); ++t) {
        double move = speed + magnitudes[t].value + margin;
        radii.push_back(radii.back() + move);
        speed = frictions[t].value * move;
    }
    return radii;
}

Envelopes reachable_envelopes(const Model& model, const Value& y_value, std::optional<std::int64_t> parent_ticks) {
    std::map<std::pair<std::int64_t, int>, Interval> bounds;
    for (const ConstraintRow& row : model.walls) {
        const std::string& mode = row.mode;
        if ((mode != "X" && mode != "Z") || row.t2) continue;
        auto& range =
            bounds.try_emplace({row.t1.value(), mode == "X" ? 0 : 1}, Interval{flt(-kInf), flt(kInf)}).first->second;
        const std::string& cmp = row.cmp;
        const Num& rhs = row.rhs;
        if (cmp == "GE" || cmp == "EQ") range[0] = num_max(range[0], sub(rhs, flt(1e-7)));
        if (cmp == "LE" || cmp == "EQ") range[1] = num_min(range[1], add(rhs, flt(1e-7)));
    }
    std::array<Num, 2> p_lo = model.position, p_hi = p_lo;
    std::array<Num, 2> v_lo = model.velocity, v_hi = v_lo;
    if (model.initial_intervals) {
        p_lo = (*model.initial_intervals)[0];
        p_hi = (*model.initial_intervals)[1];
        v_lo = (*model.initial_intervals)[2];
        v_hi = (*model.initial_intervals)[3];
    }
    std::map<std::pair<std::int64_t, std::int64_t>, const HorizontalContact*> contacts;  // later duplicates win
    for (const auto& contact : model.contacts) contacts[{contact.state, contact.axis}] = &contact;
    const std::int64_t ticks = model.ticks;
    const std::vector<bool> ladder = model.ladder_ticks.value_or(std::vector<bool>(ticks + 1, false));
    const std::vector<Num> &magnitudes = model.magnitude, &frictions = model.friction;
    const bool has_y = !is_null(y_value);
    std::vector<StateBox> states;
    std::vector<std::array<std::array<Num, 2>, 2>> velocities;  // [v_lo, v_hi]
    std::vector<std::array<Interval, 2>> movements;
    Value contradiction = kNull;
    for (std::int64_t tick = 0; tick <= ticks; ++tick) {
        for (int axis = 0; axis < 2; ++axis) {
            auto found = bounds.find({tick, axis});
            Interval range = found == bounds.end() ? Interval{flt(-kInf), flt(kInf)} : found->second;
            p_lo[axis] = num_max(p_lo[axis], range[0]);
            p_hi[axis] = num_min(p_hi[axis], range[1]);
            if (p_lo[axis].value > p_hi[axis].value + 1e-9 * (1 + std::fabs(p_lo[axis].value) + std::fabs(p_hi[axis].value)))
                contradiction = reason(tick, axis, "interval_reach_contradiction");
        }
        Interval height = {flt(-kInf), flt(kInf)};
        if (has_y) height = {num(items(y_value).at(tick)), num(items(y_value).at(tick))};
        states.push_back({Interval{p_lo[0], p_hi[0]}, Interval{p_lo[1], p_hi[1]}, height});
        velocities.push_back({v_lo, v_hi});
        if (!is_null(contradiction) || tick == ticks) break;
        Num magnitude = magnitudes.at(tick), friction = frictions.at(tick);
        std::array<Interval, 2> move;
        for (int axis = 0; axis < 2; ++axis) {
            Num movement_lo = sub(num_min(v_lo[axis], flt(0.)), magnitude);
            Num movement_hi = add(num_max(v_hi[axis], flt(0.)), magnitude);
            if (ladder.at(tick)) {
                movement_lo = clamp(movement_lo);
                movement_hi = clamp(movement_hi);
            }
            move[axis] = {sub(movement_lo, flt(1e-8)), add(movement_hi, flt(1e-8))};
            auto contact = contacts.find({tick + 1, axis});
            if (contact != contacts.end()) {
                Num plane = contact->second->plane;
                double direction = contact->second->direction.value;
                double lo = p_lo[axis].value, hi = p_hi[axis].value;
                if ((direction > 0 && (lo > plane.value + 1e-7 || hi + movement_hi.value < plane.value - 1e-7)) ||
                    (direction < 0 && (hi < plane.value - 1e-7 || lo + movement_lo.value > plane.value + 1e-7)))
                    contradiction = reason(tick + 1, axis, "contact_reach_contradiction");
                p_lo[axis] = p_hi[axis] = plane;
                v_lo[axis] = v_hi[axis] = flt(0.);
                continue;
            }
            Num padding = flt(1e-12 * (1 + std::fabs(p_lo[axis].value) + std::fabs(p_hi[axis].value) +
                                       std::fabs(movement_lo.value) + std::fabs(movement_hi.value)));
            p_lo[axis] = add(p_lo[axis], sub(movement_lo, padding));
            p_hi[axis] = add(p_hi[axis], add(movement_hi, padding));
            v_lo[axis] = sub(mul(movement_lo, friction), padding);
            v_hi[axis] = add(mul(movement_hi, friction), padding);
        }
        movements.push_back(move);
    }
    const std::size_t count = states.size();
    if (is_null(contradiction)) {
        for (int pass = 0; pass < 2; ++pass) {
            for (std::size_t t = count - 1; t-- > 0;)
                for (int i = 0; i < 2; ++i) {
                    const auto& [lo, hi] = movements[t][i];
                    states[t][i][0] = num_max(states[t][i][0], sub(states[t + 1][i][0], hi));
                    states[t][i][1] = num_min(states[t][i][1], sub(states[t + 1][i][1], lo));
                }
            for (std::size_t t = 0; t + 1 < count; ++t)
                for (int i = 0; i < 2; ++i) {
                    const auto& [lo, hi] = movements[t][i];
                    states[t + 1][i][0] = num_max(states[t + 1][i][0], add(states[t][i][0], lo));
                    states[t + 1][i][1] = num_min(states[t + 1][i][1], add(states[t][i][1], hi));
                }
            for (std::size_t t = 0; t < count; ++t)
                for (int i = 0; i < 2; ++i)
                    if (states[t][i][0].value > states[t][i][1].value + 1e-7)
                        contradiction = reason(static_cast<std::int64_t>(t), i, "interval_reach_contradiction");
        }
    }
    // phases[t] = {Y, X, Z} boxes, each {X, Z, Y} intervals.
    std::vector<std::array<StateBox, 3>> phases;
    for (std::size_t t = 0; t + 1 < count; ++t) {
        const StateBox &a = states[t], &b = states[t + 1];
        auto sweep = [&](int axis) {
            return Interval{num_min(a[axis][0], b[axis][0]), num_max(a[axis][1], b[axis][1])};
        };
        phases.push_back({StateBox{a[0], a[1], sweep(2)}, StateBox{sweep(0), a[1], b[2]}, StateBox{b[0], sweep(1), b[2]}});
    }
    // Named step/grind events describe realized Y, not the heights of both legacy
    // step probes, so their phases keep unknown Y and widen X/Z to the realized box.
    if (model.vertical) {
        for (const VerticalContact& contact : model.vertical->contacts) {
            const std::int64_t tick = contact.state - 1;
            if (!contact.movement_case || contact.movement_case->empty() || tick < 0 ||
                tick >= static_cast<std::int64_t>(phases.size()))
                continue;
            for (auto& phase : phases[tick]) phase[2] = {flt(-kInf), flt(kInf)};
            for (int p : {1, 2}) {  // phases X and Z
                for (int i = 0; i < 2; ++i) {
                    const Interval& range = states[tick][i];
                    const Interval& move = movements[tick][i];
                    const Interval& realized = states[tick + 1][i];
                    phases[tick][p][i] = {num_min(num_min(range[0], add(range[0], move[0])), realized[0]),
                                          num_max(num_max(range[1], add(range[1], move[1])), realized[1])};
                }
            }
        }
    }
    double speed;
    if (model.initial_intervals) {
        const std::array<Num, 2> &lo = (*model.initial_intervals)[2], &hi = (*model.initial_intervals)[3];
        auto widest = [&](int k) { return std::max(std::fabs(lo[k].value), std::fabs(hi[k].value)); };
        speed = std::hypot(widest(0), widest(1));
    } else {
        speed = std::hypot(model.velocity[0].value, model.velocity[1].value);
    }
    std::vector<double> radii = travel_radii(speed, magnitudes, frictions, 1e-8);
    std::int64_t constrained = 0;
    for (const auto& [key, range] : bounds) constrained = std::max(constrained, key.first);
    for (const auto& [key, contact] : contacts) constrained = std::max(constrained, key.first);
    if (is_null(contradiction)) {
        std::int64_t start = parent_ticks ? *parent_ticks + 1 : 1;
        std::int64_t earliest = parent_ticks ? std::max<std::int64_t>(0, *parent_ticks + 1 - kParentWindow) : 0;
        std::int64_t last = std::min<std::int64_t>(constrained, static_cast<std::int64_t>(count) - 1);
        for (std::int64_t j = start; j <= last && is_null(contradiction); ++j) {
            for (std::int64_t i = earliest; i < j; ++i) {
                double gaps[2];
                for (int axis = 0; axis < 2; ++axis)
                    gaps[axis] = std::max({0., states[j][axis][0].value - states[i][axis][1].value,
                                           states[i][axis][0].value - states[j][axis][1].value});
                double gap = std::hypot(gaps[0], gaps[1]);
                if (gap > radii[j] - radii[i] + 1e-7) {
                    contradiction = object({{"state", integer_value(j)},
                                            {"previousState", integer_value(i)},
                                            {"reason", text("norm_reach_contradiction")},
                                            {"gap", real(gap)},
                                            {"travelUpperBound", real(radii[j] - radii[i])}});
                    break;
                }
            }
        }
    }
    Envelopes out;
    for (const StateBox& s : states) out.states.push_back(space(s));
    for (const auto& phase : phases) out.phases.push_back({space(phase[0]), space(phase[1]), space(phase[2])});
    for (const auto& [lo, hi] : velocities) out.velocities.push_back({lo, hi});
    out.contradiction = contradiction;
    for (double radius : radii) out.radii.push_back(flt(radius));
    if (!model.initial_intervals) out.origin.value = model.position;
    return out;
}

Value interaction_reachability(const Envelopes& envelopes, const Value& interaction_value, bool refine,
                               const Value* objective) {
    const Object interaction = is_list(interaction_value) ? Object{{"rows", interaction_value}} : fields(interaction_value);
    auto ruled_out = [](Object fields_after) {
        Object out{{"ruledOut", boolean(true)}};
        for (auto& field : fields_after) out.push_back(std::move(field));
        return object(std::move(out));
    };
    const Value not_ruled_out = object({{"ruledOut", boolean(false)}, {"reason", text("not_ruled_out")}});
    if (is_truthy(envelopes.contradiction)) return ruled_out(fields(envelopes.contradiction));
    if (const Value* alternatives = get(interaction, "alternatives")) {
        Array results;
        for (const auto& item : items(*alternatives))
            results.push_back(interaction_reachability(envelopes, item, refine, objective));
        const bool all = std::all_of(results.begin(), results.end(),
                                     [](const Value& r) { return is_truthy(at(fields(r), "ruledOut")); });
        if (!results.empty() && all)
            return ruled_out({{"reason", text("all_interaction_alternatives_excluded")}, {"alternatives", array(results)}});
        return not_ruled_out;
    }
    const std::vector<SpaceBox>& states = envelopes.states;
    const auto count = static_cast<std::int64_t>(states.size());
    auto in_states = [&](const std::optional<std::int64_t>& t) { return t && *t >= 0 && *t < count; };
    std::map<std::pair<std::int64_t, std::string>, std::array<Num, 2>> tightened;
    std::vector<ConstraintRow> rows;
    if (const Value* listed = get(interaction, "rows")) rows = constraint_rows_from_value(*listed);
    for (const ConstraintRow& row : rows) {
        const std::optional<std::int64_t> t_value = row.t1 ? row.t1 : row.offset;
        if ((row.mode != "X" && row.mode != "Z") || !in_states(t_value)) continue;
        const std::string& axis = row.mode;
        const std::int64_t t = *t_value;
        auto found = tightened.find({t, axis});
        std::array<Num, 2> range;
        if (found != tightened.end()) {
            range = found->second;
        } else {
            range = axis_of(states[t], axis);
        }
        Num lo = range[0], hi = range[1];
        if (row.t2) {
            if (!in_states(row.t2)) continue;
            const auto& [a, b] = axis_of(states[*row.t2], axis);
            if (row.op == "MINUS") {
                std::tie(lo, hi) = std::make_pair(sub(lo, b), sub(hi, a));
            } else {
                std::tie(lo, hi) = std::make_pair(add(lo, a), add(hi, b));
            }
        }
        const Num& rhs = row.rhs;
        const std::string& cmp = row.cmp;
        const bool lower = cmp == "GE" || cmp == "EQ", upper = cmp == "LE" || cmp == "EQ";
        if ((lower && hi.value < rhs.value - 1e-7) || (upper && lo.value > rhs.value + 1e-7))
            return ruled_out({{"reason", text("interaction_row_unreachable")}, {"tick", integer_value(t)},
                              {"phase", text("state")}, {"axis", text(axis)},
                              {"reachable", array({value(lo), value(hi)})},
                              {"required", object({{"cmp", text(cmp)}, {"rhs", value(rhs)}})}});
        if (!row.t2)
            tightened[{t, axis}] = {lower ? num_max(lo, flt(rhs.value - 1e-7)) : lo,
                                    upper ? num_min(hi, flt(rhs.value + 1e-7)) : hi};
    }
    if (const Value* regions = get(interaction, "regions")) {
        const std::optional<std::array<Num, 2>>& origin = envelopes.origin.value;
        for (const auto& region_value : items(*regions)) {
            const Object& region = fields(region_value);
            const Value& t_value = at(region, "tick");
            const Value* phase_value = get(region, "phase");
            const std::string phase = phase_value ? as_text(*phase_value) : "state";
            const std::int64_t t = integer_of(t_value);
            const auto size = static_cast<std::int64_t>(phase == "state" ? states.size() : envelopes.phases.size());
            if (t < 0 || t >= size) continue;
            const SpaceBox& domain = phase == "state" ? states[t] : phase_of(envelopes.phases[t], phase);
            const Array& box = items(at(region, "bounds"));
            if (origin) {
                const Num& radius = envelopes.radii.at(phase == "state" || phase == "Y" ? t : t + 1);
                double gaps[2];
                for (int k = 0; k < 2; ++k) {
                    const int i = k * 2;
                    const Num c = (*origin)[k];
                    gaps[k] = num_max(num_max(sub(num(box[i]), c), flt(0.)), sub(c, num(box[i + 3]))).value;
                }
                const double gap = std::hypot(gaps[0], gaps[1]);
                if (gap > radius.value + 1e-7)
                    return ruled_out({{"reason", text("interaction_distance_unreachable")}, {"tick", t_value},
                                      {"phase", text(phase)}, {"gap", real(gap)}, {"travelUpperBound", value(radius)}});
            }
            const Value* interior = get(region, "interior");
            const bool inside = interior && is_truthy(*interior);
            for (int i = 0; i < 3; ++i) {
                const char* axis = i == 0 ? "X" : i == 1 ? "Y" : "Z";
                const Interval& range = axis_of(domain, axis);
                const double lo = range[0].value, hi = range[1].value;
                const double low = num(box[i]).value, high = num(box[i + 3]).value;
                const bool excluded = inside ? (hi <= low || lo >= high) : (hi < low - 1e-7 || lo > high + 1e-7);
                if (excluded)
                    return ruled_out({{"reason", text("interaction_region_unreachable")}, {"tick", t_value},
                                      {"phase", text(phase)}, {"axis", text(axis)},
                                      {"reachable", array({value(range[0]), value(range[1])})},
                                      {"required", array({box[i], box[i + 3]})}});
            }
        }
    }
    if (refine && envelopes.model) {
        const Value checked = disk_screen(*envelopes.model, rows, objective, DiskLimits{});
        if (!is_null(checked)) {
            const Object& c = fields(checked);
            if (as_text(at(c, "outcome")) == "infeasible") return ruled_out(fields(at(c, "proof")));
        }
    }
    return not_ruled_out;
}

Value interaction_reachability_many(const Envelopes& envelopes, const Value& interactions) {
    Array out;
    for (const auto& query : items(interactions)) out.push_back(interaction_reachability(envelopes, query));
    return array(std::move(out));
}

}  // namespace pkc
