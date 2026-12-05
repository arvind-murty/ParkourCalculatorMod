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
#include "envelope_records.hpp"
#include "pkc/numerics/disk.hpp"
#include "pkc/vertical.hpp"
#include "value_ops.hpp"

namespace pkc {

Value to_value(const Envelopes& envelopes) { return codec::encode(envelopes); }
Interaction phase_alternatives(std::int64_t tick, const Box& bounds, const std::vector<MovementPhase>& phases,
                               bool interior) {
    Interaction out;
    for (MovementPhase phase : phases) out.alternatives.push_back({{}, {{tick, phase, bounds, interior}}, {}});
    return out;
}

Envelopes envelopes_from_value(const Value& value) { return codec::from_value<Envelopes>(value, "envelopes"); }

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

using StateBox = std::array<Interval, 3>;  // X, Z, Y

Num clamp(const Num& value) { return num_max(flt(-kCap), num_min(flt(kCap), value)); }  // the vertical clamp

SpaceBox space(const StateBox& box) { return {box[0], box[2], box[1]}; }

const Interval& axis_of(const SpaceBox& box, Axis axis) {
    return axis == Axis::x ? box.x : axis == Axis::y ? box.y : box.z;
}

const SpaceBox& phase_of(const PhaseBoxes& boxes, MovementPhase phase) {
    return phase == MovementPhase::y ? boxes.y : phase == MovementPhase::x ? boxes.x : boxes.z;
}

ReachContradiction reason(std::int64_t state, int axis, ProofReason why) {
    return {state, axis, std::nullopt, why, {}, {}};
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

Envelopes reachable_envelopes(const Model& model, const std::optional<std::vector<Num>>& y,
                              std::optional<std::int64_t> parent_ticks) {
    std::map<std::pair<std::int64_t, int>, Interval> bounds;
    for (const ConstraintRow& row : model.walls) {
        const ConstraintMode mode = row.mode;
        if ((mode != ConstraintMode::x && mode != ConstraintMode::z) || row.t2) continue;
        auto& range =
            bounds.try_emplace({row.t1.value(), mode == ConstraintMode::x ? 0 : 1}, Interval{flt(-kInf), flt(kInf)}).first->second;
        const Comparison cmp = row.cmp;
        const Num& rhs = row.rhs;
        if (cmp == Comparison::greater_equal || cmp == Comparison::equal) range[0] = num_max(range[0], sub(rhs, flt(1e-7)));
        if (cmp == Comparison::less_equal || cmp == Comparison::equal) range[1] = num_min(range[1], add(rhs, flt(1e-7)));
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
    std::vector<StateBox> states;
    std::vector<std::array<std::array<Num, 2>, 2>> velocities;  // [v_lo, v_hi]
    std::vector<std::array<Interval, 2>> movements;
    std::optional<ReachContradiction> contradiction;
    for (std::int64_t tick = 0; tick <= ticks; ++tick) {
        for (int axis = 0; axis < 2; ++axis) {
            auto found = bounds.find({tick, axis});
            Interval range = found == bounds.end() ? Interval{flt(-kInf), flt(kInf)} : found->second;
            p_lo[axis] = num_max(p_lo[axis], range[0]);
            p_hi[axis] = num_min(p_hi[axis], range[1]);
            if (p_lo[axis].value > p_hi[axis].value + 1e-9 * (1 + std::fabs(p_lo[axis].value) + std::fabs(p_hi[axis].value)))
                contradiction = reason(tick, axis, ProofReason::interval_reach_contradiction);
        }
        Interval height = {flt(-kInf), flt(kInf)};
        if (y) height = {y->at(tick), y->at(tick)};
        states.push_back({Interval{p_lo[0], p_hi[0]}, Interval{p_lo[1], p_hi[1]}, height});
        velocities.push_back({v_lo, v_hi});
        if (contradiction || tick == ticks) break;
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
                    contradiction = reason(tick + 1, axis, ProofReason::contact_reach_contradiction);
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
    if (!contradiction) {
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
                        contradiction =
                            reason(static_cast<std::int64_t>(t), i, ProofReason::interval_reach_contradiction);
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
            if (!contact.movement_case || tick < 0 || tick >= static_cast<std::int64_t>(phases.size())) continue;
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
    if (!contradiction) {
        std::int64_t start = parent_ticks ? *parent_ticks + 1 : 1;
        std::int64_t earliest = parent_ticks ? std::max<std::int64_t>(0, *parent_ticks + 1 - kParentWindow) : 0;
        std::int64_t last = std::min<std::int64_t>(constrained, static_cast<std::int64_t>(count) - 1);
        for (std::int64_t j = start; j <= last && !contradiction; ++j) {
            for (std::int64_t i = earliest; i < j; ++i) {
                double gaps[2];
                for (int axis = 0; axis < 2; ++axis)
                    gaps[axis] = std::max({0., states[j][axis][0].value - states[i][axis][1].value,
                                           states[i][axis][0].value - states[j][axis][1].value});
                double gap = std::hypot(gaps[0], gaps[1]);
                if (gap > radii[j] - radii[i] + 1e-7) {
                    contradiction = ReachContradiction{j, std::nullopt, i, ProofReason::norm_reach_contradiction,
                                                       flt(gap), flt(radii[j] - radii[i])};
                    break;
                }
            }
        }
    }
    Envelopes out;
    for (const StateBox& s : states) out.states.push_back(space(s));
    for (const auto& phase : phases) out.phases.push_back({space(phase[0]), space(phase[1]), space(phase[2])});
    for (const auto& [lo, hi] : velocities) out.velocities.push_back({lo, hi});
    out.contradiction.value = contradiction;
    for (double radius : radii) out.radii.push_back(flt(radius));
    if (!model.initial_intervals) out.origin.value = model.position;
    return out;
}

ReachVerdict interaction_reachability(const Envelopes& envelopes, const Interaction& interaction, bool refine,
                                      const Objective* objective) {
    const auto ruled_out = [](ProofReason reason) {
        ReachVerdict out;
        out.ruled_out = true;
        out.reason = reason;
        return out;
    };
    ReachVerdict not_ruled_out;
    not_ruled_out.reason = ProofReason::not_ruled_out;
    if (envelopes.contradiction.value) return contradiction_verdict(*envelopes.contradiction.value);
    if (!interaction.alternatives.empty()) {
        std::vector<ReachVerdict> results;
        for (const Interaction& item : interaction.alternatives)
            results.push_back(interaction_reachability(envelopes, item, refine, objective));
        if (std::all_of(results.begin(), results.end(), [](const ReachVerdict& r) { return r.ruled_out; })) {
            ReachVerdict out = ruled_out(ProofReason::all_interaction_alternatives_excluded);
            out.alternatives = std::move(results);
            return out;
        }
        return not_ruled_out;
    }
    const std::vector<SpaceBox>& states = envelopes.states;
    const auto count = static_cast<std::int64_t>(states.size());
    auto in_states = [&](const std::optional<std::int64_t>& t) { return t && *t >= 0 && *t < count; };
    std::map<std::pair<std::int64_t, Axis>, std::array<Num, 2>> tightened;
    for (const ConstraintRow& row : interaction.rows) {
        const std::optional<std::int64_t> t_value = row.t1 ? row.t1 : row.offset;
        if ((row.mode != ConstraintMode::x && row.mode != ConstraintMode::z) || !in_states(t_value)) continue;
        const Axis axis = row.mode == ConstraintMode::x ? Axis::x : Axis::z;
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
            if (row.op == RowOperation::minus) {
                std::tie(lo, hi) = std::make_pair(sub(lo, b), sub(hi, a));
            } else {
                std::tie(lo, hi) = std::make_pair(add(lo, a), add(hi, b));
            }
        }
        const Num& rhs = row.rhs;
        const Comparison cmp = row.cmp;
        const bool lower = cmp == Comparison::greater_equal || cmp == Comparison::equal,
                   upper = cmp == Comparison::less_equal || cmp == Comparison::equal;
        if ((lower && hi.value < rhs.value - 1e-7) || (upper && lo.value > rhs.value + 1e-7)) {
            ReachVerdict out = ruled_out(ProofReason::interaction_row_unreachable);
            out.tick = t;
            out.phase = MovementPhase::state;
            out.axis = axis;
            out.reachable = std::array<Num, 2>{lo, hi};
            out.required = RowRequirement{cmp, rhs};
            return out;
        }
        if (!row.t2)
            tightened[{t, axis}] = {lower ? num_max(lo, flt(rhs.value - 1e-7)) : lo,
                                    upper ? num_min(hi, flt(rhs.value + 1e-7)) : hi};
    }
    const std::optional<std::array<Num, 2>>& origin = envelopes.origin.value;
    for (const InteractionRegion& region : interaction.regions) {
        const MovementPhase phase = region.phase;
        const std::int64_t t = region.tick;
        const auto size = static_cast<std::int64_t>(phase == MovementPhase::state ? states.size() : envelopes.phases.size());
        if (t < 0 || t >= size) continue;
        const SpaceBox& domain = phase == MovementPhase::state ? states[t] : phase_of(envelopes.phases[t], phase);
        const Box& box = region.bounds;
        if (origin) {
            const Num& radius = envelopes.radii.at(phase == MovementPhase::state || phase == MovementPhase::y ? t : t + 1);
            double gaps[2];
            for (int k = 0; k < 2; ++k) {
                const int i = k * 2;
                const Num c = (*origin)[k];
                gaps[k] = num_max(num_max(sub(box[i], c), flt(0.)), sub(c, box[i + 3])).value;
            }
            const double gap = std::hypot(gaps[0], gaps[1]);
            if (gap > radius.value + 1e-7) {
                ReachVerdict out = ruled_out(ProofReason::interaction_distance_unreachable);
                out.tick = t;
                out.phase = phase;
                out.gap = flt(gap);
                out.travel_upper_bound = radius;
                return out;
            }
        }
        const bool inside = region.interior;
        for (int i = 0; i < 3; ++i) {
            const Axis axis = i == 0 ? Axis::x : i == 1 ? Axis::y : Axis::z;
            const Interval& range = axis_of(domain, axis);
            const double lo = range[0].value, hi = range[1].value;
            const double low = box[i].value, high = box[i + 3].value;
            const bool excluded = inside ? (hi <= low || lo >= high) : (hi < low - 1e-7 || lo > high + 1e-7);
            if (excluded) {
                ReachVerdict out = ruled_out(ProofReason::interaction_region_unreachable);
                out.tick = t;
                out.phase = phase;
                out.axis = axis;
                out.reachable = range;
                out.required = std::array<Num, 2>{box[i], box[i + 3]};
                return out;
            }
        }
    }
    if (refine && envelopes.model) {
        const std::optional<DiskScreen> checked =
            disk_screen(*envelopes.model, interaction.rows, objective, DiskLimits{});
        if (checked && checked->proof) {
            ReachVerdict out = ruled_out(checked->proof->reason);
            out.relaxation = checked->proof->relaxation;
            out.status = checked->proof->status;
            return out;
        }
    }
    return not_ruled_out;
}

ReachVerdict contradiction_verdict(const ReachContradiction& contradiction) {
    ReachVerdict out;
    out.ruled_out = true;
    out.reason = contradiction.reason;
    out.state = contradiction.state;
    out.previous_state = contradiction.previous_state;
    if (contradiction.axis) out.axis = *contradiction.axis;
    out.gap = contradiction.gap;
    out.travel_upper_bound = contradiction.travel_upper_bound;
    return out;
}

std::vector<ReachVerdict> interaction_reachability_many(const Envelopes& envelopes,
                                                        const std::vector<Interaction>& interactions) {
    std::vector<ReachVerdict> out;
    for (const Interaction& query : interactions) out.push_back(interaction_reachability(envelopes, query));
    return out;
}

}  // namespace pkc
