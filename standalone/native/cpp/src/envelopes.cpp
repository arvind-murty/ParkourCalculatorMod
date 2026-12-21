// Reachable interval envelopes. max/min keep the first operand on ties.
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

double clamp(double value) { return std::max(-kCap, std::min(kCap, value)); }  // the vertical clamp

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

constexpr double kMovementPadding = 1e-8;  // how far a tick's movement range is widened
constexpr double kTravelTolerance = 1e-7;  // how far a gap may exceed the travel bound between two states

// The interval each single-state X or Z row bounds, by (state + offset, axis 0 X or 1 Z), widened by kRowWidening.
std::map<std::pair<std::int64_t, int>, Interval> row_bounds(const std::vector<ConstraintRow>& rows,
                                                           std::int64_t offset) {
    std::map<std::pair<std::int64_t, int>, Interval> bounds;
    for (const ConstraintRow& row : rows) {
        const ConstraintMode mode = row.mode;
        if ((mode != ConstraintMode::x && mode != ConstraintMode::z) || row.t2) continue;
        auto& range = bounds.try_emplace({row.t1.value() + offset, mode == ConstraintMode::x ? 0 : 1},
                                         Interval{-kInf, kInf})
                          .first->second;
        const Comparison cmp = row.cmp;
        double rhs = row.rhs;
        if (cmp == Comparison::greater_equal || cmp == Comparison::equal)
            range[0] = std::max(range[0], rhs - kRowWidening);
        if (cmp == Comparison::less_equal || cmp == Comparison::equal)
            range[1] = std::min(range[1], rhs + kRowWidening);
    }
    return bounds;
}

// A tick's movement range on one axis from its start velocity bounds and push, unpadded; clamped on a ladder tick.
Interval tick_movement(double v_lo, double v_hi, double magnitude, bool ladder) {
    double movement_lo = std::min(v_lo, 0.) - magnitude;
    double movement_hi = std::max(v_hi, 0.) + magnitude;
    if (ladder) {
        movement_lo = clamp(movement_lo);
        movement_hi = clamp(movement_hi);
    }
    return {movement_lo, movement_hi};
}

}  // namespace

// The cumulative travel radius after each tick (0 first) from `speed`, each tick's move padded by `margin`.
std::vector<double> travel_radii(double speed, const std::vector<double>& magnitudes,
                                 const std::vector<double>& frictions, double margin) {
    std::vector<double> radii = {0.};
    for (std::size_t t = 0; t < std::min(magnitudes.size(), frictions.size()); ++t) {
        double move = speed + magnitudes[t] + margin;
        radii.push_back(radii.back() + move);
        speed = frictions[t] * move;
    }
    return radii;
}

Envelopes reachable_envelopes(const Model& model, const std::optional<std::vector<double>>& y,
                              std::optional<std::int64_t> parent_ticks) {
    const std::map<std::pair<std::int64_t, int>, Interval> bounds = row_bounds(model.walls, 0);
    std::array<double, 2> p_lo = model.position, p_hi = p_lo;
    std::array<double, 2> v_lo = model.velocity, v_hi = v_lo;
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
    const std::vector<double> &magnitudes = model.magnitude, &frictions = model.friction;
    std::vector<StateBox> states;
    std::vector<std::array<std::array<double, 2>, 2>> velocities;  // [v_lo, v_hi]
    std::vector<std::array<Interval, 2>> movements;
    std::optional<ReachContradiction> contradiction;
    for (std::int64_t tick = 0; tick <= ticks; ++tick) {
        for (int axis = 0; axis < 2; ++axis) {
            auto found = bounds.find({tick, axis});
            Interval range = found == bounds.end() ? Interval{-kInf, kInf} : found->second;
            p_lo[axis] = std::max(p_lo[axis], range[0]);
            p_hi[axis] = std::min(p_hi[axis], range[1]);
            if (p_lo[axis] > p_hi[axis] + 1e-9 * (1 + std::fabs(p_lo[axis]) + std::fabs(p_hi[axis])))
                contradiction = reason(tick, axis, ProofReason::interval_reach_contradiction);
        }
        Interval height = {-kInf, kInf};
        if (y) height = {y->at(tick), y->at(tick)};
        states.push_back({Interval{p_lo[0], p_hi[0]}, Interval{p_lo[1], p_hi[1]}, height});
        velocities.push_back({v_lo, v_hi});
        if (contradiction || tick == ticks) break;
        double magnitude = magnitudes.at(tick), friction = frictions.at(tick);
        std::array<Interval, 2> move{};
        for (int axis = 0; axis < 2; ++axis) {
            const auto [movement_lo, movement_hi] = tick_movement(v_lo[axis], v_hi[axis], magnitude, ladder.at(tick));
            move[axis] = {movement_lo - kMovementPadding, movement_hi + kMovementPadding};
            auto contact = contacts.find({tick + 1, axis});
            if (contact != contacts.end()) {
                double plane = contact->second->plane;
                double direction = contact->second->direction;
                double lo = p_lo[axis], hi = p_hi[axis];
                if ((direction > 0 && (lo > plane + 1e-7 || hi + movement_hi < plane - 1e-7)) ||
                    (direction < 0 && (hi < plane - 1e-7 || lo + movement_lo > plane + 1e-7)))
                    contradiction = reason(tick + 1, axis, ProofReason::contact_reach_contradiction);
                p_lo[axis] = p_hi[axis] = plane;
                v_lo[axis] = v_hi[axis] = 0.;
                continue;
            }
            double padding = 1e-12 * (1 + std::fabs(p_lo[axis]) + std::fabs(p_hi[axis]) +
                                       std::fabs(movement_lo) + std::fabs(movement_hi));
            p_lo[axis] = p_lo[axis] + (movement_lo - padding);
            p_hi[axis] = p_hi[axis] + (movement_hi + padding);
            v_lo[axis] = movement_lo * friction - padding;
            v_hi[axis] = movement_hi * friction + padding;
        }
        movements.push_back(move);
    }
    const std::size_t count = states.size();
    if (!contradiction) {
        for (int pass = 0; pass < 2; ++pass) {
            for (std::size_t t = count - 1; t-- > 0;)
                for (int i = 0; i < 2; ++i) {
                    const auto& [lo, hi] = movements[t][i];
                    states[t][i][0] = std::max(states[t][i][0], states[t + 1][i][0] - hi);
                    states[t][i][1] = std::min(states[t][i][1], states[t + 1][i][1] - lo);
                }
            for (std::size_t t = 0; t + 1 < count; ++t)
                for (int i = 0; i < 2; ++i) {
                    const auto& [lo, hi] = movements[t][i];
                    states[t + 1][i][0] = std::max(states[t + 1][i][0], states[t][i][0] + lo);
                    states[t + 1][i][1] = std::min(states[t + 1][i][1], states[t][i][1] + hi);
                }
            for (std::size_t t = 0; t < count; ++t)
                for (int i = 0; i < 2; ++i)
                    if (states[t][i][0] > states[t][i][1] + kIntervalTolerance)
                        contradiction =
                            reason(static_cast<std::int64_t>(t), i, ProofReason::interval_reach_contradiction);
        }
    }
    // phases[t] = {Y, X, Z} boxes, each {X, Z, Y} intervals.
    std::vector<std::array<StateBox, 3>> phases;
    for (std::size_t t = 0; t + 1 < count; ++t) {
        const StateBox &a = states[t], &b = states[t + 1];
        auto sweep = [&](int axis) {
            return Interval{std::min(a[axis][0], b[axis][0]), std::max(a[axis][1], b[axis][1])};
        };
        phases.push_back({StateBox{a[0], a[1], sweep(2)}, StateBox{sweep(0), a[1], b[2]}, StateBox{b[0], sweep(1), b[2]}});
    }
    // A stepping tick performs as its case says, like a landing: the Y phase moves to the height where the move stops (a
    // blip's lower face, a grind's underside, a corner jump cancel's attempted jump) and the X and Z phases run there.
    // The stepping code then sets the end height, which the next state holds.
    if (model.vertical && y) {
        const VerticalSetup& setup = *model.vertical;
        for (const VerticalContact& contact : setup.contacts) {
            const std::int64_t tick = contact.state - 1;
            if (!contact.movement_case || tick < 0 || tick >= static_cast<std::int64_t>(phases.size())) continue;
            const MovementCase kind = *contact.movement_case;
            const double start = states[tick][2][0];
            double stop = states[tick + 1][2][0];  // a normal step or slab boost stops on the top it ends on
            if (kind == MovementCase::blip || kind == MovementCase::blip_up || kind == MovementCase::corner_blip ||
                kind == MovementCase::corner_blip_up) {
                stop = contact.lower_height.value_or(start);  // as the vertical check reads it
            } else if (kind == MovementCase::grind) {
                if (!contact.clearance) fail("A grind contact has no clearance");
                stop = start + *contact.clearance;
            } else if (kind == MovementCase::corner_jump_cancel) {
                const std::optional<double>& jump = setup.jump_velocity.at(static_cast<std::size_t>(tick));
                if (!jump) fail("A corner jump cancel contact is not on a jump tick");
                stop = start + *jump;
            }
            phases[tick][0][2] = {std::min(start, stop), std::max(start, stop)};
            phases[tick][1][2] = phases[tick][2][2] = {stop, stop};
        }
    }
    double speed;
    if (model.initial_intervals) {
        const std::array<double, 2> &lo = (*model.initial_intervals)[2], &hi = (*model.initial_intervals)[3];
        auto widest = [&](int k) { return std::max(std::fabs(lo[k]), std::fabs(hi[k])); };
        speed = std::hypot(widest(0), widest(1));
    } else {
        speed = std::hypot(model.velocity[0], model.velocity[1]);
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
                    gaps[axis] = std::max({0., states[j][axis][0] - states[i][axis][1],
                                           states[i][axis][0] - states[j][axis][1]});
                double gap = std::hypot(gaps[0], gaps[1]);
                if (gap > radii[j] - radii[i] + kTravelTolerance) {
                    contradiction = ReachContradiction{j, std::nullopt, i, ProofReason::norm_reach_contradiction,
                                                       gap, radii[j] - radii[i]};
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
    for (double radius : radii) out.radii.push_back(radius);
    if (!model.initial_intervals) out.origin = model.position;
    return out;
}

std::optional<ReachContradiction> held_contradiction(const Envelopes& envelopes, std::int64_t cut,
                                                     const std::vector<ConstraintRow>& rows) {
    const std::map<std::pair<std::int64_t, int>, Interval> bounds = row_bounds(rows, cut);
    std::vector<std::int64_t> held;  // the constrained states, ascending
    for (const auto& [key, range] : bounds)
        if (held.empty() || held.back() != key.first) held.push_back(key.first);
    if (held.size() < 2 || envelopes.contradiction || !envelopes.model || held.front() < cut ||
        held.back() >= static_cast<std::int64_t>(envelopes.states.size()))
        return std::nullopt;
    const std::size_t n = held.size();
    std::vector<std::array<Interval, 2>> box(n);  // each held state's region within its reach, X then Z
    for (std::size_t k = 0; k < n; ++k) {
        const SpaceBox& reach = envelopes.states[static_cast<std::size_t>(held[k])];
        for (int i = 0; i < 2; ++i) {
            Interval range = i == 0 ? reach.x : reach.z;
            auto found = bounds.find({held[k], i});
            if (found != bounds.end())
                range = {std::max(range[0], found->second[0]), std::min(range[1], found->second[1])};
            box[k][i] = range;
        }
    }
    // The envelopes' forward and backward passes over the held states alone: the movement between two is the sum of the
    // ticks' between, and the approach's unconstrained states between clip nothing.
    const Model& model = *envelopes.model;
    std::vector<std::array<Interval, 2>> moves(n);  // from held state k - 1 to k
    for (std::size_t k = 1; k < n; ++k)
        for (int i = 0; i < 2; ++i) {
            Interval sum{0., 0.};
            for (std::int64_t t = held[k - 1]; t < held[k]; ++t) {
                const auto at = static_cast<std::size_t>(t);
                const auto& velocity = envelopes.velocities.at(at);
                const Interval m = tick_movement(velocity[0][i], velocity[1][i], model.magnitude.at(at),
                                                 model.ladder_ticks && model.ladder_ticks->at(at));
                sum[0] += m[0] - kMovementPadding;
                sum[1] += m[1] + kMovementPadding;
            }
            moves[k][i] = sum;
        }
    // On a chain the forward pass alone finds an empty state, the first one, as the envelopes' own forward pass does;
    // the backward pass then only narrows the boxes the travel bound reads.
    for (std::size_t k = 0; k < n; ++k)
        for (int i = 0; i < 2; ++i) {
            if (k > 0) {
                box[k][i][0] = std::max(box[k][i][0], box[k - 1][i][0] + moves[k][i][0]);
                box[k][i][1] = std::min(box[k][i][1], box[k - 1][i][1] + moves[k][i][1]);
            }
            if (box[k][i][0] > box[k][i][1] + kIntervalTolerance)
                return reason(held[k], i, ProofReason::interval_reach_contradiction);
        }
    for (std::size_t k = n - 1; k > 0; --k)
        for (int i = 0; i < 2; ++i) {
            box[k - 1][i][0] = std::max(box[k - 1][i][0], box[k][i][0] - moves[k][i][1]);
            box[k - 1][i][1] = std::min(box[k - 1][i][1], box[k][i][1] - moves[k][i][0]);
        }
    for (std::size_t j = 1; j < n; ++j)
        for (std::size_t i = 0; i < j; ++i) {
            double gaps[2];
            for (int axis = 0; axis < 2; ++axis)
                gaps[axis] = std::max({0., box[j][axis][0] - box[i][axis][1], box[i][axis][0] - box[j][axis][1]});
            const double gap = std::hypot(gaps[0], gaps[1]);
            const double travel = envelopes.radii.at(static_cast<std::size_t>(held[j])) -
                                  envelopes.radii.at(static_cast<std::size_t>(held[i]));
            if (gap > travel + kTravelTolerance)
                return ReachContradiction{held[j], std::nullopt, held[i], ProofReason::norm_reach_contradiction, gap,
                                          travel};
        }
    return std::nullopt;
}

ReachVerdict interaction_reachability(const Envelopes& envelopes, const Interaction& interaction) {
    const auto ruled_out = [](ProofReason reason) {
        ReachVerdict out;
        out.ruled_out = true;
        out.reason = reason;
        return out;
    };
    ReachVerdict not_ruled_out;
    not_ruled_out.reason = ProofReason::not_ruled_out;
    if (envelopes.contradiction) return contradiction_verdict(*envelopes.contradiction);
    if (!interaction.alternatives.empty()) {
        std::vector<ReachVerdict> results;
        for (const Interaction& item : interaction.alternatives)
            results.push_back(interaction_reachability(envelopes, item));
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
    std::map<std::pair<std::int64_t, Axis>, std::array<double, 2>> tightened;
    for (const ConstraintRow& row : interaction.rows) {
        const std::optional<std::int64_t> t_value = row.t1 ? row.t1 : row.offset;
        if ((row.mode != ConstraintMode::x && row.mode != ConstraintMode::z) || !in_states(t_value)) continue;
        const Axis axis = row.mode == ConstraintMode::x ? Axis::x : Axis::z;
        const std::int64_t t = *t_value;
        auto found = tightened.find({t, axis});
        std::array<double, 2> range{};
        if (found != tightened.end()) {
            range = found->second;
        } else {
            range = axis_of(states[t], axis);
        }
        double lo = range[0], hi = range[1];
        if (row.t2) {
            if (!in_states(row.t2)) continue;
            const auto& [a, b] = axis_of(states[*row.t2], axis);
            if (row.op == RowOperation::minus) {
                std::tie(lo, hi) = std::make_pair(lo - b, hi - a);
            } else {
                std::tie(lo, hi) = std::make_pair(lo + a, hi + b);
            }
        }
        double rhs = row.rhs;
        const Comparison cmp = row.cmp;
        const bool lower = cmp == Comparison::greater_equal || cmp == Comparison::equal,
                   upper = cmp == Comparison::less_equal || cmp == Comparison::equal;
        if ((lower && hi < rhs - kRowWidening) || (upper && lo > rhs + kRowWidening)) {
            ReachVerdict out = ruled_out(ProofReason::interaction_row_unreachable);
            out.tick = t;
            out.phase = MovementPhase::state;
            out.axis = axis;
            out.reachable = std::array<double, 2>{lo, hi};
            out.required = RowRequirement{cmp, rhs};
            return out;
        }
        if (!row.t2)
            tightened[{t, axis}] = {lower ? std::max(lo, rhs - kRowWidening) : lo,
                                    upper ? std::min(hi, rhs + kRowWidening) : hi};
    }
    const std::optional<std::array<double, 2>>& origin = envelopes.origin;
    for (const InteractionRegion& region : interaction.regions) {
        const MovementPhase phase = region.phase;
        const std::int64_t t = region.tick;
        const auto size = static_cast<std::int64_t>(phase == MovementPhase::state ? states.size() : envelopes.phases.size());
        if (t < 0 || t >= size) continue;
        const SpaceBox& domain = phase == MovementPhase::state ? states[t] : phase_of(envelopes.phases[t], phase);
        const Box& box = region.bounds;
        if (origin) {
            double radius = envelopes.radii.at(phase == MovementPhase::state || phase == MovementPhase::y ? t : t + 1);
            double gaps[2];
            for (int k = 0; k < 2; ++k) {
                const int i = k * 2;
                const double c = (*origin)[k];
                gaps[k] = std::max(std::max(box[i] - c, 0.), c - box[i + 3]);
            }
            const double gap = std::hypot(gaps[0], gaps[1]);
            if (gap > radius + 1e-7) {
                ReachVerdict out = ruled_out(ProofReason::interaction_distance_unreachable);
                out.tick = t;
                out.phase = phase;
                out.gap = gap;
                out.travel_upper_bound = radius;
                return out;
            }
        }
        const bool inside = region.interior;
        for (int i = 0; i < 3; ++i) {
            const Axis axis = i == 0 ? Axis::x : i == 1 ? Axis::y : Axis::z;
            const Interval& range = axis_of(domain, axis);
            const double lo = range[0], hi = range[1];
            const double low = box[i], high = box[i + 3];
            const bool excluded = inside ? (hi <= low || lo >= high) : (hi < low - 1e-7 || lo > high + 1e-7);
            if (excluded) {
                ReachVerdict out = ruled_out(ProofReason::interaction_region_unreachable);
                out.tick = t;
                out.phase = phase;
                out.axis = axis;
                out.reachable = range;
                out.required = std::array<double, 2>{box[i], box[i + 3]};
                return out;
            }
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
