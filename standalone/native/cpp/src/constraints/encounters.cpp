// Lazy phase covers for one obstacle-cluster encounter in a selected landing segment.
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "pkc/canonical.hpp"
#include "pkc/constraints/avoidance.hpp"
#include "pkc/envelopes.hpp"
#include "../value_ops.hpp"
#include "variant_state.hpp"

namespace pkc {

namespace {

constexpr const char* kPhases[3] = {"Y", "X", "Z"};
constexpr double kInf = std::numeric_limits<double>::infinity();

double d(const Value& v) {
    double out = 0.;
    if (!numeric(v, out)) fail("expected a number");
    return out;
}

Num any_num(const Value& v) {  // a number of either kind, infinities included
    if (auto* integer = std::get_if<std::int64_t>(&v.data)) return {static_cast<double>(*integer), true};
    return {d(v), false};
}

std::int64_t i64(const Value& v) {
    auto* held = std::get_if<std::int64_t>(&v.data);
    if (!held) fail("expected an integer");
    return *held;
}

using Region = std::array<double, 4>;

Region region(const EncounterSide& side) {
    Region out;
    for (int i = 0; i < 4; ++i) out[i] = side.region[i].value ? side.region[i].value->value : (i < 2 ? -kInf : kInf);
    return out;
}

bool nested(const Region& a, const Region& b) {
    auto contains = [](const Region& outer, const Region& inner) {
        return outer[0] <= inner[0] && outer[1] <= inner[1] && inner[2] <= outer[2] && inner[3] <= outer[3];
    };
    return contains(a, b) || contains(b, a);
}

bool intersects(const Region& a, const Region& b) {
    for (int i : {0, 1})
        if (!(std::max(a[i], b[i]) <= std::min(a[i + 2], b[i + 2]))) return false;
    return true;
}

const EncounterSide& side_at(const VariantItem& item, std::int64_t i) { return item.sides->at(i); }

// Sides of different active sets describe one place when their regions nest.
bool same(const VariantItem& item, std::int64_t a, std::int64_t b) {
    if (a == b) return true;
    const EncounterSide &first = side_at(item, a), &second = side_at(item, b);
    return first.axis != "Y" && second.axis != "Y" && nested(region(first), region(second));
}

// The axis bounds [lo, hi] of an envelope state or phase box.
std::pair<double, double> range_of(const SpaceBox& bounds, const std::string& axis) {
    const Interval& r = axis == "X" ? bounds.x : axis == "Y" ? bounds.y : bounds.z;
    return {r[0].value, r[1].value};
}

bool satisfied(const EncounterSide& side, const SpaceBox& bounds) {
    for (const SideBound& bound : side.bounds) {
        const auto [lo, hi] = range_of(bounds, bound.axis);
        const double plane = bound.plane.value;
        if (!(bound.direction > 0 ? lo >= plane : hi <= plane)) return false;
    }
    return true;
}

bool reaches(const EncounterSide& side, const SpaceBox& bounds) {
    for (const SideBound& bound : side.bounds) {
        const auto [lo, hi] = range_of(bounds, bound.axis);
        const double plane = bound.plane.value;
        if (!(bound.direction > 0 ? hi >= plane : lo <= plane)) return false;
    }
    return true;
}

// A cluster side as the variant state keeps it.
EncounterSide encounter_side(const ClusterSide& side) {
    EncounterSide out;
    std::set<std::string> axes;
    std::set<std::int64_t> all;
    for (const SideBound& b : side.bounds) {
        out.key.emplace_back(b.axis, b.direction, b.plane);
        axes.insert(b.axis);
        all.insert(b.owners.begin(), b.owners.end());
    }
    out.bounds = side.bounds;
    out.owners.assign(all.begin(), all.end());
    for (int i = 0; i < 4; ++i)
        if (!std::isinf(side.region[i].value)) out.region[i] = Nullable<Num>{side.region[i]};
    out.axis = axes.size() == 1 ? *axes.begin() : "XZ";
    if (side.bounds.size() == 1) {
        out.direction = side.bounds[0].direction;
        out.plane = Nullable<Num>{side.bounds[0].plane};
    }
    return out;
}

struct Cluster {
    std::vector<std::int64_t> members;
    std::vector<NumBox> boxes;
};

Cluster cluster_of(const SceneGeometry& geometry, std::int64_t id, const std::vector<std::int64_t>& basis) {
    for (auto& members : geometry.cluster_groups(basis)) {
        if (members.front() != id) continue;
        Cluster cluster{members, {}};
        for (auto m : members) cluster.boxes.push_back(geometry.boxes().at(m));
        return cluster;
    }
    fail("Unknown cluster " + std::to_string(id));
}

std::vector<std::int64_t> active(const Cluster& cluster, double y_lo, double y_hi) {
    std::vector<std::int64_t> out;
    for (std::size_t k = 0; k < cluster.boxes.size(); ++k)
        if (cluster.boxes[k][1].value < y_hi && y_lo < cluster.boxes[k][4].value) out.push_back(k);
    return out;
}

EncounterSide vertical_side(const Cluster& cluster, double y_lo) {
    std::optional<Num> below;
    for (const auto& b : cluster.boxes)
        if (b[4].value <= y_lo) below = below ? num_max(*below, b[4]) : b[4];
    std::int64_t direction = 1;
    Num plane;
    if (below) {
        plane = *below;
    } else {
        direction = -1;
        plane = cluster.boxes.front()[1];
        for (const auto& b : cluster.boxes) plane = num_min(plane, b[1]);
    }
    EncounterSide out;
    out.key = {{"Y", direction, plane}};
    out.axis = "Y";
    out.direction = direction;
    out.plane = Nullable<Num>{plane};
    return out;
}

// The finite contact region precedes that input's horizontal movement: entry/exit geometry, never a new position
// pin at tick+1 (post-contact travel envelopes can extend beyond the support's footprint).
SpaceBox support_region(const Object& profile, const Envelopes& envelopes, std::int64_t tick) {
    if (const Value* events = get(profile, "contactEvents")) {
        for (const auto& e_value : items(*events)) {
            const Object& e = fields(e_value);
            if (!json_equal(get_or_null(e, "axis"), text("Y")) || !json_equal(get_or_null(e, "direction"), integer_value(-1)) ||
                i64(at(e, "offset")) + 1 != tick || !get(e, "regions"))
                continue;
            const Array& regions = items(at(e, "regions"));
            Num x0 = any_num(items(regions[0])[0]), z0 = any_num(items(regions[0])[1]);
            Num x1 = any_num(items(regions[0])[2]), z1 = any_num(items(regions[0])[3]);
            for (const auto& r : regions) {
                const Array& rect = items(r);
                x0 = num_min(x0, any_num(rect[0]));
                z0 = num_min(z0, any_num(rect[1]));
                x1 = num_max(x1, any_num(rect[2]));
                z1 = num_max(z1, any_num(rect[3]));
            }
            const Array& boxes = items(at(e, "boxes"));
            Num top = any_num(items(boxes.at(0))[4]);
            for (const auto& b : boxes) top = num_max(top, any_num(items(b)[4]));
            return {{x0, x1}, {top, top}, {z0, z1}};
        }
    }
    return envelopes.states.at(tick);
}

bool ruled_out(const Value& proof) { return is_truthy(at(fields(proof), "ruledOut")); }

Value describe(const VariantItem& item, const std::vector<std::array<std::int64_t, 3>>& spans);

// One encounter follows a simple side walk, with its entry allowed as exit.
std::optional<std::vector<std::int64_t>> continuation(const VariantItem& item,
                                                      const std::vector<std::int64_t>& history, std::int64_t face) {
    if (history.empty()) return std::vector<std::int64_t>{face};
    if (same(item, history.back(), face)) {
        auto out = history;
        out.back() = face;
        return out;
    }
    if (history.size() > 1 && same(item, history.back(), history.front())) return std::nullopt;
    if (std::any_of(history.begin(), history.end(), [&](std::int64_t f) { return same(item, f, face); })) {
        if (!same(item, face, history.front())) return std::nullopt;
    }
    auto out = history;
    out.push_back(face);
    return out;
}

}  // namespace

std::vector<std::pair<std::int64_t, std::int64_t>> landing_segments(const Object& profile, std::int64_t through) {
    // A query ending at an airborne head hit does not create a landing boundary.
    std::set<std::int64_t> cuts{0, through};
    if (const Value* events = get(profile, "contactEvents")) {
        for (const auto& e_value : items(*events)) {
            const Object& e = fields(e_value);
            const Value& role = get_or_null(e, "role");
            if (!json_equal(get_or_null(e, "axis"), text("Y")) || !json_equal(get_or_null(e, "direction"), integer_value(-1)) ||
                !(json_equal(role, text("landing")) || json_equal(role, text("step"))))
                continue;
            const std::int64_t cut = i64(at(e, "offset")) + 1;
            if (0 < cut && cut < through) cuts.insert(cut);
        }
    }
    if (const Value* ground_value = get(profile, "grounded")) {
        const Array& ground = items(*ground_value);
        const auto end = std::min<std::int64_t>(through, static_cast<std::int64_t>(ground.size()));
        for (std::int64_t t = 1; t < end; ++t)
            if (is_truthy(ground[t]) && !is_truthy(ground[t - 1])) cuts.insert(t);
    }
    std::vector<std::int64_t> sorted(cuts.begin(), cuts.end());
    std::vector<std::pair<std::int64_t, std::int64_t>> out;
    for (std::size_t i = 0; i + 1 < sorted.size(); ++i) out.emplace_back(sorted[i], sorted[i + 1]);
    return out;
}

std::int64_t settled_through(const Object& profile, std::int64_t through) {
    // `through` when the prefix ends grounded, else the start of its last (airborne) segment.
    if (const Value* ground = get(profile, "grounded"))
        if (through < static_cast<std::int64_t>(items(*ground).size()) && is_truthy(items(*ground)[through])) return through;
    const auto segments = landing_segments(profile, through);
    return segments.empty() ? 0 : segments.back().first;
}

std::vector<ConstraintRow> canonical_rows(const std::vector<ConstraintRow>& rows) {
    using Key = std::tuple<std::int64_t, std::int64_t, std::string, std::string>;
    std::vector<std::pair<Key, ConstraintRow>> bounds;
    for (const ConstraintRow& row : rows) {
        const std::int64_t t = row.t1 ? *row.t1 : row.offset.value();
        const Key key{row.leg.value_or(0), t, row.mode, row.cmp};
        auto found = std::find_if(bounds.begin(), bounds.end(), [&](const auto& b) { return b.first == key; });
        const double rhs = row.rhs.value;
        if (found == bounds.end() ||
            (row.cmp == "GE" ? rhs > found->second.rhs.value : rhs < found->second.rhs.value)) {
            ConstraintRow entry = row;
            entry.leg = std::get<0>(key);
            entry.offset = entry.t1 = t;
            if (found == bounds.end())
                bounds.emplace_back(key, std::move(entry));
            else
                found->second = std::move(entry);
        }
    }
    std::stable_sort(bounds.begin(), bounds.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    std::vector<ConstraintRow> out;
    out.reserve(bounds.size());
    for (auto& [_, row] : bounds) out.push_back(std::move(row));
    return out;
}

bool rows_entailed(const Envelopes& envelopes, const std::vector<ConstraintRow>& selected,
                   const std::vector<ConstraintRow>& required) {
    const std::vector<SpaceBox>& states = envelopes.states;
    std::vector<std::pair<std::pair<std::int64_t, std::string>, std::pair<double, double>>> bounds;
    auto lookup = [&](std::int64_t t, const std::string& axis) -> std::pair<double, double>& {
        for (auto& [key, value] : bounds)
            if (key.first == t && key.second == axis) return value;
        bounds.push_back({{t, axis}, range_of(states.at(t), axis)});
        return bounds.back().second;
    };
    auto tick = [](const ConstraintRow& row) { return row.t1 ? *row.t1 : row.offset.value(); };
    for (const ConstraintRow& row : selected) {
        auto& [lo, hi] = lookup(tick(row), row.mode);
        if (row.cmp == "GE") lo = std::max(lo, row.rhs.value);
        if (row.cmp == "LE") hi = std::min(hi, row.rhs.value);
    }
    for (const ConstraintRow& row : required) {
        const auto [lo, hi] = lookup(tick(row), row.mode);
        const double rhs = row.rhs.value;
        if ((row.cmp == "GE" && lo < rhs) || (row.cmp == "LE" && hi > rhs)) return false;
    }
    return true;
}

VariantItem prepare_encounter(ConstraintVariants& owner, const VariantItem& item, const Envelopes& envelopes) {
    // Prepared atomically: a raised check leaves the unprocessed item resumable.
    if (item.phases) return item;
    const SceneGeometry& geometry = owner.geometry();
    const Cluster cluster = cluster_of(geometry, *item.cluster_id, *item.basis);
    const Object& profile = owner.profile();
    std::vector<EncounterSide> sides;
    std::vector<EncounterPhase> phases;
    std::vector<std::array<std::int64_t, 2>> vertical_clear, excluded_faces;
    std::vector<std::tuple<std::int64_t, std::vector<std::int64_t>>> covered;
    std::vector<std::int64_t> uncertain_at;

    auto same_key = [](const EncounterSide& a, const EncounterSide& b) {
        if (a.key.size() != b.key.size()) return false;
        for (std::size_t k = 0; k < a.key.size(); ++k)
            if (std::get<0>(a.key[k]) != std::get<0>(b.key[k]) || std::get<1>(a.key[k]) != std::get<1>(b.key[k]) ||
                std::get<2>(a.key[k]).value != std::get<2>(b.key[k]).value)
                return false;
        return true;
    };
    auto merged = [](const std::vector<std::int64_t>& a, const std::vector<std::int64_t>& b) {
        std::set<std::int64_t> all(a.begin(), a.end());
        all.insert(b.begin(), b.end());
        return std::vector<std::int64_t>(all.begin(), all.end());
    };
    auto index = [&](EncounterSide side) -> std::int64_t {
        for (std::size_t i = 0; i < sides.size(); ++i) {
            if (!same_key(sides[i], side)) continue;
            EncounterSide& known = sides[i];
            known.owners = merged(known.owners, side.owners);
            for (std::size_t b = 0; b < std::min(known.bounds.size(), side.bounds.size()); ++b)
                known.bounds[b].owners = merged(known.bounds[b].owners, side.bounds[b].owners);
            return static_cast<std::int64_t>(i);
        }
        sides.push_back(std::move(side));
        return static_cast<std::int64_t>(sides.size()) - 1;
    };
    auto sides_of = [&](const std::vector<std::int64_t>& subset) {
        std::vector<std::int64_t> out;
        for (const ClusterSide& s : geometry.sides(cluster.members, subset)) out.push_back(index(encounter_side(s)));
        return out;
    };
    auto boundary = [&](std::int64_t tick) {
        const SpaceBox bounds = support_region(profile, envelopes, tick);
        const auto [y_lo, y_hi] = range_of(bounds, "Y");
        const auto members = active(cluster, y_lo, y_hi);
        if (members.empty()) return std::vector<std::int64_t>{index(vertical_side(cluster, y_lo))};
        std::vector<std::int64_t> out;
        for (auto i : sides_of(members))
            if (reaches(sides[i], bounds)) out.push_back(i);
        return out;
    };
    const auto entry = boundary(*item.begin);
    const auto exit = boundary(*item.end);
    std::set<std::int64_t> uncertain;
    if (const Value* cases = get(profile, "caseEvents"))
        for (const auto& e : items(*cases)) {
            const Value* input = get(fields(e), "input");
            uncertain.insert(i64(input ? *input : at(fields(e), "offset")));
        }
    if (envelopes.model && envelopes.model->vertical)
        for (const VerticalContact& c : envelopes.model->vertical->contacts)
            if (c.movement_case && !c.movement_case->empty()) uncertain.insert(c.state - 1);
    std::set<std::int64_t> required_x, required_z;
    const std::vector<PhaseBoxes>& envelope_phases = envelopes.phases;
    for (std::int64_t tick = *item.begin; tick < *item.end; ++tick) {
        for (int p = 0; p < 3; ++p) {
            const std::string phase = kPhases[p];
            owner.check();
            owner.metric("phaseChecks");
            const std::int64_t at_phase = 3 * tick + p;
            const PhaseBoxes& boxes = envelope_phases.at(tick);
            const SpaceBox& bounds = phase == "Y" ? boxes.y : phase == "X" ? boxes.x : boxes.z;
            const auto [y_lo, y_hi] = range_of(bounds, "Y");
            const auto members = active(cluster, y_lo, y_hi);
            if (members.empty()) {
                const std::int64_t vertical = index(vertical_side(cluster, y_lo));
                vertical_clear.push_back({at_phase, vertical});
                covered.emplace_back(at_phase, std::vector<std::int64_t>{vertical});
                owner.metric("excludedPhases");
                continue;
            }
            // Members the envelope rules out at this phase cannot be touched then; the sides are built around the rest.
            std::vector<Interaction> queries;
            for (auto k : members) queries.push_back(phase_alternatives(tick, cluster.boxes[k], {phase}, true));
            const Array checks = interaction_reachability_many(envelopes, queries);
            std::vector<std::int64_t> reachable;
            for (std::size_t n = 0; n < members.size(); ++n)
                if (!ruled_out(checks[n])) reachable.push_back(members[n]);
            if (reachable.empty()) {
                std::vector<std::int64_t> certain;
                for (auto i : sides_of(members))
                    if (satisfied(sides[i], bounds)) certain.push_back(i);
                covered.emplace_back(at_phase, certain);
                owner.metric("excludedPhases");
                continue;
            }
            if (uncertain.count(tick)) {
                // Named cases have extra internal probes that neither realized endpoints nor sweep rows specify:
                // keep the unknown for the named-case scene replay to judge.
                uncertain_at.push_back(at_phase);
                owner.metric("uncertainPhases");
                continue;
            }
            const auto states_x = phase_states(tick, phase, "X"), states_z = phase_states(tick, phase, "Z");
            std::vector<std::pair<std::int64_t, std::vector<ConstraintRow>>> faces;
            for (auto i : sides_of(reachable)) {
                std::vector<ConstraintRow> rows;
                for (const SideBound& bound : sides[i].bounds)
                    for (auto t : bound.axis == "X" ? states_x : states_z) rows.push_back(owner.face_row(bound, t));
                faces.emplace_back(i, std::move(rows));
            }
            std::vector<Interaction> face_queries;
            for (const auto& [_, rows] : faces)
                face_queries.push_back({rows, {}, {}});
            const Array face_checks = interaction_reachability_many(envelopes, face_queries);
            EncounterPhase phase_options{at_phase, {}, {}};
            for (std::size_t n = 0; n < faces.size(); ++n) {
                const auto& [i, rows] = faces[n];
                if (ruled_out(face_checks[n])) {
                    owner.metric("excludedFaces");
                    excluded_faces.push_back({at_phase, i});
                    continue;
                }
                phase_options.options.items.emplace_back(std::to_string(i), rows);
                std::vector<double> terms;
                for (const ConstraintRow& row : rows) {
                    const double sign = row.cmp == "GE" ? 1 : -1;
                    const double gap = sign * (row.rhs.value - owner.coordinate(row.mode, *row.t1, envelopes).value);
                    const double positive = std::max(0., gap);
                    terms.push_back(positive * positive);
                }
                phase_options.costs.items.emplace_back(
                    std::to_string(i), terms.empty() ? whole(0) : flt(std::accumulate(terms.begin(), terms.end(), 0.)));
            }
            required_x.insert(states_x.begin(), states_x.end());
            required_z.insert(states_z.begin(), states_z.end());
            phases.push_back(std::move(phase_options));
        }
    }
    std::vector<std::tuple<std::int64_t, std::string>> possible;
    for (const EncounterPhase& p : phases) possible.emplace_back(p.at / 3, kPhases[p.at % 3]);
    // A ranking lower bound only: it cannot exclude a side or timing.
    std::vector<double> suffix(phases.size() + 1, 0.);
    for (auto i = static_cast<std::int64_t>(phases.size()) - 1; i >= 0; --i) {
        const auto& costs = phases[i].costs.items;
        double least = 0.;
        for (std::size_t c = 0; c < costs.size(); ++c)
            least = c == 0 ? costs[c].second.value : std::min(least, costs[c].second.value);
        suffix[i] = suffix[i + 1] + least;
    }
    VariantItem result = item;
    result.sides = std::move(sides);
    result.phases = std::move(phases);
    result.vertical_clear = std::move(vertical_clear);
    result.covered_phases = std::move(covered);
    result.uncertain = std::move(uncertain_at);
    result.excluded_faces = std::move(excluded_faces);
    result.entry_faces = entry;
    result.exit_faces = exit;
    result.required = RequiredStates{{required_x.begin(), required_x.end()}, {required_z.begin(), required_z.end()}};
    result.possible_phases = std::move(possible);
    result.suffix_cost.emplace();
    for (double c : suffix) result.suffix_cost->push_back(flt(c));
    auto& state = owner.mutable_state();
    const Value cluster_id = integer_value(*item.cluster_id), members = codec::encode(*item.members);
    const Value segment = array({integer_value(*item.begin), integer_value(*item.end)});
    if (!result.uncertain->empty()) {
        const Value record = object({{"clusterId", cluster_id}, {"members", members}, {"segment", segment},
                                     {"phases", codec::encode(*result.uncertain)}});
        if (!contains(state.uncertain_interactions, record)) state.uncertain_interactions.push_back(record);
    }
    state.encounter_log.push_back(object({{"clusterId", cluster_id}, {"members", members},
                                          {"names", codec::encode(*item.names)}, {"owner", text(*item.owner)},
                                          {"segment", segment}, {"sides", codec::encode(*result.sides)},
                                          {"possiblePhases", codec::encode(*result.possible_phases)},
                                          {"coveredPhases", codec::encode(*result.covered_phases)},
                                          {"excludedFaces", codec::encode(*result.excluded_faces)},
                                          {"verticalClear", codec::encode(*result.vertical_clear)},
                                          {"uncertain", codec::encode(*result.uncertain)}}));
    owner.metric("preparedEncounters");
    return result;
}

Value to_value(const EncounterSide& side) { return codec::encode(side); }
Value to_value(const VariantItem& item) { return codec::encode(item); }

namespace {

Value describe(const VariantItem& item, const std::vector<std::array<std::int64_t, 3>>& spans) {
    // Exact phase spans are diagnostic truth; integer gates remain convenient labels for consumers that display a
    // tick. Generated rows are never rebuilt from these labels.
    std::vector<std::pair<std::int64_t, std::int64_t>> timeline;
    for (const auto& [a, b, f] : spans)
        for (const EncounterPhase& p : *item.phases)
            if (a <= p.at && p.at <= b) timeline.emplace_back(p.at, f);
    const std::vector<std::int64_t>& entry = *item.entry_faces;
    if (!spans.empty() && entry.size() == 1 && !same(item, entry[0], spans[0][2]))
        // Geometric entry is already covered before the first emitted row; its phase is the selected landing.
        timeline.insert(timeline.begin(), {std::max<std::int64_t>(0, 3 * *item.begin - 1), entry[0]});
    const std::int64_t last = spans.empty() ? 0 : spans.back()[1];
    for (const auto& [at_phase, certain] : *item.covered_phases)
        if (!spans.empty() && timeline[0].first < at_phase && at_phase < last && certain.size() == 1)
            timeline.emplace_back(at_phase, certain[0]);
    for (const auto& [a, f] : *item.vertical_clear)
        if (!spans.empty() && timeline[0].first < a && a <= last) timeline.emplace_back(a, f);
    for (const auto& [a, f] : *item.vertical_clear) {
        if (!spans.empty() && a > last) {
            timeline.emplace_back(a, f);
            break;
        }
    }
    std::sort(timeline.begin(), timeline.end());
    std::vector<std::int64_t> chosen, switches;
    for (const auto& [a, face] : timeline) {
        if (chosen.empty() || !same(item, chosen.back(), face)) {
            chosen.push_back(face);
            switches.push_back(a);
        }
    }
    const std::vector<EncounterSide>& sides = *item.sides;
    Array fs, gates, switch_phases, phase_spans, entry_faces, exit_faces;
    for (auto i : chosen) fs.push_back(to_value(sides.at(i)));
    for (std::size_t n = 1; n < switches.size(); ++n) {
        gates.push_back(integer_value(switches[n] / 3));
        switch_phases.push_back(integer_value(switches[n]));
    }
    for (const auto& [a, b, f] : spans)
        phase_spans.push_back(array({integer_value(a), integer_value(b), codec::encode(sides.at(f).key)}));
    for (auto i : entry) entry_faces.push_back(to_value(sides.at(i)));
    for (auto i : *item.exit_faces) exit_faces.push_back(to_value(sides.at(i)));
    const auto count = static_cast<std::int64_t>(fs.size());
    return object({{"leg", integer_value(0)},
                   {"clusterId", integer_value(*item.cluster_id)},
                   {"members", codec::encode(*item.members)},
                   {"blockId", text(*item.owner)},
                   {"segment", array({integer_value(*item.begin), integer_value(*item.end)})},
                   {"faces", array(fs)},
                   {"gates", array(std::move(gates))},
                   {"switchPhases", array(std::move(switch_phases))},
                   {"phaseSpans", array(std::move(phase_spans))},
                   {"entryFaces", array(std::move(entry_faces))},
                   {"exitFaces", array(std::move(exit_faces))},
                   {"kind", text(passage_kind(fs))},
                   {"blockageCounts", blockage_counts(fs)},
                   {"blockageCount", integer_value(std::max<std::int64_t>(0, count - 1))}});
}

Value history_value(const std::vector<std::int64_t>& history) { return codec::encode(history); }

}  // namespace

std::optional<VariantOption> encounter_option(ConstraintVariants& owner, const VariantItem& unprepared,
                                              VariantCursor& cursor, const Envelopes& envelopes) {
    const VariantItem item = prepare_encounter(owner, unprepared, envelopes);
    const std::vector<std::int64_t>& entry = *item.entry_faces;
    std::vector<std::int64_t> history;
    if (entry.size() == 1 && side_at(item, entry[0]).axis != "Y") history = {entry[0]};
    if (!cursor.pending) cursor.pending = std::vector<EncounterWalk>{EncounterWalk{0, {}, history, {}}};
    if (!cursor.seen) cursor.seen.emplace();
    if (!cursor.completed) cursor.completed.emplace();
    std::set<std::string> seen(cursor.seen->begin(), cursor.seen->end());
    const std::vector<EncounterPhase>& phases = *item.phases;
    const std::vector<Num>& suffix = *item.suffix_cost;
    const auto phase_count = static_cast<std::int64_t>(phases.size());
    auto& state = owner.mutable_state();
    auto dropped = [&](const char* reason, const std::vector<ConstraintRow>& rows) {
        const Value segment = array({integer_value(*item.begin), integer_value(*item.end)});
        state.dropped_options.push_back(object({{"clusterId", integer_value(*item.cluster_id)},
                                                {"members", codec::encode(*item.members)},
                                                {"segment", segment},
                                                {"reason", text(reason)}, {"rows", to_value(rows)}}));
    };
    while (!cursor.pending->empty()) {
        owner.check();
        const EncounterWalk node = cursor.pending->back();
        std::int64_t at_index = node.at;
        // Existing rows can already cover later sweeps, including the terminal one: no optional third face for them.
        while (at_index < phase_count) {
            bool covered = false;
            for (const auto& [_, rows] : phases[at_index].options.items)
                if (rows_entailed(envelopes, node.rows, rows)) {
                    covered = true;
                    break;
                }
            if (!covered) break;
            ++at_index;
        }
        if (at_index == phase_count) {
            const std::vector<ConstraintRow> rows = canonical_rows(node.rows);
            const std::string key = owner.effective_key(rows);
            cursor.pending->pop_back();
            owner.metric("optionLeaves");
            if (std::find(cursor.completed->begin(), cursor.completed->end(), key) != cursor.completed->end()) {
                owner.metric("duplicateOptions");
                dropped("duplicate", rows);
                continue;
            }
            // Same remaining capabilities: a completed weaker cover subsumes a stricter description. Never used on
            // unfinished walks.
            bool dominated = false;
            if (cursor.covers)
                for (const auto& weaker : *cursor.covers)
                    if (rows_entailed(envelopes, rows, weaker)) {
                        dominated = true;
                        break;
                    }
            if (dominated) {
                owner.metric("dominatedOptions");
                dropped("dominated", rows);
                continue;
            }
            cursor.completed->push_back(key);
            if (!cursor.covers) cursor.covers.emplace();
            cursor.covers->push_back(rows);
            VariantOption option{rows, {}};
            if (!node.spans.empty()) option.passage = describe(item, node.spans);
            return option;
        }
        struct Child {
            double cost;
            std::string key;
            EncounterWalk walk;
        };
        std::vector<Child> children;
        const std::int64_t phase_at_value = phases[at_index].at;
        for (const auto& [face_string, _] : phases[at_index].options.items) {
            const std::int64_t face = std::stoll(face_string);
            std::vector<std::int64_t> walk_history = node.history;
            const std::int64_t previous_at = node.spans.empty() ? 3 * *item.begin - 1 : node.spans.back()[1];
            bool gap_unknown = false;
            for (auto u : *item.uncertain)
                if (previous_at < u && u < phase_at_value) gap_unknown = true;
            for (const auto& [p, certain] : *item.covered_phases) {
                if (!(previous_at < p && p < phase_at_value)) continue;
                if (certain.empty()) gap_unknown = true;
                for (auto f : certain)
                    if (walk_history.empty() || !same(item, f, walk_history.back())) gap_unknown = true;
            }
            // A proved-clear gap may contain the intervening side (or unknown named probes), whose rows this branch
            // already owns: do not reject the next face because that implicit bridge is not in the catalogue.
            if (gap_unknown) walk_history.clear();
            if (!walk_history.empty() && !same(item, walk_history.back(), face)) {
                bool gap = false;
                for (const auto& v : *item.vertical_clear)
                    if (previous_at < v[0] && v[0] < phase_at_value) gap = true;
                if (!intersects(region(side_at(item, walk_history.back())), region(side_at(item, face))) && !gap) continue;
            }
            const auto following = continuation(item, walk_history, face);
            if (!following) continue;
            std::vector<ConstraintRow> rows = node.rows;
            double paid = 0.;
            for (std::int64_t stop = at_index; stop < phase_count; ++stop) {
                owner.check();
                const EncounterPhase& phase = phases[stop];
                const std::vector<ConstraintRow>* face_rows = phase.options.find(face_string);
                if (!face_rows) break;
                std::vector<ConstraintRow> joined = rows;
                joined.insert(joined.end(), face_rows->begin(), face_rows->end());
                rows = canonical_rows(joined);
                if (ruled_out(interaction_reachability(envelopes, {rows, {}, {}}))) break;
                paid += phase.costs.find(face_string)->value;
                std::vector<std::array<std::int64_t, 3>> spans = node.spans;
                spans.push_back({phase_at_value, phase.at, face});
                EncounterWalk child{stop + 1, rows, *following, std::move(spans)};
                const std::string key =
                    digest(array({integer_value(child.at), text(owner.effective_key(rows)), history_value(*following)}));
                if (!seen.count(key)) {
                    const double cost = paid + suffix.at(stop + 1).value + static_cast<double>(following->size()) * 1e-9;
                    children.push_back({cost, key, std::move(child)});
                }
            }
        }
        std::stable_sort(children.begin(), children.end(), [](const Child& a, const Child& b) {
            if (a.cost != b.cost) return a.cost < b.cost;
            if (a.walk.at != b.walk.at) return a.walk.at > b.walk.at;
            return a.key < b.key;
        });
        // Publish the whole expansion atomically: an interrupted build leaves its parent pending.
        cursor.pending->pop_back();
        owner.metric("optionNodes");
        for (auto c = children.rbegin(); c != children.rend(); ++c) {
            if (seen.count(c->key)) continue;
            seen.insert(c->key);
            cursor.seen->push_back(c->key);
            cursor.pending->push_back(c->walk);
            owner.metric("generatedChildren");
        }
    }
    return std::nullopt;
}

}  // namespace pkc
