#include "pkc/program.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <initializer_list>
#include <map>
#include <stdexcept>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <utility>

#include "pkc/canonical.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/ladder/ceiling.hpp"
#include "pkc/movement/units.hpp"
#include "pkc/movement/vertical_profiles.hpp"
#include "pkc/scene/ladders.hpp"
#include "pkc/vertical.hpp"
#include "codec.hpp"
#include "program_internal.hpp"
#include "program_records.hpp"
#include "search/comparison_records.hpp"
#include "search/result_records.hpp"
#include "schema.hpp"
#include "value_ops.hpp"

namespace pkc {

using codec::decode;
using codec::encode;
using codec::Path;

Program program_from_value(const Value& value) {
    Program program;
    decode(value, program, Path{nullptr, "program"});
    return program;
}

Value to_value(const Program& program) { return encode(program); }
Value to_value(const MovementChoice& choice) { return encode(choice); }
Value to_value(const Profile& profile) { return encode(profile); }
Value to_value(const ContactEvent& event) { return encode(event); }
Value to_value(const CaseEvent& event) { return encode(event); }
Value to_value(const ConstraintRow& row) { return encode(row); }
Value to_value(const std::vector<ConstraintRow>& rows) { return encode(rows); }

template <class T>
std::vector<T> records(const Value& value, const char* name) {
    std::vector<T> out;
    decode(value, out, Path{nullptr, name});
    return out;
}
std::vector<ConstraintRow> constraint_rows_from_value(const Value& value) {
    return records<ConstraintRow>(value, "constraints");
}
std::vector<VerticalContact> vertical_contacts_from_value(const Value& value) {
    return records<VerticalContact>(value, "contacts");
}
std::vector<ContactEvent> contact_events_from_value(const Value& value) {
    return records<ContactEvent>(value, "contactEvents");
}
std::vector<CaseEvent> case_events_from_value(const Value& value) { return records<CaseEvent>(value, "caseEvents"); }

AxisSide axis_side(Axis axis, std::int64_t sign) {
    if (axis == Axis::x) return sign > 0 ? AxisSide::x_plus : AxisSide::x_minus;
    return sign > 0 ? AxisSide::z_plus : AxisSide::z_minus;
}

// ---- append_choice and the physics key ---------------

namespace {

const double kDefaultThreshold{kVerticalThreshold};

const Trace& trace_of(const Program& program) {
    if (!program.trace) pkc::fail("program trace is missing");
    return *program.trace;
}

}  // namespace

// boundary_state(program, on_ladder)
ScalarState boundary_state(const Program& program, bool on_ladder) {
    const Profile& p = program.profile;
    double vy = p.velocity.back();
    if (p.duration && on_ladder != p.ladder_ticks.back())
        vy = vertical_carry(trace_of(program).movement.back(), on_ladder, trace_of(program).hit.back());
    return {p.grounded.back(), p.position.back(),
            p.duration ? bool(trace_of(program).hit.back()) : program.initial.previous_horizontal_collision, vy};
}

namespace {

bool same_state(const ScalarState& a, const ScalarState& b) {
    return a.on_ground == b.on_ground && a.position == b.position &&
           a.previous_horizontal_collision == b.previous_horizontal_collision && a.velocity == b.velocity;
}

bool same_numbers(const std::vector<double>& a, const std::vector<double>& b) {
    if (a.size() != b.size()) return false;
    for (std::size_t i = 0; i < a.size(); ++i)
        if (a[i] != b[i]) return false;
    return true;
}

// The contact events merged by slot, without a state key.
std::vector<ContactEvent> merge_events(std::vector<ContactEvent> events) {
    std::vector<ContactEvent> result = merge_contact_events(std::move(events));
    for (ContactEvent& e : result) e.state.reset();
    return result;
}

template <class T>
void append_all(std::vector<T>& into, const std::vector<T>& from, std::size_t skip = 0) {
    into.insert(into.end(), from.begin() + static_cast<std::ptrdiff_t>(skip), from.end());
}

// The choice's own trace, which must start where the program ends, at its threshold: composition joins traces and
// never simulates (a choice's trace is the transfer table's or a free trace's head, or a decoded choice's replay).
const Trace& choice_trace(const Program& program, const MovementChoice& choice) {
    if (!choice.trace) pkc::fail("A choice to append needs its trace");
    const Trace& trace = *choice.trace;
    const ScalarState end = boundary_state(program, false);
    const VerticalTrace& from = trace.vertical;
    if (from.on_ground != end.on_ground || from.position != end.position || from.velocity != end.velocity ||
        from.previous_horizontal_collision != end.previous_horizontal_collision ||
        from.threshold != program.threshold.value_or(kDefaultThreshold) ||
        trace.ticks != choice.profile.duration)
        pkc::fail("A choice must start where its program ends: it starts at " + float_text(from.position) +
                  " moving " + float_text(from.velocity) + ", the program ends at " + float_text(end.position) +
                  " moving " + float_text(end.velocity));
    return trace;
}

// Initial append has no prior trace to extend: the tail's own trace from the initial state (equal to an empty
// program's boundary state); ladder compilation runs only with ladder events.
std::optional<std::pair<Profile, Trace>> first_append(const Program& program, const MovementChoice& choice) {
    const Profile& tail = choice.profile;
    std::vector<ContactEvent> contacts = merge_events(tail.contact_events);
    Trace trace = choice_trace(program, choice);
    std::vector<MovementUnit> units = tail.generated_units;
    try {
        std::tie(contacts, units) = own_ceiling_contacts(std::move(contacts), std::move(units));
    } catch (const std::invalid_argument&) {
        return std::nullopt;
    }
    Profile profile = assemble_profile(trace, std::move(contacts), tail.case_events, tail.position_constraints,
                                       std::move(units), tail.landing_phase);
    return std::pair{std::move(profile), std::move(trace)};
}

// The tail's case events and rows after the old ones, shifted by `cut` (a row's t1 only; t2 keeps the tail's value).
struct ShiftedProfileParts {
    std::vector<CaseEvent> cases;
    std::vector<ConstraintRow> constraints;
};

ShiftedProfileParts shifted_parts(const Profile& old, const Profile& tail, std::int64_t cut) {
    ShiftedProfileParts out{old.case_events, old.position_constraints};
    for (CaseEvent event : tail.case_events) {
        event.input += cut;
        for (auto& [key, t] : event.anchors) t += cut;
        out.cases.push_back(std::move(event));
    }
    for (ConstraintRow row : tail.position_constraints) {
        *row.t1 += cut;
        out.constraints.push_back(std::move(row));
    }
    return out;
}

// Rebuild for appends with ladder events or ladder ticks: the whole program is traced again, ladder events are
// shifted and re-checked (fit_events), units are rebuilt around them and ceilings are owned again.
struct LadderBuilt {
    Profile profile;
    Trace trace;
    std::vector<LadderEvent> events;
};

// Fit each event's schedule to the whole trace, with constraints ending where the next event in its region
// starts; returns false when an event leaves its region or exit, or its units do not hold.
bool fit_events(std::vector<LadderEvent>& events, const Trace& trace) {
    const std::int64_t n = trace.ticks;
    const std::vector<double>& positions = trace.position;
    for (std::size_t index = 0; index < events.size(); ++index) {
        LadderEvent& event = events[index];
        LadderSchedule& s = event.schedule;
        std::int64_t next_context = n + 1;
        for (std::size_t other = index + 1; other < events.size(); ++other)
            if (events[other].column.id == event.column.id) {
                next_context = events[other].schedule.constraint_start.value();
                break;
            }
        s.constraint_end = next_context;
        const std::int64_t entry = s.entry_state, exit = s.exit_state;
        std::vector<bool> ladder;
        for (std::int64_t t = 0; t <= n; ++t) ladder.push_back(entry <= t && t < exit);
        s.hit.resize(static_cast<std::size_t>(n), false);
        s.ticks = n;
        s.ladder_ticks = ladder;
        s.sneak = trace.sneak;
        s.trace = trace;
        s.post_exit_ticks = n - exit;
        const LadderRegion& region = event.column;
        for (std::size_t t = 0; t < std::min(ladder.size(), positions.size()); ++t)
            if (ladder[t] && !region_contains(region, {static_cast<double>(region.x), positions[t],
                                                       static_cast<double>(region.z)}))
                return false;
        if (!exit_matches(s.exit_kind, positions.at(static_cast<std::size_t>(exit)),
                          static_cast<double>(region.min_y), static_cast<double>(region.max_y)))
            return false;
        try {
            ladder_units(s, region.id);
        } catch (const std::invalid_argument&) {
            return false;
        }
    }
    return true;
}

LadderEvent shift_event(LadderEvent event, std::int64_t offset) {
    LadderSchedule& s = event.schedule;
    s.constraint_start = offset;
    s.entry_state += offset;
    s.exit_state += offset;
    s.hit.insert(s.hit.begin(), static_cast<std::size_t>(offset), false);
    if (s.climb_window)
        for (std::int64_t& t : *s.climb_window) t += offset;
    if (s.stop_inputs)
        for (std::int64_t& t : *s.stop_inputs) t += offset;
    for (ContactEvent& c : s.contact_events) c.offset += offset;
    if (s.ladder_ceiling_events)
        for (ContactEvent& c : *s.ladder_ceiling_events) c.offset += offset;
    s.generated_units.reset();
    s.movement_units.reset();
    return event;
}

std::optional<LadderBuilt> ladder_rebuild(const Program& program, const MovementChoice& choice) {
    const Profile &old = program.profile, &tail = choice.profile;
    const std::int64_t cut = old.duration, size = tail.duration;
    std::vector<bool> jump = old.jump, sneak = old.sneak;
    append_all(jump, tail.jump);
    append_all(sneak, tail.sneak);
    std::vector<bool> ladder(old.ladder_ticks.begin(), old.ladder_ticks.end() - 1);
    ladder.push_back(old.ladder_ticks.back() || tail.ladder_ticks.front());
    append_all(ladder, tail.ladder_ticks, 1);
    std::vector<VerticalContact> vertical = old.contacts;
    for (VerticalContact c : tail.contacts) {
        c.state += cut;
        vertical.push_back(std::move(c));
    }
    vertical = merge_vertical_contacts(vertical);
    std::vector<ContactEvent> contacts = old.contact_events;
    for (ContactEvent e : tail.contact_events) {
        e.offset += cut;
        contacts.push_back(std::move(e));
    }
    contacts = merge_events(std::move(contacts));
    std::vector<bool> hit(static_cast<std::size_t>(cut + size), false);
    for (const ContactEvent& c : contacts)
        if (c.axis != Axis::y && 0 <= c.offset && c.offset < cut + size) hit[static_cast<std::size_t>(c.offset)] = true;
    Trace trace = trace_ladder_schedule(program.initial, ladder, sneak, hit, jump_impulses(jump), vertical,
                                        program.threshold.value_or(kDefaultThreshold));
    if (trace.status == TraceStatus::invalid || trace.ticks != cut + size) return std::nullopt;
    const auto head = [](const auto& values, std::int64_t end) {
        using Values = std::decay_t<decltype(values)>;
        const auto stop = std::min<std::ptrdiff_t>(end, static_cast<std::ptrdiff_t>(values.size()));
        return Values(values.begin(), values.begin() + stop);
    };
    const auto rest = [](const auto& values, std::int64_t first) {
        using Values = std::decay_t<decltype(values)>;
        return Values(values.begin() + std::min<std::ptrdiff_t>(first, static_cast<std::ptrdiff_t>(values.size())),
                      values.end());
    };
    if (!same_numbers(head(trace.position, cut + 1), old.position) || head(trace.on_ground, cut + 1) != old.grounded)
        pkc::fail("Appending a choice rewrote a prior position or ground state");
    if (!same_numbers(head(trace.velocity, cut), head(old.velocity, cut)))
        pkc::fail("Appending a choice rewrote a prior velocity");
    if (!same_numbers(rest(trace.position, cut), tail.position) ||
        !same_numbers(rest(trace.velocity, cut), tail.velocity) || rest(trace.on_ground, cut) != tail.grounded)
        return std::nullopt;
    ShiftedProfileParts parts = shifted_parts(old, tail, cut);
    std::vector<MovementUnit> unit_list = old.generated_units;
    for (const MovementUnit& u : tail.generated_units) unit_list.push_back(shifted_unit(u, cut));
    std::vector<LadderEvent> events = program.ladder_events;
    for (const LadderEvent& e : choice.ladder_events) events.push_back(shift_event(e, cut));
    if (!fit_events(events, trace)) return std::nullopt;
    if (!events.empty()) {
        const std::vector<MovementUnit> templates = unit_list;
        std::vector<MovementUnit> kept;
        for (const MovementUnit& u : templates)
            if (u.type != MovementType::ladder_climb && u.type != MovementType::ladder_fall &&
                u.type != MovementType::ladder_ceiling)
                kept.push_back(u);
        unit_list = overlay_program(movement_program(trace.ticks, events), kept);
        for (MovementUnit& unit : unit_list) {
            if (unit.type == MovementType::ladder_climb || unit.type == MovementType::ladder_fall ||
                unit.type == MovementType::ladder_ceiling) {
                std::vector<MovementUnit> effects;
                for (const MovementUnit& u : templates)
                    if (u.type != MovementType::normal && u.type != MovementType::ladder_climb &&
                        u.type != MovementType::ladder_fall &&
                        u.start < unit.end && u.end > unit.start)
                        effects.push_back(u);
                if (!effects.empty()) unit.effects = std::move(effects);
            }
            std::vector<std::int64_t> jumped, grounded, sneaked;
            for (std::int64_t t = unit.start; t < unit.end; ++t) {
                const auto i = static_cast<std::size_t>(t);
                if (jump.at(i)) jumped.push_back(t);
                if (trace.on_ground.at(i)) grounded.push_back(t);
                if (sneak.at(i)) sneaked.push_back(t);
            }
            unit.jump_inputs = std::move(jumped);
            unit.grounded_inputs = std::move(grounded);
            unit.sneak_inputs = std::move(sneaked);
        }
    }
    std::vector<MovementUnit> units;
    try {
        std::tie(contacts, units) = own_ceiling_contacts(std::move(contacts), std::move(unit_list));
    } catch (const std::invalid_argument&) {
        return std::nullopt;
    }
    for (LadderEvent& event : events) {
        LadderSchedule& s = event.schedule;
        std::vector<ContactEvent> ceilings;
        for (const ContactEvent& c : contacts)
            if (c.effect == ContactEffect::ladder_ceiling && c.owner_region == event.column.id &&
                std::max<std::int64_t>(0, s.entry_state - 1) <= c.offset && c.offset < s.exit_state)
                ceilings.push_back(c);
        s.ladder_ceiling_events = std::move(ceilings);
    }
    LadderBuilt built;
    built.profile = assemble_profile(trace, std::move(contacts), std::move(parts.cases), std::move(parts.constraints),
                                     std::move(units), tail.landing_phase);
    built.trace = std::move(trace);
    const UnitMasks masks = compile_units(built.profile.duration, built.profile.generated_units);
    if (!events.empty() && masks.ladder_ticks != ladder)
        pkc::fail("Movement units disagree with composed ladder membership");
    built.events = std::move(events);
    return built;
}

std::optional<std::pair<Profile, Trace>> extend(const Program& program, const MovementChoice& choice) {
    const Profile &old = program.profile, &tail = choice.profile;
    const Trace& parent = trace_of(program);
    const std::int64_t cut = old.duration, size = tail.duration;
    std::vector<ContactEvent> shifted = tail.contact_events;
    for (auto& c : shifted) c.offset += cut;
    std::vector<ContactEvent> contacts = merge_events(std::move(shifted));
    const Trace& piece = choice_trace(program, choice);
    bool landed = piece.status == TraceStatus::landed;
    for (const auto& c : parent.vertical.contacts)
        landed = landed || (c.direction < 0 && !c.movement_case && parent.on_ground.at(c.state));

    Trace trace;
    trace.status = landed ? TraceStatus::landed : TraceStatus::simulated;
    trace.ticks = cut + size;
    trace.position = parent.position;
    append_all(trace.position, piece.position, 1);
    trace.velocity.assign(parent.velocity.begin(), parent.velocity.begin() + cut);
    append_all(trace.velocity, piece.velocity);
    trace.on_ground = parent.on_ground;
    append_all(trace.on_ground, piece.on_ground, 1);
    trace.movement = parent.movement;
    append_all(trace.movement, piece.movement);
    trace.climb_refreshed = parent.climb_refreshed;
    append_all(trace.climb_refreshed, piece.climb_refreshed);
    trace.vertical = parent.vertical;
    append_all(trace.vertical.jump_velocity, piece.vertical.jump_velocity);
    append_all(trace.vertical.sneak, piece.vertical.sneak);
    for (auto c : piece.vertical.contacts) {
        c.state += cut;
        trace.vertical.contacts.push_back(std::move(c));
    }
    trace.ladder_ticks = parent.ladder_ticks;
    append_all(trace.ladder_ticks, piece.ladder_ticks, 1);
    trace.sneak = parent.sneak;
    append_all(trace.sneak, piece.sneak);
    trace.hit = parent.hit;
    append_all(trace.hit, piece.hit);
    trace.resume = piece.resume;

    ShiftedProfileParts parts = shifted_parts(old, tail, cut);
    std::vector<MovementUnit> units;
    units.reserve(tail.generated_units.size());
    for (const auto& unit : tail.generated_units) units.push_back(shifted_unit(unit, cut));
    try {
        std::tie(contacts, units) = own_ceiling_contacts(std::move(contacts), std::move(units));
    } catch (const std::invalid_argument&) {
        return std::nullopt;
    }
    compile_units(size, tail.generated_units);
    std::vector<MovementUnit> all_units = old.generated_units;
    append_all(all_units, units);
    std::vector<ContactEvent> all_contacts = old.contact_events;
    append_all(all_contacts, contacts);
    Profile profile = assemble_profile(trace, std::move(all_contacts), std::move(parts.cases),
                                       std::move(parts.constraints), std::move(all_units), tail.landing_phase);
    return std::pair{std::move(profile), std::move(trace)};
}

// A repair state scoped to a solve identity is not inherited. The search scopes every one (engine.cpp), so no production
// child carries one; the unscoped copy is kept for resuming a repair on an extended program (from the corridor pilot),
// and using it breaks program_key, which ignores the repair state.
bool skip_repair_state(const RepairState& state) {
    return state.context && state.context->scope.scope &&
           !state.context->scope.scope->solve_identity.empty();
}

std::string hex(const std::array<std::uint8_t, 32>& bytes) {
    static const char* digits = "0123456789abcdef";
    std::string out;
    out.reserve(64);
    for (auto b : bytes) {
        out += digits[b >> 4];
        out += digits[b & 0xF];
    }
    return out;
}

std::string unhex(const std::string& text) {
    if (text.size() != 64) pkc::fail("prefix chain hash must be 64 hex digits");
    auto digit = [](char c) -> int {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        pkc::fail("prefix chain hash must be hex");
    };
    std::string out(32, '\0');
    for (std::size_t i = 0; i < 32; ++i) out[i] = static_cast<char>(digit(text[2 * i]) * 16 + digit(text[2 * i + 1]));
    return out;
}

std::string raw(const std::array<std::uint8_t, 32>& bytes) { return std::string(bytes.begin(), bytes.end()); }

// The chain's four running hashes (raw bytes), as ChainAnchor holds them in hex.
struct Chains {
    std::string physics, shared, variant, repair;
};

// Which of the four chains a caller reads; the others are not hashed (each key reads only its own).
struct ChainSet {
    bool physics = false, shared = false, variant = false, repair = false;
};
constexpr ChainSet kAllChains{true, true, true, true};

// The SHA-256 chains in `wanted` over states start..through, resumed from `anchor` when given. Each item hashes at its
// tick and each row at its last. The physics chain's rows carry no owner (solver caches share it); the program key's
// parts pair every row with its owner, which the drop rule reads (commit_arrival).
Chains chain(const Profile& profile, std::int64_t through, const ChainAnchor* anchor, ChainSet wanted) {
    static const std::string kSeed = raw(sha256("pkc-program-v1"));
    std::int64_t start = 0;
    Chains h{kSeed, kSeed, kSeed, kSeed};
    if (anchor) {
        start = anchor->tick + 1;
        h = {unhex(anchor->physics), unhex(anchor->shared), unhex(anchor->variant), unhex(anchor->repair)};
    }
    const std::int64_t n = profile.duration;
    if (through < start) return h;
    using Sorted = std::vector<std::pair<std::string, Value>>;  // canonical bytes, value
    struct Owned {
        Array contacts, contact_events, case_events;
        Sorted rows;  // the physics chain's
        std::array<Sorted, 3> parts;  // (row, owner) by part: shared, variant, repair
    };
    std::vector<Owned> owned(static_cast<std::size_t>(through - start + 1));
    auto slot = [&](std::int64_t t) -> Owned* {
        t = std::min(t, n);
        return start <= t && t <= through ? &owned[static_cast<std::size_t>(t - start)] : nullptr;
    };
    for (const auto& c : profile.contacts)
        if (Owned* o = slot(c.state)) o->contacts.push_back(encode(c));
    for (const auto& c : profile.contact_events)
        if (Owned* o = slot(c.offset + 1)) o->contact_events.push_back(encode(c));
    for (const auto& c : profile.case_events)
        if (Owned* o = slot(c.input + 1)) o->case_events.push_back(encode(c));
    const std::vector<ConstraintRow>& constraints = profile.position_constraints;
    const std::vector<std::int64_t> no_owners;
    const std::vector<std::int64_t>& owners = profile.constraint_owners ? *profile.constraint_owners : no_owners;
    for (std::size_t i = 0; i < constraints.size(); ++i) {
        const ConstraintRow& row = constraints[i];
        std::int64_t t = !row.t2 || *row.t2 < *row.t1 ? *row.t1 : *row.t2;
        if (Owned* o = slot(t)) {
            ConstraintRow unnamed = row;
            unnamed.name.reset();
            unnamed.part.reset();
            Value value = encode(unnamed);
            const std::size_t part = !row.part ? 0 : *row.part == RowPart::variant ? 1 : 2;
            if (std::array<bool, 3>{wanted.shared, wanted.variant, wanted.repair}[part]) {
                Value owned_row = array({value, integer_value(i < owners.size() ? owners[i] : 0)});
                o->parts[part].emplace_back(canonical_json(owned_row), std::move(owned_row));
            }
            if (wanted.physics) o->rows.emplace_back(canonical_json(value), std::move(value));
        }
    }
    const auto sorted = [](Sorted& values) {
        std::stable_sort(values.begin(), values.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
        Array out;
        out.reserve(values.size());
        for (auto& [bytes, value] : values) out.push_back(std::move(value));
        return array(std::move(out));
    };
    const auto next = [](const std::string& h, Object record) {
        return raw(sha256(h + canonical_json(object(std::move(record)))));
    };
    for (std::int64_t t = start; t <= through; ++t) {
        Owned& o = owned[static_cast<std::size_t>(t - start)];
        if (wanted.physics || wanted.shared) {
            // The physics record; the shared chain hashes the same record with its own rows.
            Object record{{"contacts", array(std::move(o.contacts))},
                          {"contactEvents", array(std::move(o.contact_events))},
                          {"caseEvents", array(std::move(o.case_events))},
                          {"rows", kNull},
                          {"t", integer_value(t)},
                          {"position", encode(profile.position.at(t))},
                          {"velocity", encode(profile.velocity.at(t))},
                          {"grounded", boolean(profile.grounded.at(t))},
                          {"ladder", boolean(profile.ladder_ticks.at(t))},
                          {"jump", t ? boolean(profile.jump.at(t - 1)) : kNull},
                          {"sneak", t ? boolean(profile.sneak.at(t - 1)) : kNull}};
            Value& rows = record[3].second;
            if (wanted.shared) {
                rows = sorted(o.parts[0]);
                h.shared = next(h.shared, wanted.physics ? record : std::move(record));
            }
            if (wanted.physics) {
                rows = sorted(o.rows);
                h.physics = next(h.physics, std::move(record));
            }
        }
        if (wanted.variant) h.variant = next(h.variant, Object{{"rows", sorted(o.parts[1])}, {"t", integer_value(t)}});
        if (wanted.repair) h.repair = next(h.repair, Object{{"rows", sorted(o.parts[2])}, {"t", integer_value(t)}});
    }
    return h;
}

std::string hex_of(const std::string& raw_hash) {
    std::array<std::uint8_t, 32> bytes{};
    std::copy(raw_hash.begin(), raw_hash.end(), bytes.begin());
    return hex(bytes);
}

// The program's own prefix chain anchor, if it has one.
const ChainAnchor* anchor_of(const Program& program) {
    return program.prefix_chain ? &*program.prefix_chain : nullptr;
}

// prefix_chain: the chains over a program's states before its last (a child rewrites the last state's velocity); null
// for an empty one. Computed once per program, for all its children (Program::children_chain).
std::optional<ChainAnchor> prefix_chain(const Program& program) {
    const std::int64_t n = program.profile.duration;
    if (!n) return {};
    if (!program.children_chain) {
        const Chains c = chain(program.profile, n - 1, anchor_of(program), kAllChains);
        program.children_chain = std::make_shared<const ChainAnchor>(
            ChainAnchor{n - 1, hex_of(c.physics), hex_of(c.shared), hex_of(c.variant), hex_of(c.repair)});
    }
    return *program.children_chain;
}

std::optional<Program> append(const Program& program, const MovementChoice& choice, std::int64_t max_inputs,
                              bool rebuild) {
    const Profile &old = program.profile, &tail = choice.profile;
    const std::int64_t cut = old.duration, size = tail.duration;
    if (size < 1 || size > 200) pkc::fail("movement choice duration is out of range");
    if (cut + size > std::min(max_inputs, kMaxInputs)) return std::nullopt;
    if (tail.ladder_ticks.empty()) pkc::fail("movement choice ladderTicks is empty");
    if (!same_state(choice.initial, boundary_state(program, tail.ladder_ticks[0])))
        pkc::fail("Movement choice consumes a different scalar boundary state");
    auto any_true = [](const std::vector<bool>& flags) {
        return std::find(flags.begin(), flags.end(), true) != flags.end();
    };
    std::optional<std::pair<Profile, Trace>> built;
    std::vector<LadderEvent> ladder_events;
    if (rebuild || !program.ladder_events.empty() || !choice.ladder_events.empty() || any_true(old.ladder_ticks) ||
        any_true(tail.ladder_ticks)) {
        auto rebuilt = ladder_rebuild(program, choice);
        if (!rebuilt) return std::nullopt;
        built = std::pair{std::move(rebuilt->profile), std::move(rebuilt->trace)};
        ladder_events = std::move(rebuilt->events);
    } else {
        built = program.trace ? extend(program, choice) : first_append(program, choice);
    }
    if (!built) return std::nullopt;
    auto& [profile, trace] = *built;
    std::vector<std::int64_t> owners =
        old.constraint_owners.value_or(std::vector<std::int64_t>(old.position_constraints.size(), 0));
    for (auto owner : tail.constraint_owners.value_or(std::vector<std::int64_t>(tail.position_constraints.size(), 0)))
        owners.push_back(owner ? cut + owner : 0);
    profile.constraint_owners = std::move(owners);

    Program result;
    result.initial = program.initial;
    result.movement_units = profile.generated_units;
    result.profile = std::move(profile);
    result.terminal_support = choice.terminal_support;
    result.trace = std::move(trace);
    result.parent_ticks = cut;
    result.threshold = program.threshold;
    result.guide_seed_yaw = program.guide_seed_yaw;
    // Never in production: see skip_repair_state.
    if (program.repair_state && !skip_repair_state(*program.repair_state)) result.repair_state = program.repair_state;
    result.committed_through = program.committed_through;
    result.turned = program.turned;
    result.prefix_chain = prefix_chain(program);
    result.ladder_events = std::move(ladder_events);
    return result;
}

}  // namespace

MovementChoice choice_from_value(const Value& value) {
    MovementChoice choice;
    decode(value, choice, Path{nullptr, "choice"});
    // Its trace is derived and never saved: the replay from its start as its profile schedules it (production never
    // decodes a choice; tests and fixtures do).
    const Profile& p = choice.profile;
    std::vector<bool> hit(static_cast<std::size_t>(p.duration), false);
    for (const ContactEvent& c : merge_events(p.contact_events))
        if (c.axis != Axis::y && c.offset >= 0 && c.offset < p.duration) hit[static_cast<std::size_t>(c.offset)] = true;
    choice.trace = std::make_shared<const Trace>(trace_ladder_schedule(choice.initial, p.ladder_ticks, p.sneak, hit,
                                                                       jump_impulses(p.jump), p.contacts,
                                                                       p.threshold.value_or(kDefaultThreshold)));
    return choice;
}

std::optional<Program> append_choice(const Program& program, const MovementChoice& choice, std::int64_t max_inputs) {
    return append(program, choice, max_inputs, false);
}

std::optional<Program> append_choice_rebuilt(const Program& program, const MovementChoice& choice,
                                             std::int64_t max_inputs) {
    return append(program, choice, max_inputs, true);
}

std::string program_physics_key(const Program& program) {
    const Profile& profile = program.profile;
    std::string h = chain(profile, profile.duration, anchor_of(program), ChainSet{true, false, false, false}).physics;
    Object rest{{"duration", integer_value(profile.duration)},
                {"landingPhase", encode(profile.landing_phase)}};
    if (profile.threshold) rest.emplace_back("threshold", encode(*profile.threshold));
    Value tail = array({object(std::move(rest)), encode(program.terminal_support),
                        encode(program.threshold.value_or(kDefaultThreshold)), encode(program.ladder_events)});
    return hex(sha256(h + canonical_json(tail)));
}

Profile assemble_profile(const Trace& trace, std::vector<ContactEvent> contacts, std::vector<CaseEvent> cases,
                         std::vector<ConstraintRow> constraints, std::vector<MovementUnit> units,
                         LandingPhase landing_phase) {
    Profile p;
    p.duration = trace.ticks;
    p.position = trace.position;
    p.velocity = trace.velocity;
    p.grounded = trace.on_ground;
    p.jump.reserve(trace.vertical.jump_velocity.size());
    for (const auto& v : trace.vertical.jump_velocity) p.jump.push_back(v.has_value());
    p.sneak = trace.sneak;
    p.ladder_ticks = trace.ladder_ticks;
    p.contacts = trace.vertical.contacts;
    p.contact_events = std::move(contacts);
    p.case_events = std::move(cases);
    p.position_constraints = std::move(constraints);
    p.landing_phase = landing_phase;
    p.generated_units = std::move(units);
    if (trace.vertical.threshold != kDefaultThreshold) p.threshold = trace.vertical.threshold;
    return p;
}

// The unit program of a profile's own timeline.
std::vector<MovementUnit> profile_units(const Profile& profile) {
    return profile_program({profile.duration, profile.case_events, profile.contact_events, std::nullopt, profile.jump,
                            profile.grounded, profile.sneak});
}

std::optional<MovementChoice> movement_choice(MovementType kind, const ScalarState& initial,
                                              std::shared_ptr<const Trace> trace,
                                              std::vector<ContactEvent> contacts, std::vector<CaseEvent> cases,
                                              std::vector<ConstraintRow> constraints,
                                              std::optional<std::string> support, LandingPhase landing_phase) {
    if (!trace) fail("A movement choice needs its trace");
    if (trace->status == TraceStatus::invalid) return std::nullopt;
    std::int64_t owner = 0;
    for (const auto& c : contacts) owner = std::max(owner, c.offset + 1);
    for (const auto& c : cases) owner = std::max(owner, c.input + 1);
    const std::size_t rows = constraints.size();
    MovementChoice choice;
    choice.trace = trace;
    choice.profile = assemble_profile(*trace, std::move(contacts), std::move(cases), std::move(constraints), {},
                                      landing_phase);
    choice.profile.generated_units = profile_units(choice.profile);
    choice.profile.constraint_owners = std::vector<std::int64_t>(rows, owner);
    auto unit = std::find_if(choice.profile.generated_units.begin(), choice.profile.generated_units.end(),
                             [&](const MovementUnit& u) { return u.type == kind; });
    if (unit == choice.profile.generated_units.end()) pkc::fail("A movement choice must contain its owning type");
    choice.unit = *unit;
    choice.units = choice.profile.generated_units;
    choice.initial = initial;
    if (support) choice.terminal_support = std::move(support);
    return choice;
}

namespace {

// The program key's field walk: writes every field a record's describe names except `skipped`, so a field added to the
// record is part of the key unless it is named here as left out.
class KeyFields {
public:
    explicit KeyFields(std::initializer_list<std::string_view> skipped) : skipped_(skipped) {}

    template <class T>
    void req(const char* key, const T& value) {
        if (!skips(key)) out_.req(key, value);
    }

    template <class T>
    void opt(const char* key, const std::optional<T>& value) {
        if (!skips(key)) out_.opt(key, value);
    }

    template <class T>
    void opt(const char* key, const std::shared_ptr<const T>& value) {
        if (!skips(key)) out_.opt(key, value);
    }

    Value done() { return out_.done(); }

private:
    bool skips(std::string_view key) const {
        return std::find(skipped_.begin(), skipped_.end(), key) != skipped_.end();
    }

    std::vector<std::string_view> skipped_;
    codec::Writer out_{16};
};

// The shared part's program-level fields: every field of the program and its profile but those the chain hashes
// tick by tick and those left out, each with its reason.
Value shared_fields(const Program& program) {
    KeyFields fields({
        "profile",  // walked below
        "movementUnits",  // follows from the keyed profile (every production program's units come from append)
        "trace",  // the simulation of the keyed inputs
        "guideSeedYaw",  // the solve's warm start, never what the program is
        "turned",  // the repair part
        // No production child carries a repair state (skip_repair_state); if children ever do, key it.
        "repairState",
        "parentTicks",  // a reference to the parent (how much was screened with it), not program content
        "prefixChain",  // the chain's own resume point
    });
    codec::describe_movement(program, fields);
    KeyFields profile({
        // Hashed tick by tick by the chain, the rows by part with their owners.
        "position", "velocity", "grounded", "jump", "sneak", "ladderTicks", "contacts", "contactEvents", "caseEvents",
        "positionConstraints", "constraintOwners",
        "generatedUnits",  // follows from the keyed profile, as the program's units
    });
    codec::describe(program.profile, profile, static_cast<Profile*>(nullptr));
    return array({fields.done(), profile.done()});
}

Chains whole_chain(const Program& program, ChainSet wanted) {
    return chain(program.profile, program.profile.duration, anchor_of(program), wanted);
}

std::string sibling_of(const Program& program, const Chains& chains) {
    return digest(array({text(hex_of(chains.shared)), shared_fields(program)}));
}

}  // namespace

std::string sibling_key(const Program& program) {
    return sibling_of(program, whole_chain(program, ChainSet{false, true, false, false}));
}

std::string program_key(const Program& program) {
    const Chains c = whole_chain(program, ChainSet{false, true, true, true});
    const Value repair = array({text(hex_of(c.repair)), program.turned ? encode(*program.turned) : kNull});
    return digest(array({text(sibling_of(program, c)), text(hex_of(c.variant)), repair}));
}

bool operator==(const ConstraintRow& a, const ConstraintRow& b) {
    return std::tie(a.cmp, a.mode, a.name, a.rhs, a.t1, a.t2, a.op, a.leg, a.offset, a.phase) ==
           std::tie(b.cmp, b.mode, b.name, b.rhs, b.t1, b.t2, b.op, b.leg, b.offset, b.phase);
}

bool operator<(const ConstraintRow& a, const ConstraintRow& b) {
    return std::tie(a.cmp, a.mode, a.name, a.rhs, a.t1, a.t2, a.op, a.leg, a.offset, a.phase) <
           std::tie(b.cmp, b.mode, b.name, b.rhs, b.t1, b.t2, b.op, b.leg, b.offset, b.phase);
}

std::vector<ConstraintRow> with_part(std::vector<ConstraintRow> rows, RowPart part) {
    for (ConstraintRow& row : rows) row.part = part;
    return rows;
}

bool operator==(const EntryKey& a, const EntryKey& b) { return a.kind == b.kind && a.name == b.name; }
bool operator!=(const EntryKey& a, const EntryKey& b) { return !(a == b); }

bool operator<(const EntryKey& a, const EntryKey& b) { return std::tie(a.kind, a.name) < std::tie(b.kind, b.name); }

std::string move_key(const Program& parent, const Program& child) {
    std::string out;
    for (bool j : child.profile.jump) out += j ? 'J' : '-';
    out += '|';
    for (bool g : child.profile.grounded) out += g ? 'G' : '-';
    for (const CaseEvent& e : child.profile.case_events)
        out += "|case:" + std::string(codec::enum_name(e.movement_case)) + "@" + std::to_string(e.input);
    for (const ContactEvent& e : child.profile.contact_events) {
        const std::string role = e.role ? std::string(codec::enum_name(*e.role)) : "";
        out += "|contact:" + std::string(codec::enum_name(e.axis)) + std::to_string(e.direction) + ":" + role + ":" +
               e.face.value_or("");
    }
    const std::vector<ConstraintRow>& rows = child.profile.position_constraints;
    for (std::size_t r = parent.profile.position_constraints.size(); r < rows.size(); ++r)
        out += "|row:" + std::string(codec::enum_name(rows[r].mode)) + std::string(codec::enum_name(rows[r].cmp)) +
               float_text(rows[r].rhs) + "@" + std::to_string(rows[r].t1.value()) + ":" +
               (rows[r].t2 ? std::to_string(*rows[r].t2) : "");
    return out;
}

}  // namespace pkc
