#include "pkc/program.hpp"

#include <algorithm>
#include <array>
#include <cmath>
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

MovementChoice choice_from_value(const Value& value) {
    MovementChoice choice;
    decode(value, choice, Path{nullptr, "choice"});
    return choice;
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
std::vector<RegionChoice> region_choices_from_value(const Value& value) {
    return records<RegionChoice>(value, "regionChoices");
}

AxisSide axis_side(Axis axis, std::int64_t sign) {
    if (axis == Axis::x) return sign > 0 ? AxisSide::x_plus : AxisSide::x_minus;
    return sign > 0 ? AxisSide::z_plus : AxisSide::z_minus;
}

// ---- append_choice and the physics key ---------------

namespace {

const double kDefaultThreshold{.005};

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

// Initial append has no prior trace to extend: trace the tail whole from the initial state (equal to an empty
// program's boundary state); ladder compilation runs only with ladder events.
std::optional<std::pair<Profile, Trace>> first_append(const Program& program, const MovementChoice& choice) {
    const Profile &old = program.profile, &tail = choice.profile;
    const std::int64_t size = tail.duration;
    std::vector<ContactEvent> contacts = merge_events(tail.contact_events);
    std::vector<bool> hit(size, false);
    for (const auto& c : contacts)
        if (c.axis != Axis::y && c.offset >= 0 && c.offset < size) hit[c.offset] = true;
    Trace trace = trace_ladder_schedule(boundary_state(program, false), tail.ladder_ticks, tail.sneak, hit,
                                        jump_impulses(tail.jump), tail.contacts,
                                        program.threshold.value_or(kDefaultThreshold));
    if (trace.status == TraceStatus::invalid || trace.ticks != size) return std::nullopt;
    if (!same_numbers({trace.position.front()}, old.position) || trace.on_ground.front() != old.grounded.front())
        pkc::fail("Appending a choice rewrote a prior position or ground state");
    if (!same_numbers(trace.position, tail.position) || !same_numbers(trace.velocity, tail.velocity) ||
        trace.on_ground != tail.grounded)
        return std::nullopt;
    std::vector<MovementUnit> units = tail.generated_units;
    try {
        std::tie(contacts, units) = own_ceiling_contacts(std::move(contacts), std::move(units));
    } catch (const std::invalid_argument&) {
        return std::nullopt;
    }
    Profile profile = assemble_profile(trace, std::move(contacts), tail.case_events, tail.position_constraints,
                                       std::move(units), tail.landing_phase, tail.region_choices.value_or(std::vector<RegionChoice>{}));
    return std::pair{std::move(profile), std::move(trace)};
}

// The tail's case events, rows and region choices after the old ones, shifted by `cut` (a row's t1 only; t2 keeps the
// tail's value).
struct ShiftedProfileParts {
    std::vector<CaseEvent> cases;
    std::vector<ConstraintRow> constraints;
    std::vector<RegionChoice> region_choices;
};

ShiftedProfileParts shifted_parts(const Profile& old, const Profile& tail, std::int64_t cut) {
    ShiftedProfileParts out{old.case_events, old.position_constraints,
                            old.region_choices.value_or(std::vector<RegionChoice>{})};
    for (CaseEvent event : tail.case_events) {
        event.input += cut;
        for (auto& [key, t] : event.anchors) t += cut;
        out.cases.push_back(std::move(event));
    }
    for (ConstraintRow row : tail.position_constraints) {
        *row.t1 += cut;
        out.constraints.push_back(std::move(row));
    }
    for (RegionChoice entry : tail.region_choices.value_or(std::vector<RegionChoice>{})) {
        entry.offset += cut;
        for (auto& rows : entry.options)
            for (auto& row : rows) *row.offset += cut;
        out.region_choices.push_back(std::move(entry));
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
                                     std::move(units), tail.landing_phase, std::move(parts.region_choices));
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
    std::vector<bool> hit(size, false);
    for (const auto& c : contacts)
        if (c.axis != Axis::y && c.offset >= cut && c.offset < cut + size) hit[c.offset - cut] = true;
    Trace piece = trace_ladder_schedule(boundary_state(program, false), tail.ladder_ticks, tail.sneak, hit,
                                        jump_impulses(tail.jump), tail.contacts,
                                        program.threshold.value_or(kDefaultThreshold));
    if (piece.status == TraceStatus::invalid || piece.ticks != size) return std::nullopt;
    if (!same_numbers(piece.position, tail.position) || !same_numbers(piece.velocity, tail.velocity) ||
        piece.on_ground != tail.grounded)
        return std::nullopt;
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
                                       std::move(parts.constraints), std::move(all_units), tail.landing_phase,
                                       std::move(parts.region_choices));
    return std::pair{std::move(profile), std::move(trace)};
}

bool skip_repair_state(const RepairState& state) {  // a repair state scoped to a solve identity is not inherited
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

// SHA-256 chain over states start..through, resumed from anchor (state, hex)
// when given; returns the raw hashes at through-1 and through.
std::pair<std::string, std::string> chain(const Profile& profile, std::int64_t through, const ChainAnchor* anchor) {
    static const std::string kSeed = raw(sha256("pkc-program-v1"));
    std::int64_t start = 0;
    std::string h = kSeed;
    if (anchor) {
        start = std::get<0>(*anchor) + 1;
        h = unhex(std::get<1>(*anchor));
    }
    const std::int64_t n = profile.duration;
    if (through < start) return {h, h};
    struct Owned {
        Array contacts, contact_events, case_events, region_choices;
        std::vector<std::pair<std::string, Value>> rows;  // canonical bytes, row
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
    if (profile.region_choices)
        for (const auto& c : *profile.region_choices)
            if (Owned* o = slot(c.offset + 1)) o->region_choices.push_back(encode(c));
    for (const auto& row : profile.position_constraints) {
        std::int64_t t = !row.t2 || *row.t2 < *row.t1 ? *row.t1 : *row.t2;
        if (Owned* o = slot(t)) {
            ConstraintRow unnamed = row;
            unnamed.name.reset();
            Value value = encode(unnamed);
            o->rows.emplace_back(canonical_json(value), std::move(value));
        }
    }
    std::string before = h;
    for (std::int64_t t = start; t <= through; ++t) {
        Owned& o = owned[static_cast<std::size_t>(t - start)];
        std::stable_sort(o.rows.begin(), o.rows.end(),
                         [](const auto& a, const auto& b) { return a.first < b.first; });
        Array rows;
        rows.reserve(o.rows.size());
        for (auto& [bytes, row] : o.rows) rows.push_back(std::move(row));
        Object record{{"contacts", array(std::move(o.contacts))},
                      {"contactEvents", array(std::move(o.contact_events))},
                      {"caseEvents", array(std::move(o.case_events))},
                      {"rows", array(std::move(rows))},
                      {"regionChoices", array(std::move(o.region_choices))},
                      {"t", integer_value(t)},
                      {"position", encode(profile.position.at(t))},
                      {"velocity", encode(profile.velocity.at(t))},
                      {"grounded", boolean(profile.grounded.at(t))},
                      {"ladder", boolean(profile.ladder_ticks.at(t))},
                      {"jump", t ? boolean(profile.jump.at(t - 1)) : kNull},
                      {"sneak", t ? boolean(profile.sneak.at(t - 1)) : kNull}};
        before = h;
        h = raw(sha256(h + canonical_json(object(std::move(record)))));
    }
    return {before, h};
}

// The program's own prefix chain anchor, if it has one.
const ChainAnchor* anchor_of(const Program& program) {
    return program.prefix_chain ? &*program.prefix_chain : nullptr;
}

// prefix_chain: the chain over a program's states before its last; null for an empty one.
std::optional<ChainAnchor> prefix_chain(const Program& program) {
    const std::int64_t n = program.profile.duration;
    if (!n) return {};
    std::string hash = chain(program.profile, n - 1, anchor_of(program)).second;
    std::array<std::uint8_t, 32> bytes{};
    std::copy(hash.begin(), hash.end(), bytes.begin());
    return {ChainAnchor{n - 1, hex(bytes)}};
}

std::optional<Program> append(const Program& program, const MovementChoice& choice, std::int64_t max_inputs,
                              bool rebuild) {
    const Profile &old = program.profile, &tail = choice.profile;
    const std::int64_t cut = old.duration, size = tail.duration;
    if (size < 1 || size > 200) pkc::fail("movement choice duration is out of range");
    if (cut + size > std::min<std::int64_t>(max_inputs, 200)) return std::nullopt;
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
    result.terminal = ProgramTerminal::open;
    result.terminal_support = choice.terminal_support;
    result.interactions = program.interactions + (choice.interaction ? 1 : 0);
    result.trace = std::move(trace);
    result.parent_ticks = cut;
    result.threshold = program.threshold;
    result.guide_seed_yaw = program.guide_seed_yaw;
    if (program.repair_state && !skip_repair_state(*program.repair_state)) result.repair_state = program.repair_state;
    result.solve_scope = program.solve_scope;
    result.committed_through = program.committed_through;
    result.settled_through = program.settled_through;
    result.walk_offs = program.walk_offs;
    result.prefix_chain = prefix_chain(program);
    result.ladder_events = std::move(ladder_events);
    return result;
}

}  // namespace

std::optional<Program> append_choice(const Program& program, const MovementChoice& choice, std::int64_t max_inputs) {
    return append(program, choice, max_inputs, false);
}

std::optional<Program> append_choice_rebuilt(const Program& program, const MovementChoice& choice,
                                             std::int64_t max_inputs) {
    return append(program, choice, max_inputs, true);
}

std::string program_physics_key(const Program& program) {
    const Profile& profile = program.profile;
    std::string h = chain(profile, profile.duration, anchor_of(program)).second;
    Object rest{{"duration", integer_value(profile.duration)},
                {"landingPhase", encode(profile.landing_phase)}};
    if (profile.threshold) rest.emplace_back("threshold", encode(*profile.threshold));
    Value tail = array({object(std::move(rest)), encode(program.terminal_support),
                        encode(program.threshold.value_or(kDefaultThreshold)), encode(program.ladder_events)});
    return hex(sha256(h + canonical_json(tail)));
}

Profile assemble_profile(const Trace& trace, std::vector<ContactEvent> contacts, std::vector<CaseEvent> cases,
                         std::vector<ConstraintRow> constraints, std::vector<MovementUnit> units,
                         LandingPhase landing_phase, std::vector<RegionChoice> region_choices) {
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
    if (!region_choices.empty()) p.region_choices = std::move(region_choices);
    if (trace.vertical.threshold != kDefaultThreshold) p.threshold = trace.vertical.threshold;
    return p;
}

// The unit program of a profile's own timeline.
std::vector<MovementUnit> profile_units(const Profile& profile) {
    return profile_program({profile.duration, profile.case_events, profile.contact_events, std::nullopt, profile.jump,
                            profile.grounded, profile.sneak});
}

std::optional<MovementChoice> movement_choice(MovementType kind, const ScalarState& initial, const Trace& trace,
                                              std::vector<ContactEvent> contacts, std::vector<CaseEvent> cases,
                                              std::vector<ConstraintRow> constraints,
                                              std::optional<std::string> support, LandingPhase landing_phase,
                                              std::vector<RegionChoice> region_choices) {
    if (trace.status == TraceStatus::invalid) return std::nullopt;
    std::int64_t owner = 0;
    for (const auto& c : contacts) owner = std::max(owner, c.offset + 1);
    for (const auto& c : cases) owner = std::max(owner, c.input + 1);
    const std::size_t rows = constraints.size();
    MovementChoice choice;
    choice.profile = assemble_profile(trace, std::move(contacts), std::move(cases), std::move(constraints), {},
                                      landing_phase, std::move(region_choices));
    choice.profile.generated_units = profile_units(choice.profile);
    choice.profile.constraint_owners = std::vector<std::int64_t>(rows, owner);
    auto unit = std::find_if(choice.profile.generated_units.begin(), choice.profile.generated_units.end(),
                             [&](const MovementUnit& u) { return u.type == kind; });
    if (unit == choice.profile.generated_units.end()) pkc::fail("A movement choice must contain its owning type");
    choice.unit = *unit;
    choice.units = choice.profile.generated_units;
    choice.initial = initial;
    if (support) choice.terminal_support = std::move(support);
    choice.interaction = kind != MovementType::normal;
    return choice;
}

std::string program_search_key(const Program& program) {
    Array owners;
    for (auto o : program.profile.constraint_owners.value_or(std::vector<std::int64_t>{})) owners.push_back(integer_value(o));
    std::string key = program_physics_key(program);
    const Value scope = program.solve_scope ? codec::encode(*program.solve_scope) : kNull;
    key += "|owners=" + dumps(array({array(std::move(owners)), integer_value(program.committed_through.value_or(0)),
                                     integer_value(program.interactions), scope,
                                     integer_value(program.settled_through.value_or(0))}),
                              false, false);
    if (program.repair_state) key += "|repair=" + sha256_hex(dumps(to_value(*program.repair_state), true, false));
    return key;
}

bool operator==(const ConstraintRow& a, const ConstraintRow& b) {
    return std::tie(a.cmp, a.mode, a.name, a.rhs, a.t1, a.t2, a.op, a.leg, a.offset, a.phase) ==
           std::tie(b.cmp, b.mode, b.name, b.rhs, b.t1, b.t2, b.op, b.leg, b.offset, b.phase);
}

bool operator<(const ConstraintRow& a, const ConstraintRow& b) {
    return std::tie(a.cmp, a.mode, a.name, a.rhs, a.t1, a.t2, a.op, a.leg, a.offset, a.phase) <
           std::tie(b.cmp, b.mode, b.name, b.rhs, b.t1, b.t2, b.op, b.leg, b.offset, b.phase);
}

bool operator==(const EntryKey& a, const EntryKey& b) { return a.kind == b.kind && a.name == b.name; }
bool operator!=(const EntryKey& a, const EntryKey& b) { return !(a == b); }

bool operator<(const EntryKey& a, const EntryKey& b) {
    if (a.kind != b.kind) return a.kind < b.kind;
    if (a.name.has_value() != b.name.has_value()) return a.name.has_value();  // `"` sorts before `null`
    return a.name && *a.name < *b.name;
}

EntryKey entry_key(EntryKind kind, std::optional<std::string> name) {
    // Below `"`, the closing quote would sort after the character; `"` and `\` are escaped in the text.
    if (name && std::any_of(name->begin(), name->end(), [](char c) { return c <= '"' || c > '~' || c == '\\'; }))
        pkc::fail("An entry name must be printable ASCII without quotes or backslashes: " + *name);
    return {kind, std::move(name)};
}

std::string move_key(const Program& parent, const Program& child) {
    std::string out;
    for (bool j : child.profile.jump) out += j ? 'J' : '-';
    out += '|';
    for (bool g : child.profile.grounded) out += g ? 'G' : '-';
    for (const CaseEvent& e : child.profile.case_events)
        out += "|case:" + std::string(codec::enum_name(e.movement_case)) + "@" + std::to_string(e.input);
    for (const ContactEvent& e : child.profile.contact_events) {
        const std::string surface = e.surface.value_or("");
        const std::string role = e.role ? std::string(codec::enum_name(*e.role)) : "";
        out += "|contact:" + std::string(codec::enum_name(e.axis)) + std::to_string(e.direction) + ":" + role + ":" +
               surface;
    }
    const std::vector<ConstraintRow>& rows = child.profile.position_constraints;
    for (std::size_t r = parent.profile.position_constraints.size(); r < rows.size(); ++r)
        out += "|row:" + std::string(codec::enum_name(rows[r].mode)) + std::string(codec::enum_name(rows[r].cmp)) +
               float_text(rows[r].rhs) + "@" + std::to_string(rows[r].t1.value()) + ":" +
               (rows[r].t2 ? std::to_string(*rows[r].t2) : "");
    return out;
}

Program truncate_program(const Program& program, std::int64_t ticks) {
    const std::int64_t n = program.profile.duration;
    if (ticks < 1 || ticks > n) pkc::fail("prefix ticks is out of range");
    if (ticks == n) return program;
    if (!program.ladder_events.empty() ||
        std::find(program.profile.ladder_ticks.begin(), program.profile.ladder_ticks.end(), true) != program.profile.ladder_ticks.end())
        pkc::fail("Checkpoint truncation currently supports non-ladder programs");
    Program result = program;
    result.parent_ticks.reset();
    result.prefix_chain.reset();
    Profile& profile = result.profile;
    profile.duration = ticks;
    profile.position.resize(ticks + 1);
    profile.velocity.resize(ticks + 1);
    profile.grounded.resize(ticks + 1);
    profile.ladder_ticks.resize(ticks + 1);
    profile.jump.resize(ticks);
    profile.sneak.resize(ticks);
    auto keep = [](auto& items, auto&& wanted) { items.erase(std::remove_if(items.begin(), items.end(), [&](const auto& i) { return !wanted(i); }), items.end()); };
    keep(profile.contacts, [&](const VerticalContact& c) { return c.state <= ticks; });
    keep(profile.contact_events, [&](const ContactEvent& c) { return c.offset < ticks; });
    keep(profile.case_events, [&](const CaseEvent& c) { return c.input < ticks; });
    if (profile.region_choices) {
        keep(*profile.region_choices, [&](const RegionChoice& c) { return c.offset <= ticks; });
        if (profile.region_choices->empty()) profile.region_choices.reset();
    }
    for (auto& event : profile.case_events)
        for (auto a = event.anchors.begin(); a != event.anchors.end();) a = a->second <= ticks ? std::next(a) : event.anchors.erase(a);
    const std::vector<std::int64_t> owners =
        profile.constraint_owners.value_or(std::vector<std::int64_t>(profile.position_constraints.size(), 0));
    std::vector<ConstraintRow> rows;
    std::vector<std::int64_t> kept_owners;
    for (std::size_t i = 0; i < profile.position_constraints.size(); ++i) {
        const auto& r = profile.position_constraints[i];
        const std::int64_t owner = owners.at(i);
        if (*r.t1 <= ticks && (!r.t2 || *r.t2 <= ticks) &&
            (!owner || owner <= ticks || program.committed_through.value_or(0) >= owner)) {
            rows.push_back(r);
            kept_owners.push_back(owner);
        }
    }
    profile.position_constraints = std::move(rows);
    profile.constraint_owners = std::move(kept_owners);
    profile.generated_units = profile_units(profile);
    profile.landing_phase = LandingPhase::post;
    result.movement_units = profile.generated_units;
    result.terminal = ProgramTerminal::open;
    result.terminal_support.reset();
    result.interactions = std::count_if(profile.generated_units.begin(), profile.generated_units.end(),
                                        [](const MovementUnit& u) { return u.type != MovementType::normal; });
    Trace& trace = *result.trace;
    trace.position.resize(ticks + 1);
    trace.velocity.resize(ticks + 1);
    trace.on_ground.resize(ticks + 1);
    trace.ladder_ticks.resize(ticks + 1);
    trace.movement.resize(ticks);
    trace.climb_refreshed.resize(ticks);
    trace.sneak.resize(ticks);
    trace.hit.resize(ticks);
    trace.ticks = ticks;
    trace.vertical.jump_velocity.resize(ticks);
    trace.vertical.sneak.resize(ticks);
    keep(trace.vertical.contacts, [&](const VerticalContact& c) { return c.state <= ticks; });
    trace.resume = TraceResume{profile.grounded.back(), false, bool(trace.hit.back()), profile.position.back(),
                               profile.velocity.back()};
    if (result.guide_seed_yaw) result.guide_seed_yaw->resize(std::min<std::size_t>(result.guide_seed_yaw->size(), ticks));
    if (result.settled_through) result.settled_through = std::min(*result.settled_through, ticks);
    if (result.walk_offs) keep(*result.walk_offs, [&](const WalkOff& w) { return w.offset < ticks; });
    return result;
}

}  // namespace pkc
