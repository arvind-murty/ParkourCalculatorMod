// Movement units: the movement types of a program's input timeline.
#include "pkc/movement/units.hpp"

#include <algorithm>
#include <map>

#include "../codec.hpp"
#include "../program_records.hpp"
#include "../schema.hpp"

namespace pkc {
namespace {

const std::map<MovementType, bool>& types() {
    static const std::map<MovementType, bool> kTypes = {
        {MovementType::normal, false}, {MovementType::ladder_climb, true}, {MovementType::ladder_fall, true},
        {MovementType::ceiling, false}, {MovementType::stepping, false}};
    return kTypes;
}

// The ticks in [start, end) whose flag is set.
std::vector<std::int64_t> inputs_where(const std::vector<bool>& flags, std::int64_t start, std::int64_t end) {
    std::vector<std::int64_t> out;
    for (std::int64_t t = start; t < end; ++t)
        if (flags.at(static_cast<std::size_t>(t))) out.push_back(t);
    return out;
}

// The fields of a ladder unit a schedule's generated templates must agree on.
auto ladder_key(const MovementUnit& u) {
    return std::tie(u.type, u.start, u.end, u.occupied_states, u.hit_inputs, u.hit_window, u.stop_inputs);
}

}  // namespace

bool is_ladder_type(MovementType type) {
    auto found = types().find(type);
    if (found == types().end()) fail("Unknown movement type '" + std::string(codec::enum_name(type)) + "'");
    return found->second;
}

MovementUnit movement_unit(MovementType kind, std::int64_t start, std::int64_t end) {
    if (!types().count(kind)) fail("Unsupported movement type: " + std::string(codec::enum_name(kind)));
    if (start < 0) fail("unit start is out of range");
    if (end <= start) fail("unit end is out of range");
    MovementUnit unit;
    unit.type = kind;
    unit.start = start;
    unit.end = end;
    return unit;
}

std::vector<MovementUnit> movement_program(std::int64_t ticks) {
    if (ticks < 1) fail("movement program ticks is out of range");
    return {movement_unit(MovementType::normal, 0, ticks)};
}

std::vector<MovementUnit> ladder_units(const LadderSchedule& schedule, const std::optional<std::string>& region) {
    const std::int64_t e = schedule.entry_state, x = schedule.exit_state;
    const std::int64_t start = std::max<std::int64_t>(0, e - 1);
    const std::vector<bool>& hit = schedule.hit;
    const std::vector<bool>& refreshed = schedule.trace.climb_refreshed;
    const std::vector<bool>& actual = refreshed.empty() ? hit : refreshed;
    std::vector<std::int64_t> hits;
    for (std::int64_t t = start; t < x - 1; ++t)
        if (actual.at(static_cast<std::size_t>(t))) hits.push_back(t);
    for (std::int64_t t = 0; t < static_cast<std::int64_t>(hit.size()); ++t)
        if ((t < start || t >= x - 1) && hit[static_cast<std::size_t>(t)])
            fail("Climb hits must end inside the ladder");
    auto ladder = [&](MovementType kind, std::int64_t from, std::int64_t to) {
        MovementUnit unit = movement_unit(kind, from, to);
        unit.region = std::optional<std::string>{region};
        return unit;
    };
    std::vector<MovementUnit> units;
    if (!hits.empty()) {
        for (std::size_t i = 0; i < hits.size(); ++i)
            if (hits[i] != hits[0] + static_cast<std::int64_t>(i))
                fail("A ladder interaction cannot resume climbing after falling");
        std::int64_t first = hits.front(), end = hits.back() + 1;
        if (schedule.climb_window) {
            first = (*schedule.climb_window)[0];
            end = (*schedule.climb_window)[1];
        }
        first = std::min(first, hits.front());
        end = std::max(end, hits.back() + 1);
        if (!(start <= first && first <= hits.front() && hits.back() < end && end <= x - 1))
            fail("Invalid climbing window");
        std::vector<std::int64_t> stops;
        for (std::int64_t t = first; t < end; ++t)
            if (!actual.at(static_cast<std::size_t>(t))) stops.push_back(t);
        if (stops.size() > 2 ||
            std::any_of(stops.begin(), stops.end(), [&](std::int64_t t) { return t != first && t != end - 1; }))
            fail("Climbing only allows one-input endpoint stops");
        const std::int64_t climb_end = end == x - 1 ? x : end;
        if (start < first) units.push_back(ladder(MovementType::ladder_fall, start, first));
        MovementUnit climb = ladder(MovementType::ladder_climb, first, climb_end);
        climb.hit_window = std::vector<std::int64_t>{first, end};
        climb.stop_inputs = std::move(stops);
        climb.hit_inputs = hits;
        units.push_back(std::move(climb));
        if (climb_end < x) units.push_back(ladder(MovementType::ladder_fall, climb_end, x));
    } else {
        units.push_back(ladder(MovementType::ladder_fall, start, x));
    }
    if (schedule.exit_kind == LadderExitKind::top && units.back().type != MovementType::ladder_climb)
        fail("A top exit must end with ladder_climb");
    const std::vector<bool>& sneak = schedule.sneak;
    for (MovementUnit& unit : units) {
        unit.occupied_states = std::vector<std::int64_t>{std::max(e, unit.start), std::min(x, unit.end)};
        std::vector<std::int64_t> sneaks;
        for (std::int64_t t = unit.start; t < unit.end; ++t) {
            const auto i = static_cast<std::size_t>(t);
            if (sneak.empty() && t >= x) fail("The profile has no sneak flag for tick " + std::to_string(t));
            if (!sneak.empty() && sneak.at(i)) sneaks.push_back(t);
        }
        unit.sneak_inputs = std::move(sneaks);
    }
    return units;
}

std::vector<MovementUnit> movement_program(std::int64_t ticks, const std::vector<LadderEvent>& events_value) {
    if (events_value.empty()) return movement_program(ticks);
    if (ticks < 1) fail("movement program ticks is out of range");
    std::vector<const LadderEvent*> events;
    for (const LadderEvent& e : events_value) events.push_back(&e);
    std::stable_sort(events.begin(), events.end(), [](const LadderEvent* a, const LadderEvent* b) {
        return a->schedule.entry_state < b->schedule.entry_state;
    });
    std::vector<MovementUnit> units;
    std::int64_t cursor = 0;
    for (const LadderEvent* event : events) {
        const std::string& region_id = event->column.id;
        const LadderSchedule& s = event->schedule;
        const std::optional<std::vector<MovementUnit>>& templates =
            s.generated_units ? s.generated_units : s.movement_units;
        std::vector<MovementUnit> segment;
        if (templates) {
            for (const MovementUnit& u : *templates)
                if (is_ladder_type(u.type)) segment.push_back(u);
            bool bad = segment.empty() ||
                       std::count_if(segment.begin(), segment.end(),
                                     [](const MovementUnit& u) { return u.type == MovementType::ladder_climb; }) > 1;
            for (const MovementUnit& u : segment)
                bad = bad || (u.type != MovementType::ladder_climb && u.type != MovementType::ladder_fall);
            for (std::size_t i = 1; i < segment.size(); ++i) bad = bad || segment[i].type == segment[i - 1].type;
            if (bad) fail("Generated ladder units violate the phase grammar");
            if (s.exit_kind == LadderExitKind::top && segment.back().type != MovementType::ladder_climb)
                fail("A top exit must end with ladder_climb");
            const std::vector<MovementUnit> expected = ladder_units(s, region_id);
            const bool same = segment.size() == expected.size() &&
                              std::equal(segment.begin(), segment.end(), expected.begin(),
                                         [](const MovementUnit& a, const MovementUnit& b) {
                                             return ladder_key(a) == ladder_key(b);
                                         });
            if (!same) fail("Generated units disagree with the selected ladder inputs");
            for (MovementUnit& u : segment) u.region = std::optional<std::string>{region_id};
        } else {
            segment = ladder_units(s, region_id);
        }
        const std::int64_t first_start = segment[0].start;
        if (first_start < cursor) {
            const std::int64_t seam = first_start;
            if (seam != cursor - 1) fail("Movement units overlap");
            MovementUnit previous = units.back();
            previous.end = seam;
            std::vector<std::int64_t> sneaks;
            if (previous.sneak_inputs)
                for (std::int64_t t : *previous.sneak_inputs)
                    if (t < seam) sneaks.push_back(t);
            previous.sneak_inputs = std::move(sneaks);
            if (previous.hit_inputs)
                for (std::int64_t t : *previous.hit_inputs)
                    if (t >= seam) fail("Competing climb contacts on a transfer seam");
            if (previous.start == seam) {
                const std::vector<std::int64_t>& occupied = previous.occupied_states.value();
                std::vector<std::int64_t> additional;
                for (std::int64_t t = occupied.at(0); t < occupied.at(1); ++t) additional.push_back(t);
                segment[0].additional_occupied_states = std::move(additional);
                units.pop_back();
            } else {
                units.back() = std::move(previous);
            }
            cursor = seam;
        }
        if (cursor < first_start) units.push_back(movement_unit(MovementType::normal, cursor, first_start));
        for (MovementUnit& u : segment) units.push_back(std::move(u));
        cursor = units.back().end;
    }
    if (cursor > ticks) fail("Movement unit exceeds program horizon");
    if (cursor < ticks) units.push_back(movement_unit(MovementType::normal, cursor, ticks));
    const std::vector<bool>& sneak = events_value[0].schedule.sneak;
    for (MovementUnit& unit : units) {
        std::vector<std::int64_t> sneaks;
        for (std::int64_t t = unit.start; t < unit.end; ++t)
            if (sneak.at(static_cast<std::size_t>(t))) sneaks.push_back(t);
        unit.sneak_inputs = std::move(sneaks);
    }
    return units;
}

bool exit_matches(LadderExitKind kind, double y, double min_y, double max_y) {
    if (kind == LadderExitKind::side) return min_y <= y && y < max_y;
    if (kind == LadderExitKind::top) return y >= max_y;
    return y < min_y;
}

UnitMasks compile_units(std::int64_t ticks, const std::vector<MovementUnit>& units) {
    UnitMasks masks{std::vector<bool>(ticks + 1, false), std::vector<bool>(ticks, false),
                    std::vector<bool>(ticks, false)};
    std::int64_t cursor = 0;
    for (const MovementUnit& unit : units) {
        if (!types().count(unit.type) || unit.start != cursor || !(cursor < unit.end && unit.end <= ticks))
            fail("Movement units must partition the complete input timeline");
        if (types().at(unit.type)) {
            if (!unit.occupied_states || unit.occupied_states->size() < 2)
                fail("A ladder unit needs its occupied states");
            for (auto s = unit.occupied_states->at(0); s < unit.occupied_states->at(1); ++s)
                masks.ladder_ticks.at(s) = true;
        }
        if (unit.additional_occupied_states)
            for (std::int64_t s : *unit.additional_occupied_states) masks.ladder_ticks.at(s) = true;
        for (const auto* values : {&unit.jump_inputs, &unit.grounded_inputs}) {
            if (!*values) continue;
            std::vector<std::int64_t> seen;
            for (std::int64_t t : **values) {
                if (t < unit.start || t >= unit.end || std::count(seen.begin(), seen.end(), t))
                    fail("Invalid unit input control");
                seen.push_back(t);
            }
        }
        if (unit.hit_inputs)
            for (std::int64_t t : *unit.hit_inputs) {
                if (unit.type != MovementType::ladder_climb || t < unit.start || t >= unit.end)
                    fail("Invalid unit climb input");
                masks.hit.at(t) = true;
            }
        if (unit.sneak_inputs)
            for (std::int64_t t : *unit.sneak_inputs) {
                if (t < unit.start || t >= unit.end) fail("Invalid unit Sneak input");
                masks.sneak.at(t) = true;
            }
        cursor = unit.end;
    }
    if (cursor != ticks) fail("Movement program is incomplete");
    return masks;
}

void validate_units(const Profile& move) {
    const UnitMasks compiled = compile_units(move.duration, move.generated_units);
    for (const MovementUnit& unit : move.generated_units)
        for (const auto& [listed, flags] : {std::pair{&unit.jump_inputs, &move.jump},
                                            std::pair{&unit.grounded_inputs, &move.grounded},
                                            std::pair{&unit.sneak_inputs, &move.sneak}})
            if (*listed && **listed != inputs_where(*flags, unit.start, unit.end))
                fail("Movement unit controls disagree with scalar profile");
    if (std::find(compiled.ladder_ticks.begin(), compiled.ladder_ticks.end(), true) != compiled.ladder_ticks.end())
        fail("Movement units disagree with ladder occupancy");
}

MovementUnit shifted_unit(MovementUnit unit, std::int64_t offset) {
    unit.start += offset;
    unit.end += offset;
    for (auto* field : {&unit.hit_window, &unit.occupied_states, &unit.stop_inputs, &unit.hit_inputs,
                        &unit.sneak_inputs, &unit.additional_occupied_states, &unit.jump_inputs,
                        &unit.grounded_inputs})
        if (*field)
            for (auto& t : **field) t += offset;
    if (unit.anchors)
        for (auto& [key, t] : *unit.anchors) t += offset;
    if (unit.effects)
        for (auto& effect : *unit.effects) effect = shifted_unit(std::move(effect), offset);
    return unit;
}

std::vector<MovementUnit> profile_program(const ProfileTimeline& profile) {
    std::vector<CaseEvent> cases = profile.case_events;
    std::stable_sort(cases.begin(), cases.end(),
                     [](const CaseEvent& a, const CaseEvent& b) { return a.input < b.input; });
    std::vector<CaseEvent> ceiling;
    auto ceiling_case = [](std::int64_t offset) {
        CaseEvent hit;
        hit.type = MovementType::ceiling;
        hit.movement_case = MovementCase::ceiling_hit;
        hit.input = offset;
        hit.anchors = {{"hit", offset + 1}};
        return hit;
    };
    for (const ContactEvent& event : profile.contact_events)
        if (event.role == ContactRole::ceiling && event.effect != ContactEffect::ladder_ceiling)
            ceiling.push_back(ceiling_case(event.offset));
    if (profile.ceiling_event && ceiling.empty()) ceiling.push_back(ceiling_case(*profile.ceiling_event));
    const std::size_t listed = cases.size();
    for (const CaseEvent& c : ceiling)
        if (std::none_of(cases.begin(), cases.begin() + listed, [&](const CaseEvent& x) { return x.input == c.input; }))
            cases.push_back(c);
    std::map<std::int64_t, const CaseEvent*> spans;  // by input: the last case at an input wins
    for (const CaseEvent& c : cases) spans[c.input] = &c;
    std::vector<MovementUnit> units;
    for (std::int64_t t = 0; t < profile.duration; ++t) {
        auto found = spans.find(t);
        const CaseEvent* c = found == spans.end() ? nullptr : found->second;
        if (!c && !units.empty() && units.back().type == MovementType::normal) {
            units.back().end = t + 1;
        } else {
            MovementUnit unit = movement_unit(c ? c->type : MovementType::normal, t, t + 1);
            if (c) {
                unit.movement_case = c->movement_case;
                unit.anchors = c->anchors;
            }
            units.push_back(std::move(unit));
        }
    }
    for (MovementUnit& unit : units) {
        unit.jump_inputs = inputs_where(profile.jump, unit.start, unit.end);
        unit.grounded_inputs = inputs_where(profile.grounded, unit.start, unit.end);
        unit.sneak_inputs =
            profile.sneak ? inputs_where(*profile.sneak, unit.start, unit.end) : std::vector<std::int64_t>{};
    }
    return units;
}

std::vector<MovementUnit> overlay_program(const std::vector<MovementUnit>& units,
                                          const std::vector<MovementUnit>& templates) {
    auto sliced = [](MovementUnit unit, std::int64_t first, std::int64_t end) {
        unit.start = first;
        unit.end = end;
        for (auto* listed : {&unit.jump_inputs, &unit.grounded_inputs, &unit.sneak_inputs})
            if (*listed) {
                std::vector<std::int64_t> kept;
                for (std::int64_t t : **listed)
                    if (first <= t && t < end) kept.push_back(t);
                *listed = std::move(kept);
            }
        return unit;
    };
    std::int64_t previous_end = 0;
    for (const MovementUnit& t : templates) {
        if (t.start < previous_end || t.end <= t.start) fail("Movement templates must be ordered and disjoint");
        previous_end = t.end;
    }
    std::vector<MovementUnit> result;
    for (const MovementUnit& unit : units) {
        if (is_ladder_type(unit.type)) {
            result.push_back(unit);
            continue;
        }
        std::int64_t cursor = unit.start;
        for (const MovementUnit& t : templates) {
            const std::int64_t first = std::max(cursor, t.start), end = std::min(unit.end, t.end);
            if (end <= first) continue;
            if (first > cursor) result.push_back(sliced(unit, cursor, first));
            result.push_back(sliced(t, first, end));
            cursor = end;
        }
        if (cursor < unit.end) result.push_back(sliced(unit, cursor, unit.end));
    }
    return result;
}

}  // namespace pkc
