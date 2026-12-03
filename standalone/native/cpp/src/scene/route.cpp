// Routes and their schedules. Integer and real kinds reach plans (canonical digests tell 1 from 1.0), so arithmetic on
// values that reach a plan uses Num.
#include "pkc/validation/numerical.hpp"
#include "pkc/scene/route.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <tuple>

#include "../schema.hpp"
#include "records.hpp"
#include "pkc/constraints/avoidance.hpp"
#include "pkc/constraints/hit_events.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/ladder/events.hpp"
#include "pkc/movement/units.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/scene/objectives.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

const double kHalfWidth = f32(0.6) / 2;  // HALF_WIDTH
const double kRadToDeg = 180.0 / M_PI;

bool is_bool(const Value& value) { return std::holds_alternative<bool>(value.data); }
bool is_text(const Value& value, std::initializer_list<const char*> allowed) {
    auto* s = std::get_if<std::string>(&value.data);
    return s && std::any_of(allowed.begin(), allowed.end(), [&](const char* a) { return *s == a; });
}

void check_rectangle(const Value* bounds, const char* shape, const char* bound, const char* empty) {
    if (!bounds || !is_list(*bounds) || items(*bounds).size() != 4) fail(shape);
    const Array& b = items(*bounds);
    for (const auto& v : b) number(v, bound);
    if (num(b[0]).value >= num(b[1]).value || num(b[2]).value >= num(b[3]).value) fail(empty);
}

Array nulls(std::size_t n) { return Array(n, kNull); }

}  // namespace

bool supports(const RouteBlock& block, double x, double z, SupportKind kind) {
    auto overlaps = [&](const Region& b) {
        return x + kHalfWidth > b[0].value && x - kHalfWidth < b[1].value && z + kHalfWidth > b[2].value &&
               z - kHalfWidth < b[3].value;
    };
    if (kind == SupportKind::run && block.standing_bounds) return overlaps(*block.standing_bounds);
    if (const auto& b = block.center_bounds) return (*b)[0].value < x && x < (*b)[1].value && (*b)[2].value < z && z < (*b)[3].value;
    return overlaps(block.bounds.value());
}

Region center_bounds(const RouteBlock& block, SupportKind kind) {
    auto widened = [](const Region& b) {
        const Num half = flt(kHalfWidth);
        return Region{sub(b[0], half), add(b[1], half), sub(b[2], half), add(b[3], half)};
    };
    if (kind == SupportKind::run && block.derived_standing_footprint) return *block.derived_standing_footprint;
    if (kind == SupportKind::run && block.standing_bounds) return widened(*block.standing_bounds);
    if (block.derived_footprint) return *block.derived_footprint;
    if (block.center_bounds) return *block.center_bounds;
    return widened(block.bounds.value());
}

Route route_from_value(const Value& value) { return codec::from_value<Route>(value, "route"); }
Value to_value(const Route& route) { return codec::encode(route); }
Value to_value(const RouteBlock& block) { return codec::encode(block); }
Value to_value(const Plan& plan) { return codec::encode(plan); }
Value to_value(const VerticalSetup& setup) { return codec::encode(setup); }
Plan plan_from_value(const Value& value) { return codec::from_value<Plan>(value, "plan"); }

std::vector<HorizontalContact> merge_contacts(const std::vector<HorizontalContact>& contacts) {
    std::map<std::pair<std::int64_t, std::int64_t>, const HorizontalContact*> merged;
    for (const HorizontalContact& c : contacts) {
        auto [found, inserted] = merged.try_emplace({c.state, c.axis}, &c);
        if (!inserted && (found->second->plane.value != c.plane.value ||
                          found->second->direction.value != c.direction.value))
            fail("Conflicting contacts on one input axis");
    }
    std::vector<HorizontalContact> result;
    for (const auto& [slot, c] : merged) result.push_back(*c);
    return result;
}

std::vector<SceneContact> merge_contacts(const std::vector<SceneContact>& contacts) {
    const auto same_region = [](const Region& a, const Region& b) {
        return std::equal(a.begin(), a.end(), b.begin(), [](const Num& x, const Num& y) { return x.value == y.value; });
    };
    std::map<std::pair<std::int64_t, std::int64_t>, SceneContact> merged;
    for (const SceneContact& c : contacts) {
        auto [found, inserted] = merged.try_emplace({c.state, c.axis}, c);
        if (inserted) continue;
        SceneContact& m = found->second;
        if (m.plane.value != c.plane.value || m.direction != c.direction || m.step != c.step ||
            m.movement_case != c.movement_case)
            fail("Conflicting contacts on one input axis");
        for (const Box& box : c.boxes)
            if (std::none_of(m.boxes.begin(), m.boxes.end(), [&](const Box& b) { return same_box(b, box); }))
                m.boxes.push_back(box);
        if (!c.regions) continue;
        if (!m.regions) m.regions.emplace();
        for (const Region& region : *c.regions)
            if (std::none_of(m.regions->begin(), m.regions->end(),
                             [&](const Region& r) { return same_region(r, region); }))
                m.regions->push_back(region);
    }
    std::vector<SceneContact> result;
    for (auto& [slot, c] : merged) result.push_back(std::move(c));
    return result;
}

void validate_route_start(const Route& route) {
    const auto& position = route.initial.position;
    const RouteBlock& start = route.blocks.at(0);
    if (std::abs(sub(position[1], start.top).value) > 1e-7)
        fail("The initial feet height must equal the start block top");
    if (!supports(start, position[0].value, position[2].value))
        fail("The initial player must overlap the start block");
}

Route prepare_route(const Value& request) {
    if (!is_object(request)) fail("Expected a version 1 block route");
    Object route = fields(request);
    erase(route, "source");  // Original requests retain provenance outside the typed route and resume context.
    const auto* version = std::get_if<std::int64_t>(&get_or_null(route, "version").data);
    if (!version || *version != 1) fail("Expected a version 1 block route");
    put(route, "objective", objective_spec(get(route, "objective")));
    erase(route, "supportClearance");  // a legacy cap no stage reads, as prepare_scene drops it
    if (const Value* required = get(route, "terminalSupportRequired"); required && !is_bool(*required))
        fail("terminalSupportRequired must be boolean");
    const Value* threshold = get(route, "physicsThreshold");
    if (number(threshold ? *threshold : real(.005), "physicsThreshold").value < 0)
        fail("physicsThreshold must be nonnegative");
    const Value& blocks_value = get_or_null(route, "blocks");
    if (!is_list(blocks_value) || items(blocks_value).size() < 2)
        fail("Supply a start block and at least one landing block");
    Array blocks;
    for (std::size_t i = 0; i < items(blocks_value).size(); ++i) {
        const Value& block_value = items(blocks_value)[i];
        if (!is_object(block_value)) fail("Invalid block");
        Object block = fields(block_value);
        const Value& id = get_or_insert(block, "id", text(std::to_string(i)));
        auto* id_text = std::get_if<std::string>(&id.data);
        if (!id_text || id_text->empty()) fail("Block IDs must be nonempty strings");
        if ((get(block, "bounds") != nullptr) == (get(block, "centerBounds") != nullptr))
            fail("Supply either collision bounds or an explicit center region");
        const Value* bounds = get(block, "bounds");
        check_rectangle(bounds ? bounds : get(block, "centerBounds"), "Block bounds must be [minX, maxX, minZ, maxZ]",
                        "block bound", "Block bounds are empty");
        if (const Value* standing = get(block, "standingBounds"))
            check_rectangle(standing, "Standing support needs four bounds", "standing bound", "Standing support is empty");
        number(get_or_null(block, "top"), "block top");
        blocks.push_back(object(std::move(block)));
    }
    put(route, "blocks", array(blocks));
    const Value& airtimes_value = get_or_null(route, "airtimes");
    if (!is_list(airtimes_value) || items(airtimes_value).size() != blocks.size() - 1)
        fail("Supply one valid airtime per transition");
    const Array airtimes = items(airtimes_value);
    const std::size_t legs = airtimes.size();
    const Value kinds_value = get_or_insert(route, "kinds", array(Array(legs, text("jump"))));
    if (!is_list(kinds_value) || items(kinds_value).size() != legs ||
        std::any_of(items(kinds_value).begin(), items(kinds_value).end(),
                    [](const Value& k) { return !is_text(k, {"jump", "walk_off", "step", "movement"}); }))
        fail("Transition kinds must be jump, walk_off, step or movement");
    const Array& kinds = items(kinds_value);
    std::vector<std::int64_t> durations;
    for (std::size_t i = 0; i < legs; ++i) {
        const std::string& kind = as_text(kinds[i]);
        durations.push_back(integer(airtimes[i], "airtime", kind == "jump" ? 2 : 1, 200));
        if (kind == "step" && durations.back() != 1) fail("A prescribed step takes one grounded movement input");
    }
    Array default_phases;
    for (const auto& k : kinds) default_phases.push_back(text(as_text(k) == "step" ? "post" : "pre"));
    const Value phases = get_or_insert(route, "landingPhases", array(default_phases));
    if (!is_list(phases) || items(phases).size() != legs ||
        std::any_of(items(phases).begin(), items(phases).end(), [](const Value& p) { return !is_text(p, {"pre", "post"}); }))
        fail("Landing phases must be pre or post");
    const Value entries = get_or_insert(route, "contactEntries", array(nulls(legs)));
    if (!is_list(entries) || items(entries).size() != legs) fail("Supply one optional contact entry per transition");
    for (std::size_t i = 0; i < legs; ++i) {
        const Value& entry_value = items(entries)[i];
        if (is_null(entry_value)) continue;
        if (!is_object(entry_value)) fail("Invalid contact entry face");
        const Object& entry = fields(entry_value);
        const auto* direction = std::get_if<std::int64_t>(&get_or_null(entry, "direction").data);
        if (!is_text(get_or_null(entry, "axis"), {"X", "Z"}) || !direction || (*direction != -1 && *direction != 1))
            fail("Invalid contact entry face");
        std::int64_t from = integer(get_or_null(entry, "outsideFrom"), "outsideFrom", 0, durations[i] - 1);
        std::int64_t through = integer(get_or_null(entry, "outsideThrough"), "outsideThrough", from, durations[i] - 1);
        integer(get_or_null(entry, "enter"), "entry state", through + 1, durations[i]);
    }
    const Value exits = get_or_insert(route, "walkOffExits", array(nulls(legs)));
    if (!is_list(exits) || items(exits).size() != legs) fail("Supply one optional run-off exit per transition");
    for (std::size_t i = 0; i < legs; ++i) {
        const Value& exit_value = items(exits)[i];
        if (is_null(exit_value)) continue;
        if (as_text(kinds[i]) != "walk_off" || !is_object(exit_value) ||
            !is_text(get_or_null(fields(exit_value), "axis"), {"X", "Z"}))
            fail("Invalid run-off exit");
        const auto* direction = std::get_if<std::int64_t>(&get_or_null(fields(exit_value), "direction").data);
        if (!direction || (*direction != -1 && *direction != 1)) fail("Run-off direction must be -1 or 1");
    }
    const Value& initial_value = get_or_null(route, "initial");
    if (!is_object(initial_value)) fail("Supply an initial state");
    Object initial = fields(initial_value);
    for (const char* key : {"position", "velocity"}) {
        const Value& values = get_or_null(initial, key);
        if (!is_list(values) || items(values).size() != 3) fail(std::string("Initial ") + key + " must be [X,Y,Z]");
        for (const auto& v : items(values)) number(v, std::string("initial ") + key);
    }
    number(get_or_insert(initial, "yaw", real(0.0)), "initial yaw");
    put(route, "initial", object(std::move(initial)));
    const Value& inputs_value = get_or_insert(route, "inputs", object({}));
    if (!is_object(inputs_value)) fail("Invalid input policy");
    Object inputs = fields(inputs_value);
    for (auto [key, fallback] : {std::pair{"forward", f32(0.98)}, std::pair{"strafe", 0.0}})
        if (std::abs(number(get_or_insert(inputs, key, real(fallback)), key).value) > 1)
            fail("Movement inputs must be at the scaled moveFlying range");
    for (auto [key, fallback] : {std::pair{"sprint", true}, std::pair{"incomingSprint", false}, std::pair{"force45", false}})
        if (!is_bool(get_or_insert(inputs, key, boolean(fallback)))) fail(std::string(key) + " must be boolean");
    if (std::abs(num(at(inputs, "forward")).value - f32(0.98)) > 1e-7 || num(at(inputs, "strafe")).value != 0)
        fail("The first route family uses forward movement without strafe");
    put(route, "inputs", object(std::move(inputs)));
    const Value total = get_or_insert(route, "maxTotalRunTicks", integer_value(40));
    integer(total, "maxTotalRunTicks", 0, 1000);
    Array default_bounds;
    for (std::size_t i = 0; i < legs; ++i) default_bounds.push_back(array({integer_value(0), total}));
    const Value run_bounds = get_or_insert(route, "runBounds", array(default_bounds));
    if (!is_list(run_bounds) || items(run_bounds).size() != legs) fail("Supply one run bound pair per transition");
    for (const auto& bounds : items(run_bounds)) {
        if (!is_list(bounds) || items(bounds).size() != 2) fail("Run bounds must be [min,max]");
        std::int64_t lo = integer(items(bounds)[0], "minimum run ticks", 0, 1000);
        integer(items(bounds)[1], "maximum run ticks", lo, 1000);
    }
    if (is_truthy(get_or_null(route, "obstacles"))) fail("Obstacle scenes require the integration replay adapter");
    for (const char* field : {"ladderTicks", "ladderPattern", "contacts", "vertical"})
        if (get(route, field))
            fail(std::string(field) + " needs a retiming adapter; it cannot be omitted from the compiled request");
    const Value constraints_value = get_or_insert(route, "constraints", array({}));
    if (!is_list(constraints_value)) fail("Constraints must be a list");
    Array constraints;
    for (const auto& row_value : items(constraints_value)) {
        if (!is_object(row_value)) fail("Invalid route constraint");
        Object row = fields(row_value);
        integer(get_or_null(row, "leg"), "constraint leg", 0, legs - 1);
        integer(get_or_insert(row, "offset", integer_value(0)), "constraint offset", 0, 1000);
        const Value* phase = get(row, "phase");
        if ((phase && !is_text(*phase, {"departure", "run"})) || !is_text(get_or_null(row, "mode"), {"X", "Z"}))
            fail("Only departure/run X/Z constraints are supported");
        if (!is_text(get_or_null(row, "cmp"), {"GE", "LE", "EQ"})) fail("Invalid route comparison");
        number(get_or_null(row, "rhs"), "constraint rhs");
        constraints.push_back(object(std::move(row)));
    }
    put(route, "constraints", array(std::move(constraints)));
    validate_passages(route);
    validate_hits(route);
    validate_ladder_events(route);
    get_or_insert(route, "contactEvents", array({}));
    Route prepared = route_from_value(object(std::move(route)));
    validate_route_start(prepared);
    const bool shared = prepared.shared_movement.value_or(false);
    validate_ceiling_events(prepared.ceiling_events, prepared.airtimes, shared);
    validate_contact_events(prepared.contact_events, prepared.airtimes, shared);
    prepared.movement_units = route_movement_units(prepared);
    return prepared;
}

Plan schedule(const Route& route, const std::vector<std::int64_t>& allocation, ScheduleStage stage) {
    if (!route.ladder_events.empty())
        throw Unsupported("a route with ladder events is not supported (deprecated; see "
                          "docs/design/ROUTE_EVENT_EVALUATION.md)");
    const std::vector<std::int64_t>& airtimes = route.airtimes;
    const std::vector<RouteKind>& kinds = route.kinds;
    const std::vector<RouteBlock>& blocks = route.blocks;
    if (allocation.empty() || allocation.size() > airtimes.size())
        fail("Invalid allocation or stage");
    const std::vector<LegProfile> no_profiles;
    const std::vector<LegProfile>& profiles = route.vertical_profiles ? *route.vertical_profiles : no_profiles;
    std::vector<bool> grounded, jump;
    std::vector<PlanEvent> events;
    std::vector<SupportCheck> supports_at = {{0, 0, SupportKind::initial}};
    std::vector<std::pair<std::int64_t, std::int64_t>> exit_checks;
    std::int64_t state = 0;
    const bool terminal = route.terminal_support_required.value_or(true);
    for (std::size_t i = 0; i < allocation.size(); ++i) {
        const std::array<std::int64_t, 2>& bounds = route.run_bounds[i];
        std::int64_t extra = integer(integer_value(allocation[i]), "run ticks", bounds[0], bounds[1]);
        std::int64_t landing = state;
        for (std::int64_t k = 0; k < extra; ++k) {
            supports_at.emplace_back(state, i, SupportKind::run);
            grounded.push_back(true);
            jump.push_back(false);
            ++state;
        }
        std::int64_t fire = state;
        const RouteKind kind = kinds[i];
        auto event = [&](std::optional<std::int64_t> landed_at) {
            return PlanEvent{static_cast<std::int64_t>(i), landing, fire, {landed_at}, extra, kinds[i]};
        };
        if (stage == ScheduleStage::run && i == allocation.size() - 1) {
            events.push_back(event(std::nullopt));
            break;
        }
        std::int64_t airtime = airtimes[i];
        if (i < profiles.size()) {
            const Profile& profile = profiles[i].profile;
            grounded.insert(grounded.end(), profile.grounded.begin(), profile.grounded.end() - 1);
            jump.insert(jump.end(), profile.jump.begin(), profile.jump.end());
        } else {
            grounded.push_back(true);
            for (std::int64_t k = 1; k < airtime; ++k) grounded.push_back(false);
            jump.push_back(kind == RouteKind::jump);
            for (std::int64_t k = 1; k < airtime; ++k) jump.push_back(false);
        }
        if (kind == RouteKind::walk_off) {
            if (fire > 0) supports_at.emplace_back(fire - 1, i, SupportKind::run);
            exit_checks.emplace_back(fire, i);
        }
        state += airtime;
        if (terminal || i + 1 < airtimes.size()) {
            bool post = route.landing_phases[i] == LandingPhase::post;
            supports_at.emplace_back(post ? state : state - 1, i + 1, SupportKind::landing);
        }
        events.push_back(event(state));
    }
    std::int64_t allocated = 0;
    for (auto a : allocation) allocated += a;
    if (allocated > route.max_total_run_ticks) fail("Allocation exceeds the total run-tick limit");
    std::vector<ConstraintRow> walls;
    const Num clearance = flt(kSolverMargin);
    std::set<SupportCheck> checked(supports_at.begin(), supports_at.end());
    for (const auto& [tick, index, kind] : checked) {
        auto bounds = center_bounds(blocks.at(index), kind);
        for (int a = 0; a < 2; ++a) {
            const Axis axis = a == 0 ? Axis::x : Axis::z;
            Num lower = add(flt(std::nextafter(bounds[2 * a].value, INFINITY)), clearance);
            Num upper = sub(flt(std::nextafter(bounds[2 * a + 1].value, -INFINITY)), clearance);
            std::string name = std::string(codec::enum_name(kind)) + ":" + std::to_string(index) + ":" +
                               std::string(codec::enum_name(axis));
            walls.push_back(ConstraintRow{Comparison::greater_equal, coordinate_mode(axis), name + ":lo", lower, tick});
            walls.push_back(ConstraintRow{Comparison::less_equal, coordinate_mode(axis), name + ":hi", upper, tick});
        }
    }
    for (const auto& [tick, index] : exit_checks) {
        auto source = center_bounds(blocks.at(index), SupportKind::run);
        auto target = center_bounds(blocks.at(index + 1));
        const std::optional<WalkOffExit>& exit = route.walk_off_exits[index].value;
        Axis axis;
        std::int64_t direction;
        if (!exit) {
            Num dx = sub(sub(add(target[0], target[1]), source[0]), source[1]);
            Num dz = sub(sub(add(target[2], target[3]), source[2]), source[3]);
            bool along_x = std::abs(dx.value) > std::abs(dz.value);
            axis = along_x ? Axis::x : Axis::z;
            direction = (along_x ? dx : dz).value >= 0 ? 1 : -1;
        } else {
            axis = exit->axis;
            direction = exit->direction;
        }
        int k = axis == Axis::x ? 0 : 2;
        Num edge = direction > 0 ? source[k + 1] : source[k];
        walls.push_back(ConstraintRow{direction > 0 ? Comparison::greater_equal : Comparison::less_equal, coordinate_mode(axis), "walk_off:" + std::to_string(index),
                                      add(edge, mul(whole(direction), clearance)), tick});
    }
    for (const PlanEvent& event : events) {
        if (!event.landing.value) continue;
        std::int64_t leg = event.leg, fire = event.jump;
        if (!route.contact_entries[leg].value) continue;
        const ContactEntry& entry = *route.contact_entries[leg].value;
        auto target = center_bounds(blocks.at(leg + 1));
        Axis axis = entry.axis;
        std::int64_t direction = entry.direction;
        int k = axis == Axis::x ? 0 : 2;
        Num edge = direction > 0 ? target[k + 1] : target[k];
        std::string outside = "contact_outside:" + std::to_string(leg);
        for (std::int64_t offset = entry.outside_from; offset <= entry.outside_through; ++offset)
            walls.push_back(ConstraintRow{direction > 0 ? Comparison::greater_equal : Comparison::less_equal, coordinate_mode(axis), outside,
                                          add(edge, mul(whole(direction), clearance)), fire + offset});
        std::int64_t tick = fire + entry.enter;
        supports_at.emplace_back(tick, leg + 1, SupportKind::contact);
        std::string enter = "contact_enter:" + std::to_string(leg);
        for (int a = 0; a < 2; ++a) {
            const ConstraintMode name = a == 0 ? ConstraintMode::x : ConstraintMode::z;
            walls.push_back(ConstraintRow{Comparison::greater_equal, name, enter, add(target[2 * a], clearance), tick});
            walls.push_back(ConstraintRow{Comparison::less_equal, name, enter, sub(target[2 * a + 1], clearance), tick});
        }
    }
    for (const ConstraintRow& row : route.constraints) {
        std::int64_t leg = *row.leg;
        if (leg >= static_cast<std::int64_t>(events.size())) continue;
        const PlanEvent& event = events[leg];
        bool run = row.phase == RouteRowPhase::run;
        std::int64_t offset = *row.offset;
        if (run) {
            if (offset >= event.run_ticks) continue;
        } else if (!event.landing.value) {
            continue;
        }
        std::int64_t tick = (run ? event.landed : event.jump) + offset;
        if (!run && tick > *event.landing.value) fail("Constraint lies beyond its transition");
        walls.push_back(ConstraintRow{row.cmp, row.mode, row.name.value_or("route:" + std::to_string(leg)), row.rhs,
                                      tick});
    }
    CompiledHits hits = compile_hits(route, events);
    walls.insert(walls.end(), hits.rows.begin(), hits.rows.end());
    std::vector<SceneContact> scene_contacts = std::move(hits.scene_contacts);
    Plan plan;
    std::vector<bool> ladder, sneak;
    bool masked = false;  // the plan carries ladderTicks and sneak
    for (std::size_t i = 0; i < std::min(events.size(), profiles.size()); ++i) {
        const PlanEvent& event = events[i];
        if (!event.landing.value) continue;
        const Profile& profile = profiles[i].profile;
        std::int64_t leg = event.leg, offset = event.jump;
        std::int64_t duration = airtimes[leg];
        for (ConstraintRow row : profile.position_constraints) {
            *row.t1 += offset;
            walls.push_back(std::move(row));
        }
        for (const CaseEvent& c : profile.case_events) {
            if (c.movement_case == MovementCase::normal_step || c.movement_case == MovementCase::slab_boost) {
                const auto owns = [&](const ContactEvent& e) {
                    if (e.leg != leg || e.role != ContactRole::step || e.offset != c.input ||
                        e.plane->value != c.plane.value)
                        return false;
                    for (const Box& b : c.boxes)
                        for (const Box& event_box : *e.boxes)
                            if (same_box(b, event_box)) return true;
                    return false;
                };
                bool owned = std::any_of(route.contact_events.begin(), route.contact_events.end(), owns);
                if (owned) continue;
            }
            SceneContact& contact = scene_contacts.emplace_back();
            contact.state = offset + c.input + 1;
            contact.axis = 1;
            contact.direction = -1;
            contact.plane = c.plane;
            contact.boxes = c.boxes;
            contact.movement_case = c.movement_case;
        }
        const std::vector<bool>& occupied = profile.ladder_ticks;
        const std::vector<bool>& selected = profile.sneak;
        if (static_cast<std::int64_t>(occupied.size()) != duration + 1 ||
            static_cast<std::int64_t>(selected.size()) != duration)
            fail("Profile medium/input arrays have inconsistent lengths");
        auto any = [](const std::vector<bool>& flags) { return std::find(flags.begin(), flags.end(), true) != flags.end(); };
        if (any(occupied) || any(selected)) {
            if (!masked) {
                ladder.assign(state + 1, false);
                sneak.assign(state, false);
                masked = true;
            }
            for (std::size_t t = 0; t < occupied.size(); ++t) ladder.at(offset + t) = ladder.at(offset + t) || occupied[t];
            for (std::size_t t = 0; t < selected.size(); ++t) sneak.at(offset + t) = sneak.at(offset + t) || selected[t];
        }
    }
    if (masked) {
        plan.ladder_ticks = ladder;
        plan.sneak = sneak;
    }
    CompiledContacts compiled = compile_contact_events(route, events, state);
    walls.insert(walls.end(), compiled.rows.begin(), compiled.rows.end());
    scene_contacts.insert(scene_contacts.end(), compiled.scene.begin(), compiled.scene.end());
    if (!compiled.vertical.empty()) plan.vertical_contacts = merge_vertical_contacts(compiled.vertical);
    std::vector<std::vector<MovementUnit>> relative;
    if (route.movement_units) {
        relative = *route.movement_units;
    } else {
        for (std::size_t leg = 0; leg < airtimes.size(); ++leg) relative.push_back(movement_program(airtimes[leg]));
    }
    for (const PlanEvent& event : events) {
        const std::int64_t landed = event.landed, fire = event.jump;
        if (event.run_ticks) {
            MovementUnit& run = plan.movement_units.emplace_back();
            run.type = MovementType::normal;
            run.start = landed;
            run.end = fire;
            run.grounded_inputs.emplace();
            for (std::int64_t t = landed; t < fire; ++t) run.grounded_inputs->push_back(t);
        }
        if (event.landing.value)
            for (const MovementUnit& unit : relative.at(event.leg))
                plan.movement_units.push_back(shifted_unit(unit, fire));
    }
    plan.ticks = state;
    plan.grounded = std::move(grounded);
    plan.jump = std::move(jump);
    plan.events = std::move(events);
    plan.support_checks.assign(supports_at.begin(), supports_at.end());
    for (const auto& [tick, index] : exit_checks) plan.exit_checks.push_back({tick, index});
    plan.walls = std::move(walls);
    plan.allocation = allocation;
    plan.stage = stage;
    plan.contacts = merge_contacts(compiled.horizontal);
    plan.scene_contacts = merge_contacts(scene_contacts);
    return plan;
}

std::vector<Num> initial_guess(const Route& route, const Plan& plan, const Candidate* parent) {
    const std::vector<RouteBlock>& blocks = route.blocks;
    Num yaw = route.initial.yaw;
    const std::int64_t ticks = plan.ticks;
    std::vector<Num> result(static_cast<std::size_t>(ticks), yaw);
    const std::vector<Num>* prior = parent ? &parent->yaw : nullptr;
    if (prior) std::copy_n(prior->begin(), std::min(prior->size(), result.size()), result.begin());
    for (const PlanEvent& event : plan.events) {
        std::int64_t leg = event.leg;
        auto target = center_bounds(blocks.at(leg + 1));
        auto source = center_bounds(blocks.at(leg));
        double dx = sub(sub(add(target[0], target[1]), source[0]), source[1]).value / 2;
        double dz = sub(sub(add(target[2], target[3]), source[2]), source[3]).value / 2;
        Num facing = dx != 0 || dz != 0 ? Num{kRadToDeg * std::atan2(-dx, dz), false} : yaw;
        std::int64_t start = event.landed;
        std::int64_t end = event.landing.value.value_or(event.jump);
        if (prior) start = std::max<std::int64_t>(start, prior->size());
        for (std::int64_t t = start; t < end && t < ticks; ++t) result[t] = facing;
        yaw = facing;
    }
    if (route.inputs.force45) {
        for (std::size_t t = 0; t < result.size(); ++t)
            if ((!prior || t >= prior->size()) && !plan.jump[t]) result[t] = add(result[t], whole(45));
    }
    if (!parent)
        if (const auto& warm = route.warm_yaw)
            std::copy_n(warm->begin(), std::min(warm->size(), result.size()), result.begin());
    return result;
}

}  // namespace pkc
