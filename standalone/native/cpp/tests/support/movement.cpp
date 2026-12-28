#include "support/movement.hpp"

#include <algorithm>
#include <map>
#include <memory>
#include <stdexcept>

#include "pkc/movement/normal.hpp"
#include "pkc/movement/units.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/vertical.hpp"
#include "codec.hpp"
#include "program_records.hpp"
#include "scene/records.hpp"
#include "schema.hpp"
#include "search/application_internal.hpp"
#include "support/spatial.hpp"
#include "support/values.hpp"

namespace pkc::test {

const Value& rest_state() {
    const double kRestCarry = -kGravity * kYDrag;  // the vertical carry at rest, read after static initialization
    static const Value state = object({{"position", real(1.)}, {"velocity", real(kRestCarry)}, {"onGround", boolean(true)},
                                       {"previousHorizontalCollision", boolean(false)}});
    return state;
}

Scene scene_of(const Value& solids) {
    Scene scene;
    scene.collision_scene.emplace().solids = boxes_of(solids);
    for (std::size_t i = 0; i < scene.collision_scene->solids.size(); ++i) {
        const Box& box = scene.collision_scene->solids[i];
        const std::string id = "b" + std::to_string(i);
        scene.blocks.push_back({id, static_cast<std::int64_t>(i), {box[0], box[3], box[2], box[5]}, box[4]});
    }
    scene.geometry = build_scene_geometry(scene);
    return scene;
}

std::optional<Launch> launch_at(const Scene& scene, double feet) {
    const SceneGeometry& geometry = scene_geometry(scene);
    const Face* under = nullptr;
    for (const Face& face : geometry.faces(1, 1)) {
        if (face.plane == feet) return geometry.launch_on(face.name);
        if (face.plane < feet && (!under || face.plane > under->plane)) under = &face;
    }
    if (!under) return std::nullopt;
    return Launch{under->name, feet, false};
}

namespace {

// The `kind` stepping context over `solids` from the scalar rest state (no gate).
GenerationContext rest_context(const Value& solids, MovementCase kind) {
    const double rest_carry = -kGravity * kYDrag;  // read after static initialization
    GenerationContext c;
    c.program = std::make_shared<const Program>(scalar_program(rest_state()));
    c.state = ScalarState{true, 1., false, rest_carry};
    c.cases = std::set<MovementCase>{kind};
    c.scene = std::make_shared<const GenerationScene>(scene_of(solids));
    c.any_start = true;
    c.launch = launch_at(c.scene->scene);
    return c;
}

}  // namespace

std::vector<Program> stepping_case_programs(const Value& solids, MovementCase kind) {
    const GenerationContext c = rest_context(solids, kind);
    std::vector<Program> out;
    for (const MovementChoice& choice : generate_choices(MovementType::stepping, c))
        if (std::optional<Program> program = append_choice(*c.program, choice)) out.push_back(std::move(*program));
    return out;
}

Program scalar_program(const Value& scalar) {
    const Object& s = fields(scalar);
    Object profile = fields(json(R"({"duration": 0, "jump": [], "sneak": [], "ladderTicks": [false], "contacts": [],
        "contactEvents": [], "caseEvents": [], "positionConstraints": [], "generatedUnits": [],
        "landingPhase": "post"})"));
    put(profile, "position", array({at(s, "position")}));
    put(profile, "velocity", array({at(s, "velocity")}));
    put(profile, "grounded", array({at(s, "onGround")}));
    Object program = fields(json(R"({"ladderEvents": [],
        "terminalSupport": null, "lastTick": null})"));
    put(program, "initial", scalar);
    put(program, "profile", object(profile));
    return program_from_value(object(program));
}

GenerationContext context(const Program& program, InteractionGate& gate) {
    GenerationContext c;
    c.program = std::make_shared<const Program>(program);
    c.state = boundary_state(program);
    c.gate = &gate;
    c.launch = AnchorScene(gate.scene()).launch_of(program);  // as the search sets it
    return c;
}

std::vector<Replay> approach_replays(const GenerationContext& c, bool choices) {
    std::vector<Replay> out;
    for (const bool jumping : {true, false})
        if (jumping || !choices || c.run_tick_choices)
            out.push_back({jumping, replay(c.state, kMaxMoveInputs, jumping, {}, {}, c.threshold)});
    return out;
}

std::optional<MovementChoice> event_choice(const GenerationContext& context, MovementType kind,
                                           const ScalarState& initial, std::int64_t duration, bool jumping,
                                           ChoiceParts parts) {
    return movement_choice(kind, initial,
                           std::make_shared<const Trace>(
                               replay(initial, duration, jumping, parts.vertical, parts.finite, context.threshold)),
                           std::move(parts.finite), std::move(parts.cases), std::move(parts.constraints),
                           std::move(parts.support), parts.landing_phase);
}

VerticalContact case_contact(const CaseEvent& event) {
    VerticalContact contact;
    contact.movement_case = event.movement_case;
    contact.plane = event.plane;
    contact.lower_height = event.lower_height;
    contact.higher_height = event.higher_height;
    contact.clearance = event.clearance;
    contact.state = event.input + 1;
    contact.direction = -1;
    return contact;
}

std::optional<MovementChoice> named_choice(const GenerationContext& context, MovementType kind,
                                           const ScalarState& initial, CaseEvent event, bool jumping,
                                           std::vector<ConstraintRow> constraints,
                                           std::vector<ContactEvent> finite, std::optional<std::string> support,
                                           std::optional<VerticalContact> landing) {
    event.type = kind;
    const std::int64_t duration = landing ? landing->state : event.input + 1;
    ChoiceParts parts;
    parts.vertical = {case_contact(event)};
    if (landing) {
        parts.vertical.push_back(*landing);
        parts.landing_phase = LandingPhase::pre;
    }
    parts.finite = std::move(finite);
    parts.cases = {std::move(event)};
    parts.constraints = std::move(constraints);
    parts.support = std::move(support);
    return event_choice(context, kind, initial, duration, jumping, std::move(parts));
}

Profile evidence_profile(const Value& profile) {
    Object saved = fields(profile);
    for (const char* name : {"profileKind", "sourceBlock", "targetBlock"}) erase(saved, name);  // the old route profile's
    Profile out = codec::from_value<Profile>(merged(codec::encode(Profile{}), object(std::move(saved))), "profile");
    if (out.duration > 0) {  // left-out per-tick flags as a plain program's: no Sneak, no ladder, one normal unit
        const auto n = static_cast<std::size_t>(out.duration);
        if (out.sneak.empty()) out.sneak.assign(n, false);
        if (out.ladder_ticks.empty()) out.ladder_ticks.assign(n + 1, false);
        if (out.generated_units.empty()) out.generated_units = pkc::movement_program(out.duration);
    }
    return out;
}

Value stepping_fixture(const std::string& name) {
    static const std::map<std::string, std::string> files{{"corner_blip", "corner_blip_up"},
                                                          {"corner_blip_up", "corner_blip_up-low"}};
    const auto renamed = files.find(name);
    const Value data = fixture("movement/stepping/" + (renamed == files.end() ? name : renamed->second) + ".json");
    return name == "corner_blip" ? object(with(fields(data), "case", text("corner_blip"))) : data;
}

Program stepping_program(const std::string& name, Scene& scene, bool reachable) {
    const Value data = stepping_fixture(name);
    scene = prepare_scene(key(data, "request"));
    Program program = empty_program(scene.initial, .005);
    const MovementCase kind = codec::from_value<MovementCase>(key(data, "case"), "case");
    std::optional<InteractionGate> gate;
    if (reachable) {
        gate.emplace(scene);
        program.terminal_support = gate->geometry().start_face(scene).name;  // the launch face
    }
    GenerationContext context;
    context.program = std::make_shared<const Program>(program);
    context.state = boundary_state(program);
    context.cases = std::set<MovementCase>{kind};
    context.scene = std::make_shared<const GenerationScene>(scene);
    context.any_start = true;
    context.launch = AnchorScene(scene).launch_of(program);
    if (gate) context.gate = &*gate;
    for (const MovementChoice& c :
         generate_choices(name == "grind" ? MovementType::ceiling : MovementType::stepping, context)) {
        if (std::none_of(c.profile.case_events.begin(), c.profile.case_events.end(),
                         [&](const CaseEvent& e) { return e.movement_case == kind; }))
            continue;
        if (std::optional<Program> appended = append_choice(program, c); appended && in_reach(scene, *appended))
            return *appended;
    }
    throw std::out_of_range("no " + name + " choice");
}

bool envelopes_reach(InteractionGate& gate, const Program& program, const std::string& face, std::int64_t tick,
                     double shift) {
    const auto analysis = gate.analysis(std::make_shared<const Program>(program));
    const Face& reached = gate.geometry().face(face);
    for (std::size_t k = 0; k < reached.cover.size(); ++k) {
        Box region = contact_region(reached, k);
        region[0] += shift;
        region[3] += shift;
        const InteractionQuery query{std::nullopt, reached.name, reached.cover[k], region,
                                     InteractionRole::required_contact, false, std::nullopt,
                                     {{tick, MovementPhase::y}, {tick, MovementPhase::x}, {tick, MovementPhase::z}}};
        if (query_interaction(query, analysis->envelopes, analysis->key).status != InteractionStatus::absent)
            return true;
    }
    return false;
}

bool in_reach(const Scene& scene, const Program& program) {
    InteractionGate screen(scene);
    const auto shared = std::make_shared<const Program>(program);
    const auto analysis = screen.analysis(shared);
    return analysis && !analysis->envelopes.contradiction && !screen.check_program(shared);
}

std::vector<Program> landing_programs(const Scene& scene, MovementType kind, const std::string& goal,
                                      const std::optional<std::set<MovementCase>>& cases) {
    const auto generation_scene = std::make_shared<const GenerationScene>(scene);
    const auto context = [&](const Program& program) {
        GenerationContext c;
        c.program = std::make_shared<const Program>(program);
        c.state = boundary_state(program);
        c.scene = generation_scene;
        c.any_start = true;
        c.launch = AnchorScene(scene).launch_of(program);
        return c;
    };
    const auto landed = [&](const std::optional<Program>& p) {
        return p && p->profile.grounded.back() && p->terminal_support && *p->terminal_support == goal;
    };
    Program root = pkc::empty_program(scene.initial, kVerticalThreshold);
    root.terminal_support = scene.start_block;
    std::vector<Program> result;
    GenerationContext first_context = context(root);
    first_context.cases = cases;
    for (const MovementChoice& choice : generate_choices(kind, first_context)) {
        const std::optional<Program> first = append_choice(root, choice);
        if (!first) continue;
        if (landed(first)) {
            result.push_back(*first);
        } else if (!first->profile.grounded.back()) {
            for (const MovementChoice& c : generate_choices(MovementType::normal, context(*first))) {
                const std::optional<Program> p = append_choice(*first, c);
                if (landed(p)) result.push_back(*p);
            }
        }
    }
    return result;
}

namespace {

std::vector<MovementUnit> units_of(const Array& units) {
    return codec::from_value<std::vector<MovementUnit>>(array(units), "units");
}
Array listed(const std::vector<MovementUnit>& units) {
    Array out;
    for (const MovementUnit& u : units) out.push_back(codec::encode(u));
    return out;
}

}  // namespace

Value merged(const Value& base, const Value& given) {
    if (!is_object(base) || !is_object(given)) return given;
    Object out = fields(base);
    for (const auto& [name, v] : fields(given)) {
        const Value* prior = get(out, name);
        put(out, name, prior ? merged(*prior, v) : v);
    }
    return object(std::move(out));
}

LadderSchedule schedule_of(const Value& schedule) {
    return codec::from_value<LadderSchedule>(merged(codec::encode(LadderSchedule{}), schedule), "schedule");
}

Array ladder_units(const Object& schedule, const Value& region) {
    return listed(pkc::ladder_units(schedule_of(object(schedule)),
                                    is_null(region) ? std::nullopt : std::optional(as_text(region))));
}
Array movement_program(std::int64_t ticks, const Array& events) {
    std::vector<LadderEvent> completed;
    for (const Value& event : events)
        completed.push_back(codec::from_value<LadderEvent>(merged(codec::encode(LadderEvent{}), event), "event"));
    return listed(pkc::movement_program(ticks, completed));
}
UnitMasks compile_units(std::int64_t ticks, const Array& units) { return pkc::compile_units(ticks, units_of(units)); }
Array overlay_program(const Array& units, const Array& templates) {
    return listed(pkc::overlay_program(units_of(units), units_of(templates)));
}
Value shifted_unit(const Value& unit, std::int64_t offset) {
    return codec::encode(pkc::shifted_unit(codec::from_value<MovementUnit>(unit, "unit"), offset));
}
bool exit_matches(const std::string& kind, double y, const Object& region) {
    return pkc::exit_matches(codec::from_value<LadderExitKind>(text(kind), "exitKind"), y,
                             num(at(region, "minY")), num(at(region, "maxY")));
}

}  // namespace pkc::test
