// Goal specs and keys, landing checks and landing prefixes.
#include "pkc/search/goals.hpp"

#include <cmath>
#include <set>

#include "../schema.hpp"
#include "../spatial/event_route_records.hpp"
#include "anchors/adapter_records.hpp"
#include "pkc/canonical.hpp"

namespace pkc {
namespace {

bool holds(const std::vector<Box>& boxes, const Box& box) {  // `box` is one of `boxes`
    for (const auto& b : boxes) {
        bool equal = true;
        for (std::size_t k = 0; k < 6; ++k) equal = equal && b[k].value == box[k].value;
        if (equal) return true;
    }
    return false;
}

}  // namespace

GoalSpec goal_spec(const Scene& scene, const Value& spec_value) {
    const Value spec = is_truthy(spec_value) ? spec_value
                                             : object({{"kind", text("landing")}, {"block", text(scene.goal_block)}});
    const Object& s = fields(spec);
    const Value* kind = get(s, "kind");
    if (!kind || !json_equal(*kind, text("landing"))) fail("A task goal is a landing on a scene block");
    Array ids;
    for (const Support& b : scene.blocks) ids.push_back(text(b.id));
    for (const auto& [k, v] : s)
        if (k != "kind" && k != "block" && k != "blocks" && k != "surface") fail("Landing comparison requires a scene block");
    const Value block = get_or_null(s, "block");
    if (!contains(ids, block)) fail("Landing comparison requires a scene block");
    if (const Value* blocks = get(s, "blocks")) {
        bool valid = is_list(*blocks) && !items(*blocks).empty() && contains(items(*blocks), block);
        if (valid)
            for (const auto& b : items(*blocks)) valid = valid && contains(ids, b);
        if (!valid) fail("Landing surface requires its physical support alternatives");
    }
    return codec::from_value<GoalSpec>(spec, "goal");
}

std::string goal_key(const Scene& scene, const GoalSpec& spec, const EventCorridor& corridor) {
    const Value key = object(
        {{"goal", codec::encode(spec)}, {"route", codec::encode(corridor)}, {"initial", to_value(scene.initial)}});
    return dumps(key, true, false);
}

bool landing_satisfied(const Scene& scene, const std::string& block_id, const VerticalCheck& vertical) {
    const Support& block = support_named(scene, block_id);
    return vertical.on_ground.back() && std::fabs(vertical.y.back().value - block.top.value) <= 1e-7;
}

std::vector<LandingPrefix> landing_prefixes(const Scene& scene, const Program& program, const std::string& block_id,
                                            bool reuse_full) {
    const Support& block = support_named(scene, block_id);
    const Box& box = scene.collision_scene.value().solids.at(block.solid_index.value());
    const double top = block.top.value;
    const Profile& p = program.profile;
    const bool supported = program.terminal_support.value && *program.terminal_support.value == block_id;
    std::set<std::int64_t> times;
    for (const auto& e : p.contact_events)
        if (e.boxes && holds(*e.boxes, box) && e.axis == Axis::y && e.direction == -1) times.insert(e.offset + 1);
    for (const auto& e : p.case_events)
        if (holds(e.boxes, box) &&
            (e.movement_case == MovementCase::normal_step || e.movement_case == MovementCase::blip))
            times.insert(e.input + 1);
    if (supported) times.insert(p.duration);
    std::vector<LandingPrefix> out;
    for (auto tick : times) {
        if (!(0 < tick && tick <= p.duration) || !p.grounded[tick] || std::fabs(p.position[tick].value - top) > 1e-7) continue;
        const bool reused = reuse_full && tick == p.duration && supported;
        LandingPrefix candidate{reused ? program : truncate_program(program, tick), reused};
        candidate.program.terminal_support.value = block_id;
        bool step = false, landing = false;
        for (const auto& e : p.contact_events)
            if (e.boxes && holds(*e.boxes, box) && e.offset == tick - 1 && e.axis == Axis::y && e.direction == -1) landing = true;
        for (const auto& e : p.case_events)
            if (holds(e.boxes, box) && e.input == tick - 1 &&
                (e.movement_case == MovementCase::normal_step || e.movement_case == MovementCase::blip))
                step = true;
        if (step) {
            candidate.program.profile.landing_phase = LandingPhase::post;
        } else if (landing) {
            candidate.program.profile.landing_phase = LandingPhase::pre;
        }
        out.push_back(std::move(candidate));
    }
    return out;
}

}  // namespace pkc
