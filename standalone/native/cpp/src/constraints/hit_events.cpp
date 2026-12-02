// Route ceiling events: the wall-hit refusal, their validation and compiled rows.
#include "pkc/constraints/hit_events.hpp"

#include "../schema.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/program.hpp"
#include "pkc/vertical.hpp"

namespace pkc {

void validate_hits(Object& route) {
    const Value& hits = get_or_insert(route, "hitEvents", array({}));
    if (!is_list(hits)) fail("hitEvents must be a list");
    if (!items(hits).empty())
        throw Unsupported("a route with wall hits is not supported (deprecated; see "
                          "docs/design/ROUTE_EVENT_EVALUATION.md)");
    erase(route, "hitEvents");
    get_or_insert(route, "ceilingEvents", array({}));
}

void validate_ceiling_events(const std::vector<CeilingEvent>& ceilings, const std::vector<std::int64_t>& airtimes,
                             bool shared_movement) {
    for (const CeilingEvent& c : ceilings) {
        if (c.leg < 0 || c.leg >= static_cast<std::int64_t>(airtimes.size())) fail("ceiling leg is out of range");
        if (c.offset < 0 || c.offset > airtimes[static_cast<std::size_t>(c.leg)] - 2)
            fail("ceiling input offset is out of range");
        if (c.boxes.empty() || c.regions.empty()) fail("A ceiling needs its member boxes and regions");
        for (const Box& box : c.boxes) {
            if (c.plane.value != sub(box[1], flt(f32(1.8))).value)
                fail("Ceiling plane must match the actual underside");
            for (int i = 0; i < 3; ++i)
                if (box[i].value >= box[i + 3].value) fail("Invalid ceiling box");
        }
        if (!shared_movement) fail("Selected ceilings require shared movement compilation");
    }
}

CompiledHits compile_hits(const Route& route, const std::vector<PlanEvent>& events) {
    CompiledHits out;
    for (const CeilingEvent& ceiling : route.ceiling_events) {
        if (ceiling.leg >= static_cast<std::int64_t>(events.size()) || !events[ceiling.leg].landing.value) continue;
        const std::int64_t jump = events[ceiling.leg].jump;
        const std::int64_t tick = jump + ceiling.offset;
        SceneContact& scene = out.scene_contacts.emplace_back();
        scene.state = tick + 1;
        scene.axis = 1;
        scene.plane = ceiling.plane;
        scene.direction = 1;
        scene.boxes = ceiling.boxes;
        scene.regions = ceiling.regions;
        for (auto& row : finite_rows(1, bounding_region(ceiling.regions), tick)) out.rows.push_back(std::move(row));
        if (ceiling.avoid_before)
            for (ConstraintRow choice : *ceiling.avoid_before) {
                *choice.t1 += jump;
                out.rows.push_back(std::move(choice));
            }
    }
    return out;
}

}  // namespace pkc
