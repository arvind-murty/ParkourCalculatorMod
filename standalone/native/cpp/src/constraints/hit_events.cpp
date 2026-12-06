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

void validate_ceiling_events(const std::vector<CeilingEvent>& ceilings, std::int64_t duration, bool shared_movement) {
    for (const CeilingEvent& c : ceilings) {
        if (c.offset < 0 || c.offset > duration - 2) fail("ceiling input offset is out of range");
        if (c.boxes.empty() || c.regions.empty()) fail("A ceiling needs its member boxes and regions");
        for (const Box& box : c.boxes) {
            if (c.plane != box[1] - f32(1.8))
                fail("Ceiling plane must match the actual underside");
            for (int i = 0; i < 3; ++i)
                if (box[i] >= box[i + 3]) fail("Invalid ceiling box");
        }
        if (!shared_movement) fail("Selected ceilings require shared movement compilation");
    }
}

CompiledHits compile_hits(const Route& route) {
    CompiledHits out;
    for (const CeilingEvent& ceiling : route.ceiling_events) {
        const std::int64_t tick = ceiling.offset;
        SceneContact& scene = out.scene_contacts.emplace_back();
        scene.state = tick + 1;
        scene.axis = 1;
        scene.plane = ceiling.plane;
        scene.direction = 1;
        scene.boxes = ceiling.boxes;
        scene.regions = ceiling.regions;
        for (auto& row : finite_rows(1, bounding_region(ceiling.regions), tick)) out.rows.push_back(std::move(row));
        if (ceiling.avoid_before)
            out.rows.insert(out.rows.end(), ceiling.avoid_before->begin(), ceiling.avoid_before->end());
    }
    return out;
}

}  // namespace pkc
