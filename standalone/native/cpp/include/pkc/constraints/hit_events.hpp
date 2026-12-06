// Selected ceilings on routes, which refuse wall hits.
#pragma once

#include "pkc/scene/route.hpp"
#include "pkc/value.hpp"

namespace pkc {

// Refuses a route request's wall hits and defaults its ceiling events to none.
void validate_hits(Object& route);
// Checks a prepared route's selected ceilings against its program's duration.
void validate_ceiling_events(const std::vector<CeilingEvent>& ceilings, std::int64_t duration, bool shared_movement);
struct CompiledHits {
    std::vector<SceneContact> scene_contacts;
    std::vector<ConstraintRow> rows;
};
CompiledHits compile_hits(const Route& route);

}  // namespace pkc
