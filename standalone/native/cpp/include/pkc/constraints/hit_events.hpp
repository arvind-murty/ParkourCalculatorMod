// Selected ceilings on routes, which refuse wall hits.
#pragma once

#include "pkc/scene/route.hpp"
#include "pkc/value.hpp"

namespace pkc {

void validate_hits(Object& route);
struct CompiledHits {
    std::vector<SceneContact> scene_contacts;
    std::vector<ConstraintRow> rows;
};
CompiledHits compile_hits(const Route& route, const std::vector<PlanEvent>& events);

}  // namespace pkc
