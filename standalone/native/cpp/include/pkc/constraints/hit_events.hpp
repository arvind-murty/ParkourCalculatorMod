// Selected ceilings on routes, which refuse wall hits.
#pragma once

#include "pkc/scene/route.hpp"
#include "pkc/value.hpp"

namespace pkc {

void validate_hits(Object& route);
struct CompiledHits {
    Array scene_contacts, rows;
};
CompiledHits compile_hits(const Route& route, const std::vector<PlanEvent>& events);

}  // namespace pkc
