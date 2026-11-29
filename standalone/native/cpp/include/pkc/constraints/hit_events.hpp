// Selected ceilings on routes, which refuse wall hits: constraints/hit_events.py.
#pragma once

#include "pkc/value.hpp"

namespace pkc {

void validate_hits(Object& route);
struct CompiledHits {
    Array scene_contacts, rows;
};
CompiledHits compile_hits(const Object& route, const Array& events);

}  // namespace pkc
