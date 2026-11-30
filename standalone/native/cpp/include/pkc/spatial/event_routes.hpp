// The event route domain: its builders (surface groups, the route domain, the event graph) and its program readers and
// cursor (support episodes, the initial and advanced cursor, the observed route), on the domain's JSON (`data`) and
// event graph.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "pkc/scene/scene.hpp"
#include "pkc/spatial/regions.hpp"
#include "pkc/value.hpp"

namespace pkc {

// The surface groups of the support components (coplanar components joined by a positive-area overlap), as
// SurfaceGroup dicts sorted by id.
Value surface_groups(const std::vector<SupportComponent>& supports);

// The route domain of `scene` and `task` as its canonical JSON reads back (sorted keys). `seconds` is the deadline's remaining budget; `registered` names the movement types.
Value build_route_domain(const Scene& scene, const Value& task, std::optional<double> seconds, std::int64_t max_cells,
                         const std::vector<std::string>& registered);

// build_event_graph(data).
Value build_event_graph(const Value& data);

// support_episodes(data, profile, required_owners=...): the profile's landings and named contacts as episodes.
Value support_episodes(const Value& data, const Value& profile, const std::vector<std::string>& required_owners = {});

// initial_cursor(data, roots): the cursor a frame's roots start from.
Value initial_cursor(const Value& data, const Array& roots);

// advance_cursor(data, graph, cursor, request, observed): the cursor after the request's event.
Value advance_cursor(const Value& data, const Value& graph, const Value& cursor, const Value& request,
                     const Value& observed);

// observed_route(data, profile, witness, after=after): a witness's physical evidence.
Value observed_route(const Value& data, const Value& profile, const Value& witness, const Value& after);

}  // namespace pkc
