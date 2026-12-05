// The event route domain: its builders (surface groups, the route domain, the event graph) and its program readers and
// cursor (support episodes, the initial and advanced cursor, the observed route).
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "pkc/movement/settings.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/spatial/cells.hpp"
#include "pkc/spatial/passage.hpp"
#include "pkc/spatial/regions.hpp"
#include "pkc/value.hpp"

namespace pkc {

// Coplanar support components joined by a positive-area overlap.
struct SurfaceGroup {
    std::vector<std::string> components;
    std::vector<NumBox> cover;
    Num height;
    std::string id;
    std::vector<std::string> owners;
    std::vector<std::int64_t> solids;
};

// One expanded face of a solid, owned by the last block on the solid.
struct DomainFeature {
    std::int64_t axis = 0;
    NumBox bounds;
    std::string id, owner;
    std::int64_t side = 0, solid_index = 0;
};

struct RouteGeometry {
    std::string context;
    std::vector<std::string> goals;
    std::vector<GeometryRegion> regions;
    std::int64_t schema = 1;
    std::vector<std::string> starts;
    std::vector<SupportComponent> supports;
    std::vector<GeometryTransition> transitions;
};

struct DomainBody {
    Num half_width, height;
};

enum class EnclosureKind { unknown, complete };
enum class RouteEventKind { support_visit, finish };
enum class EpisodeKind { support_visit, named_contact };
// How the domain attaches to what lies outside it: not resolved.
enum class Attachment { unresolved };

struct DomainCoverage {
    NumBox bounds;
    EnclosureKind enclosure = EnclosureKind::unknown;
    EnclosureKind local = EnclosureKind::complete;
    Attachment outside_attachment = Attachment::unresolved;
};

// The route domain: the scene, its geometry graph, surfaces and faces, and the movement settings it was built with.
struct RouteDomain {
    DomainBody body;
    DomainCoverage coverage;
    std::optional<std::string> domain_id;  // the content's geometry key; absent only while it is computed
    std::vector<DomainFeature> features;
    RouteGeometry geometry;
    MovementDomain input_domain;
    std::vector<MovementType> mechanics;
    Scene scene;
    std::int64_t schema = 1;
    std::vector<SurfaceGroup> surfaces;
    Nullable<GoalSpec> task;
};

// A support visit on a surface, or the finish.
struct RouteEvent {
    std::string id;
    RouteEventKind kind = RouteEventKind::support_visit;
    std::optional<std::string> surface;
    std::vector<std::string> attachments;
    std::vector<NumBox> cover;
    GoalSpec goal;
    bool terminal = false;
};

struct EventGraph {
    std::int64_t schema = 1;
    std::string domain_id;
    std::vector<RouteEvent> events;
    std::string backing_context;
    Attachment outside_attachment = Attachment::unresolved;
    std::optional<std::string> id;  // the content's geometry key; absent only while it is computed
};

// Where an episode or passage comes from: observed on the program, the selected model's (a passage), or not placed on
// a known surface.
enum class Observation { observed_program, selected_model, unknown };
// Whether an event route's optional guide is committed (it never is yet), or unknown for a preliminary solve.
enum class GuideCommitment { uncommitted, unknown };
// What a route's or a filter verdict's event check rests on.
enum class EventValidation { exact_node_prior_anchors_only, fixed_model_evidence, preliminary_required_event_omitted };

// A program's landing (support_visit) or named contact (named_contact).
struct SupportEpisode {
    EpisodeKind kind = EpisodeKind::support_visit;
    std::int64_t input = 0;
    std::optional<std::int64_t> tick;
    std::optional<MovementCase> movement_case;
    std::vector<std::string> owners;
    std::vector<std::int64_t> solids;
    std::vector<std::string> surfaces;
    std::optional<CaseEvent> event;  // a named case's own event
    Observation classification = Observation::observed_program;
};

struct ObservedPassage {
    PassageKind kind = PassageKind::passage;
    std::vector<std::vector<std::string>> features;
    std::vector<std::int64_t> gates;
    BlockageCounts resources;
    Observation classification = Observation::observed_program;
    std::array<std::int64_t, 2> window{};
};

// A witness's physical evidence after a tick.
struct ObservedRoute {
    std::vector<SupportEpisode> events;
    std::vector<std::vector<ObservedPassage>> passage_alternatives;
    GuideCommitment optional_guide = GuideCommitment::uncommitted;
    EventValidation validation = EventValidation::fixed_model_evidence;
    std::int64_t after = 0;
};

struct CursorOccurrence {
    std::string event;
    std::int64_t occurrence = 0;
    ObservedRoute observed;
};

// Where a frame's search stands in the domain: the events it has visited and the attachments it continues from. The
// anchor adapter adds its anchor index, group end and span start.
struct EventCursor {
    std::int64_t schema = 1;
    std::string domain_id;
    std::vector<CursorOccurrence> occurrences;
    std::vector<std::string> attachments;
    bool outside_unresolved = true;
    std::optional<std::int64_t> anchor_index, group_end, span_start;
};

// The surface groups of the support components, sorted by id.
std::vector<SurfaceGroup> surface_groups(const std::vector<SupportComponent>& supports);

// The route domain of `scene` and `task`. `seconds` is the deadline's remaining budget; `registered` names the
// movement types.
RouteDomain build_route_domain(const Scene& scene, const Nullable<GoalSpec>& task, std::optional<double> seconds,
                               std::int64_t max_cells, const std::vector<MovementType>& registered);

// Checks the saved schema and content digest, preserving the domain's number kinds.
void check_route_domain(const RouteDomain& domain);

EventGraph build_event_graph(const RouteDomain& data);

// The profile's landings and named contacts as episodes.
std::vector<SupportEpisode> support_episodes(const RouteDomain& data, const Profile& profile,
                                             const std::vector<std::string>& required_owners = {});

// The cursor a frame's roots start from.
EventCursor initial_cursor(const RouteDomain& data, const std::vector<Program>& roots);

// The cursor after an occurrence of the event `event_id`.
EventCursor advance_cursor(const RouteDomain& data, const EventGraph& graph, EventCursor cursor,
                           const std::string& event_id, ObservedRoute observed);

// A witness's physical evidence from tick `after` on.
ObservedRoute observed_route(const RouteDomain& data, const Profile& profile,
                             const std::vector<std::vector<Passage>>& passage_alternatives, std::int64_t after);

Value to_value(const RouteDomain& domain);
Value to_value(const EventGraph& graph);
Value to_value(const EventCursor& cursor);
RouteDomain route_domain_from_value(const Value& value);
EventGraph event_graph_from_value(const Value& value);
EventCursor event_cursor_from_value(const Value& value);

}  // namespace pkc
