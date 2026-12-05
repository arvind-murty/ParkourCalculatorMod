// The codec descriptions of the route domain, event graph and cursor (the search state saves the cursor).
#pragma once

#include "pkc/spatial/event_routes.hpp"
#include "../codec.hpp"
#include "../program_records.hpp"
#include "../movement/settings_records.hpp"
#include "../scene/records.hpp"
#include "passage_records.hpp"
#include "region_records.hpp"

namespace pkc::codec {

template <>
struct EnumNames<EnclosureKind> {
    inline static constexpr std::array<std::pair<EnclosureKind, std::string_view>, 2> values{{
        {EnclosureKind::unknown, "unknown"}, {EnclosureKind::complete, "complete"}}};
};

template <>
struct EnumNames<RouteEventKind> {
    inline static constexpr std::array<std::pair<RouteEventKind, std::string_view>, 2> values{{
        {RouteEventKind::support_visit, "support_visit"}, {RouteEventKind::finish, "finish"}}};
};

template <>
struct EnumNames<EpisodeKind> {
    inline static constexpr std::array<std::pair<EpisodeKind, std::string_view>, 2> values{{
        {EpisodeKind::support_visit, "support_visit"}, {EpisodeKind::named_contact, "named_contact"}}};
};

template <>
struct EnumNames<Observation> {
    inline static constexpr std::array<std::pair<Observation, std::string_view>, 3> values{{
        {Observation::observed_program, "observed_program"},
        {Observation::selected_model, "selected_model"},
        {Observation::unknown, "unknown"}}};
};

template <>
struct EnumNames<Attachment> {
    inline static constexpr std::array<std::pair<Attachment, std::string_view>, 1> values{{
        {Attachment::unresolved, "unresolved"}}};
};

template <>
struct EnumNames<GuideCommitment> {
    inline static constexpr std::array<std::pair<GuideCommitment, std::string_view>, 2> values{{
        {GuideCommitment::uncommitted, "uncommitted"}, {GuideCommitment::unknown, "unknown"}}};
};

template <>
struct EnumNames<EventValidation> {
    inline static constexpr std::array<std::pair<EventValidation, std::string_view>, 3> values{{
        {EventValidation::exact_node_prior_anchors_only, "exact_node_prior_anchors_only"},
        {EventValidation::fixed_model_evidence, "fixed_model_evidence"},
        {EventValidation::preliminary_required_event_omitted, "preliminary_required_event_omitted"}}};
};

PKC_RECORD(SurfaceGroup);
PKC_RECORD(DomainFeature);
PKC_RECORD(RouteGeometry);
PKC_RECORD(DomainBody);
PKC_RECORD(DomainCoverage);
PKC_RECORD(RouteDomain);
PKC_RECORD(RouteEvent);
PKC_RECORD(EventGraph);
PKC_RECORD(SupportEpisode);
PKC_RECORD(ObservedPassage);
PKC_RECORD(ObservedRoute);
PKC_RECORD(CursorOccurrence);
PKC_RECORD(EventCursor);
PKC_MEMOIZED(EventCursor);

template <class R, class V>
void describe(R& s, V& v, SurfaceGroup*) {
    v.req("components", s.components);
    v.req("cover", s.cover);
    v.req("height", s.height);
    v.req("id", s.id);
    v.req("owners", s.owners);
    v.req("solids", s.solids);
}

template <class R, class V>
void describe(R& f, V& v, DomainFeature*) {
    v.req("axis", f.axis);
    v.req("bounds", f.bounds);
    v.req("id", f.id);
    v.req("owner", f.owner);
    v.req("side", f.side);
    v.req("solidIndex", f.solid_index);
}

template <class R, class V>
void describe(R& g, V& v, RouteGeometry*) {
    v.req("context", g.context);
    v.req("goals", g.goals);
    v.req("regions", g.regions);
    v.req("schema", g.schema);
    v.req("starts", g.starts);
    v.req("supports", g.supports);
    v.req("transitions", g.transitions);
}

template <class R, class V>
void describe(R& b, V& v, DomainBody*) {
    v.req("halfWidth", b.half_width);
    v.req("height", b.height);
}

template <class R, class V>
void describe(R& c, V& v, DomainCoverage*) {
    v.req("bounds", c.bounds);
    v.req("enclosure", c.enclosure);
    v.req("local", c.local);
    v.req("outsideAttachment", c.outside_attachment);
}

template <class R, class V>
void describe(R& d, V& v, RouteDomain*) {
    v.req("body", d.body);
    v.req("coverage", d.coverage);
    v.opt("domainId", d.domain_id);
    v.req("features", d.features);
    v.req("geometry", d.geometry);
    v.req("inputDomain", d.input_domain);
    v.req("mechanics", d.mechanics);
    v.req("scene", d.scene);
    v.req("schema", d.schema);
    v.req("surfaces", d.surfaces);
    v.req("task", d.task);
}

template <class R, class V>
void describe(R& e, V& v, RouteEvent*) {
    v.req("id", e.id);
    v.req("kind", e.kind);
    v.opt("surface", e.surface);
    v.req("attachments", e.attachments);
    v.req("cover", e.cover);
    v.req("goal", e.goal);
    v.req("terminal", e.terminal);
}

template <class R, class V>
void describe(R& g, V& v, EventGraph*) {
    v.req("schema", g.schema);
    v.req("domainId", g.domain_id);
    v.req("events", g.events);
    v.req("backingContext", g.backing_context);
    v.req("outsideAttachment", g.outside_attachment);
    v.opt("id", g.id);
}

template <class R, class V>
void describe(R& e, V& v, SupportEpisode*) {
    v.req("kind", e.kind);
    v.req("input", e.input);
    v.opt("tick", e.tick);
    v.opt("case", e.movement_case);
    v.req("owners", e.owners);
    v.req("solids", e.solids);
    v.req("surfaces", e.surfaces);
    v.opt("event", e.event);
    v.req("classification", e.classification);
}

template <class R, class V>
void describe(R& p, V& v, ObservedPassage*) {
    v.req("kind", p.kind);
    v.req("features", p.features);
    v.req("gates", p.gates);
    v.req("resources", p.resources);
    v.req("classification", p.classification);
    v.req("window", p.window);
}

template <class R, class V>
void describe(R& o, V& v, ObservedRoute*) {
    v.req("events", o.events);
    v.req("passageAlternatives", o.passage_alternatives);
    v.req("optionalGuide", o.optional_guide);
    v.req("validation", o.validation);
    v.req("after", o.after);
}

template <class R, class V>
void describe(R& o, V& v, CursorOccurrence*) {
    v.req("event", o.event);
    v.req("occurrence", o.occurrence);
    v.req("observed", o.observed);
}

template <class R, class V>
void describe(R& c, V& v, EventCursor*) {
    v.req("schema", c.schema);
    v.req("domainId", c.domain_id);
    v.req("occurrences", c.occurrences);
    v.req("attachments", c.attachments);
    v.req("outsideUnresolved", c.outside_unresolved);
    v.opt("anchorIndex", c.anchor_index);
    v.opt("groupEnd", c.group_end);
    v.opt("spanStart", c.span_start);
}

}  // namespace pkc::codec
