// The codec descriptions of the geometry graph's records, shared by the regions and the route domain.
#pragma once

#include "pkc/spatial/regions.hpp"
#include "../codec.hpp"
#include "../program_records.hpp"

namespace pkc::codec {

template <>
struct EnumNames<GeometryRegionKind> {
    inline static constexpr std::array<std::pair<GeometryRegionKind, std::string_view>, 2> values{{
        {GeometryRegionKind::air_volume, "air_volume"}, {GeometryRegionKind::support_surface, "support_surface"}}};
};

template <>
struct EnumNames<GeometryTransitionKind> {
    inline static constexpr std::array<std::pair<GeometryTransitionKind, std::string_view>, 3> values{{
        {GeometryTransitionKind::open_portal, "open_portal"},
        {GeometryTransitionKind::support_arrival, "support_arrival"},
        {GeometryTransitionKind::support_departure, "support_departure"}}};
};

template <>
struct EnumNames<GoalKind> {
    inline static constexpr std::array<std::pair<GoalKind, std::string_view>, 1> values{{
        {GoalKind::landing, "landing"}}};
};

PKC_RECORD(SupportComponent);
PKC_RECORD(GeometryRegion);
PKC_RECORD(GeometryTransition);

template <class R, class V>
void describe(R& s, V& v, SupportComponent*) {
    v.req("key", s.key);
    v.req("owner", s.owner);
    v.req("height", s.height);
    v.req("cover", s.cover);
    v.req("cells", s.cells);
    v.req("solids", s.solids);
    v.req("patches", s.patches);
}

template <class R, class V>
void describe(R& r, V& v, GeometryRegion*) {
    v.req("key", r.key);
    v.req("kind", r.kind);
    v.req("cover", r.cover);
    v.req("cells", r.cells);
    v.req("owners", r.owners);
    v.req("solids", r.solids);
    v.req("transit_key", r.transit_key);
}

template <class R, class V>
void describe(R& t, V& v, GeometryTransition*) {
    v.req("key", t.key);
    v.req("source", t.source);
    v.req("target", t.target);
    v.req("kind", t.kind);
    v.req("cover", t.cover);
    v.req("portals", t.portals);
    v.req("patches", t.patches);
    v.req("movement_families", t.movement_families);
    v.req("capability", t.capability);
    v.req("evidence", t.evidence);
}

PKC_RECORD(GoalSpec);

template <class R, class V>
void describe(R& g, V& v, GoalSpec*) {
    v.req("kind", g.kind);
    v.req("block", g.block);
    v.opt("blocks", g.blocks);
    v.opt("surface", g.surface);
}

}  // namespace pkc::codec
