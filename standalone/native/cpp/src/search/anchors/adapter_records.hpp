// The codec descriptions of the anchor adapter's goal requests (the search state saves them).
#pragma once

#include "pkc/search/anchors/adapter.hpp"
#include "../../codec.hpp"

namespace pkc::codec {

template <>
struct EnumNames<CorridorKind> {
    inline static constexpr std::array<std::pair<CorridorKind, std::string_view>, 1> values{{
        {CorridorKind::event_guidance, "event_guidance"}}};
};

PKC_RECORD(GoalConnector);
PKC_RECORD(StageGuide);
PKC_RECORD(EventCorridor);

template <class R, class V>
void describe(R& g, V& v, StageGuide*) {
    v.req("version", g.version);
    v.req("id", g.id);
    v.req("points", g.points);
    v.req("target", g.target);
    v.req("hardConstraints", g.hard_constraints);
}

template <class R, class V>
void describe(R& c, V& v, EventCorridor*) {
    v.req("kind", c.kind);
    v.req("schema", c.schema);
    v.req("domainId", c.domain_id);
    v.req("request", c.request);
    v.req("guide", c.guide);
}
PKC_RECORD(GoalRequest);

template <class R, class V>
void describe(R& c, V& v, GoalConnector*) {
    v.req("entry", c.entry);
    v.req("exit", c.exit);
}

template <class R, class V>
void describe(R& r, V& v, GoalRequest*) {
    v.req("schema", r.schema);
    v.req("id", r.id);
    v.req("event", r.event);
    v.req("goal", r.goal);
    v.req("terminal", r.terminal);
    v.req("afterTick", r.after_tick);
    v.req("connector", r.connector);
    v.opt("localSetupAlias", r.local_setup_alias);
}

}  // namespace pkc::codec
