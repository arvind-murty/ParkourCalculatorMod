// The codec descriptions of the anchor adapter's cursors and goal requests (the search state saves them).
#pragma once

#include "pkc/search/anchors/adapter.hpp"
#include "../../codec.hpp"
#include "../event_records.hpp"

namespace pkc::codec {

template <>
struct EnumNames<CorridorKind> {
    inline static constexpr std::array<std::pair<CorridorKind, std::string_view>, 1> values{{
        {CorridorKind::event_guidance, "event_guidance"}}};
};

PKC_RECORD(AnchorCursor);
PKC_RECORD(StageGuide);
PKC_RECORD(EventCorridor);
PKC_RECORD(GoalRequest);

template <class R, class V>
void describe(R& c, V& v, AnchorCursor*) {
    v.req("schema", c.schema);
    v.req("anchorIndex", c.anchor_index);
    v.req("groupEnd", c.group_end);
    v.req("spanStart", c.span_start);
}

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
    v.opt("faces", c.faces);
    v.req("request", c.request);
    v.req("guide", c.guide);
}

template <class R, class V>
void describe(R& r, V& v, GoalRequest*) {
    v.req("schema", r.schema);
    v.req("id", r.id);
    v.req("goal", r.goal);
    v.req("terminal", r.terminal);
    v.req("afterTick", r.after_tick);
}

}  // namespace pkc::codec
