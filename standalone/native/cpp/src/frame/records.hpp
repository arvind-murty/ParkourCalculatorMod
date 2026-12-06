// Codec description of the learned search's frame facts: natural jumps, sweeps and guide points.
#pragma once

#include "pkc/frame/guide_points.hpp"
#include "pkc/frame/natural_jump.hpp"
#include "pkc/frame/sweep.hpp"
#include "../codec.hpp"
#include "../program_records.hpp"
#include "../scene/records.hpp"

namespace pkc::codec {

template <>
struct EnumNames<frame::GuideKind> {
    inline static constexpr std::array<std::pair<frame::GuideKind, std::string_view>, 6> values{{
        {frame::GuideKind::obstacle, "obstacle"}, {frame::GuideKind::support, "support"},
        {frame::GuideKind::ceiling, "ceiling"},   {frame::GuideKind::wall, "wall"},
        {frame::GuideKind::start, "start"},       {frame::GuideKind::unmapped, "unmapped"}}};
};

template <>
struct EnumNames<frame::GuideSide> {
    inline static constexpr std::array<std::pair<frame::GuideSide, std::string_view>, 2> values{{
        {frame::GuideSide::lo, "lo"}, {frame::GuideSide::hi, "hi"}}};
};

template <>
struct EnumNames<frame::SweepTrigger> {
    inline static constexpr std::array<std::pair<frame::SweepTrigger, std::string_view>, 3> values{{
        {frame::SweepTrigger::obstacle, "obstacle"}, {frame::SweepTrigger::landing, "landing"},
        {frame::SweepTrigger::best_fit, "best_fit"}}};
};

PKC_RECORD(frame::JumpStart);
PKC_RECORD(frame::NaturalJump);
PKC_RECORD(frame::SweepHit);
PKC_RECORD(frame::SweepOption);
PKC_RECORD(frame::SweepStop);
PKC_RECORD(frame::SweepSide);
PKC_RECORD(frame::Sweep);
PKC_RECORD(frame::GroundContact);
PKC_RECORD(frame::GuidePoint);
PKC_RECORD(frame::ContactGuide);

template <class R, class V>
void describe(R& s, V& v, frame::JumpStart*) {
    v.req("position", s.position);
    v.req("velocity", s.velocity);
}

template <class R, class V>
void describe(R& j, V& v, frame::NaturalJump*) {
    v.req("fits", j.fits);
    v.req("fit", j.fit);
    v.req("fitTick", j.fit_tick);
    v.req("heading", j.heading);
    v.req("positions", j.positions);
    v.req("velocities", j.velocities);
    v.req("distance", j.distance);
    v.req("miss", j.miss);
}

// An option's hit: the face and its cover rectangle, the tick and axis of the move that hit it and the check's reason
// (the corners stay with the sweep).
template <class R, class V>
void describe(R& h, V& v, frame::SweepHit*) {
    v.req("face", h.face);
    v.opt("rectangle", h.rectangle);
    v.req("tick", h.tick);
    v.req("axis", h.axis);
    v.req("reason", h.reason);
}

template <class R, class V>
void describe(R& o, V& v, frame::SweepOption*) {
    v.req("turn", o.turn);
    v.req("heading", o.heading);
    v.req("fit", o.fit);
    v.req("fitTick", o.fit_tick);
    v.req("distance", o.distance);
    v.req("hit", o.hit);
    v.opt("sceneReason", o.scene_reason);
}

// A stop is its option's fields with its trigger, corner, the face it cleared and the corners its path touched.
template <class R, class V>
void describe(R& s, V& v, frame::SweepStop*) {
    describe(s.option, v, static_cast<frame::SweepOption*>(nullptr));
    v.req("trigger", s.trigger);
    v.req("corner", s.corner);
    v.opt("cleared", s.cleared);
    v.opt("touched", s.touched);
}

template <class R, class V>
void describe(R& s, V& v, frame::SweepSide*) {
    v.req("stops", s.stops);
    v.req("samples", s.samples);
}

template <class R, class V>
void describe(R& s, V& v, frame::Sweep*) {
    v.req("aimed", s.aimed);
    v.req("left", s.left);
    v.req("right", s.right);
}

template <class R, class V>
void describe(R& g, V& v, frame::GroundContact*) {
    v.req("tick", g.tick);
    v.req("region", g.region);
    v.req("face", g.face);
}

template <class R, class V>
void describe(R& p, V& v, frame::GuidePoint*) {
    v.req("tick", p.tick);
    v.req("axis", p.axis);
    v.req("side", p.side);
    v.req("coordinate", p.coordinate);
    v.req("name", p.name);
    v.req("kind", p.kind);
    v.opt("face", p.face);
    v.opt("corners", p.corners);
    v.opt("slack", p.slack);
}

template <class R, class V>
void describe(R& g, V& v, frame::ContactGuide*) {
    v.req("kind", g.kind);
    v.req("tick", g.tick);
    v.req("region", g.region);
    v.req("face", g.face);
    v.req("point", g.point);
}

}  // namespace pkc::codec
