// The field lists of the ladder regions, climb walls and faces, shared by their JSON conversions.
#pragma once

#include "../codec.hpp"
#include "../program_records.hpp"
#include "pkc/scene/ladders.hpp"

namespace pkc::codec {

PKC_RECORD(LadderRegion);
PKC_RECORD(WallPart);
PKC_RECORD(ClimbWall);
PKC_RECORD(LadderFace);

template <class R, class V>
void describe(R& r, V& v, LadderRegion*) {
    v.req("id", r.id);
    v.req("x", r.x);
    v.req("z", r.z);
    v.req("minY", r.min_y);
    v.req("maxY", r.max_y);
    v.opt("maxX", r.max_x);
    v.opt("maxZ", r.max_z);
    v.opt("volumes", r.volumes);
}

template <class R, class V>
void describe(R& p, V& v, WallPart*) {
    v.req("solidIndex", p.solid_index);
    v.req("box", p.box);
}

template <class R, class V>
void describe(R& w, V& v, ClimbWall*) {
    v.opt("mode", w.mode);
    v.req("axis", w.axis);
    v.req("direction", w.direction);
    v.req("plane", w.plane);
    v.req("parts", w.parts);
}

template <class R, class V>
void describe(R& f, V& v, LadderFace*) {
    v.opt("family", f.family);
    v.opt("channel", f.channel);
    v.req("axis", f.axis);
    v.req("direction", f.direction);
    v.req("plane", f.plane);
}

}  // namespace pkc::codec
