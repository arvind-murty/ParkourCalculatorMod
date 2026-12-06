// Codec description of the scene's face table.
#pragma once

#include "pkc/spatial/surfaces.hpp"
#include "../codec.hpp"

namespace pkc::codec {

PKC_RECORD(Face);

// Written for reports and the table's id only. Members (solid indices) stay out: a face's name already joins its
// blocks' ids, and nothing after the table is built reads blocks.
template <class R, class V>
void describe(R& f, V& v, Face*) {
    v.req("name", f.name);
    v.req("id", f.id);
    v.req("axis", f.axis);
    v.req("sign", f.sign);
    v.req("plane", f.plane);
    v.req("cover", f.cover);
    v.req("regions", f.regions);
    v.req("closed", f.closed);
}

}  // namespace pkc::codec
