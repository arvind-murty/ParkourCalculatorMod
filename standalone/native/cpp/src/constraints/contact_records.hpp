// Codec description of a floor contact check.
#pragma once

#include "pkc/constraints/contacts.hpp"
#include "../codec.hpp"
#include "../scene/records.hpp"

namespace pkc::codec {

PKC_RECORD(ContactCheck);

template <class R, class V>
void describe(R& c, V& v, ContactCheck*) {
    v.req("leg", c.leg);
    v.req("offset", c.offset);
    v.req("block", c.block);
    v.req("region", c.region);
    v.req("reason", c.reason);
}

}  // namespace pkc::codec
