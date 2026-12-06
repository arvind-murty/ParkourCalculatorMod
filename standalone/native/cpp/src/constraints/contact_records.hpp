// Codec description of a floor contact check.
#pragma once

#include "pkc/constraints/contacts.hpp"
#include "../codec.hpp"
#include "../scene/records.hpp"

namespace pkc::codec {

template <>
struct EnumNames<ContactCheckReason> {
    inline static constexpr std::array<std::pair<ContactCheckReason, std::string_view>, 2> values{{
        {ContactCheckReason::earlier_floor, "earlier_floor"},
        {ContactCheckReason::unplanned_stair, "unplanned_stair"}}};
};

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
