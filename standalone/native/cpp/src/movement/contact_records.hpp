// The field lists of contact variants and mixed schedule pools, which the ladder transfer reports carry.
#pragma once

#include "../codec.hpp"
#include "../program_records.hpp"
#include "ladder/schedule_records.hpp"
#include "pkc/movement/contacts.hpp"

namespace pkc::codec {

template <>
struct EnumNames<ContactTermination> {
    inline static constexpr std::array<std::pair<ContactTermination, std::string_view>, 6> values{{
        {ContactTermination::cancelled, "cancelled"},
        {ContactTermination::deadline, "deadline"},
        {ContactTermination::disabled, "disabled"},
        {ContactTermination::exhausted, "exhausted"},
        {ContactTermination::variant_limit, "variant_limit"},
        {ContactTermination::work_limit, "work_limit"}}};
};

PKC_RECORD(ContactVariants);
PKC_RECORD(MixedGeneration);
PKC_RECORD(MixedSchedulePool);

template <class R, class V>
void describe(R& c, V& v, ContactVariants*) {
    v.req("variants", c.variants);
    v.req("attempted", c.attempted);
    v.req("termination", c.termination);
    v.req("complete", c.complete);
    v.req("scope", c.scope);
}

template <class R, class V>
void describe(R& g, V& v, MixedGeneration*) {
    v.req("variants", g.variants);
    v.req("maskWork", g.mask_work);
    v.req("generated", g.generated);
    v.req("unvisitedVariants", g.unvisited_variants);
}

template <class R, class V>
void describe(R& p, V& v, MixedSchedulePool*) {
    v.req("schedules", p.schedules);
    v.req("contacts", p.contacts);
    v.req("contactVariants", p.contact_variants);
    v.opt("generation", p.generation);
}

}  // namespace pkc::codec
