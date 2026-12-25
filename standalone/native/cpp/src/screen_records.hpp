// The field lists of the interaction queries and the program proof, shared by their JSON conversions.
#pragma once

#include "codec.hpp"
#include "envelope_records.hpp"
#include "pkc/screen.hpp"

namespace pkc::codec {

template <>
struct EnumNames<InteractionRole> {
    inline static constexpr std::array<std::pair<InteractionRole, std::string_view>, 3> values{{
        {InteractionRole::required_contact, "required_contact"},
        {InteractionRole::unwanted_contact, "unwanted_contact"},
        {InteractionRole::approach_prerequisite, "approach_prerequisite"}}};
};

template <>
struct EnumNames<InteractionStatus> {
    inline static constexpr std::array<std::pair<InteractionStatus, std::string_view>, 3> values{{
        {InteractionStatus::unknown, "unknown"},
        {InteractionStatus::absent, "absent"},
        {InteractionStatus::not_ruled_out, "not_ruled_out"}}};
};

PKC_RECORD(InteractionWindow);
PKC_RECORD(InteractionQuery);
PKC_RECORD(ProgramProof);

template <class R, class V>
void describe(R& w, V& v, InteractionWindow*) {
    v.req("tick", w.tick);
    v.req("phase", w.phase);
}

template <class R, class V>
void describe(R& q, V& v, InteractionQuery*) {
    v.opt("box", q.box);
    v.opt("face", q.face);
    v.opt("rectangle", q.rectangle);
    v.opt("region", q.region);
    v.req("role", q.role);
    v.opt("interior", q.interior);
    v.opt("owner", q.owner);
    v.req("windows", q.windows);
}

template <class R, class V>
void describe(R& p, V& v, ProgramProof*) {
    v.req("reason", p.reason);
    v.opt("input", p.input);
    v.opt("face", p.face);
    v.opt("relaxation", p.relaxation);
    v.opt("status", p.status);
}

}  // namespace pkc::codec
