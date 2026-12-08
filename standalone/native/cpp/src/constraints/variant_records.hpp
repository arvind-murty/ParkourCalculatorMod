// Codec descriptions of the emitted variants and their decisions.
#pragma once

#include "pkc/constraints/variants.hpp"
#include "../codec.hpp"
#include "../program_records.hpp"
#include "../spatial/passage_records.hpp"

namespace pkc::codec {

template <>
struct EnumNames<BranchKind> {
    inline static constexpr std::array<std::pair<BranchKind, std::string_view>, 4> values{{
        {BranchKind::contact, "contact"},
        {BranchKind::face, "face"},
        {BranchKind::region, "region"},
        {BranchKind::walk_off, "walk_off"}}};
};

template <>
struct EnumNames<WayPastKind> {
    inline static constexpr std::array<std::pair<WayPastKind, std::string_view>, 3> values{{
        {WayPastKind::corner, "corner"}, {WayPastKind::over, "over"}, {WayPastKind::under, "under"}}};
};

PKC_RECORD(WayPastFamily);
PKC_RECORD(BranchChoice);
PKC_RECORD(Variant);

template <class R, class V>
void describe(R& f, V& v, WayPastFamily*) {
    v.req("kind", f.kind);
    v.req("side", f.side);
    v.opt("direction", f.direction);
    v.opt("ordinal", f.ordinal);
}

template <class R, class V>
void describe(R& b, V& v, BranchChoice*) {
    v.req("kind", b.kind);
    v.opt("faces", b.faces);
    v.opt("begin", b.begin);
    v.opt("end", b.end);
    v.opt("sides", b.sides);
    v.opt("family", b.family);
    v.opt("face", b.face);
    v.opt("offset", b.offset);
    v.opt("rows", b.rows);
}

template <class R, class V>
void describe(R& x, V& v, Variant*) {
    v.req("rows", x.rows);
    v.req("selectedPassages", x.selected_passages);
    v.req("semanticObservations", x.semantic_observations);
    v.req("score", x.score);
    v.req("family", x.family);
    v.req("switches", x.switches);
    v.req("forward", x.forward);
    v.req("branchChoices", x.branch_choices);
    v.req("branchKey", x.branch_key);
    v.req("reserve", x.reserve);
    v.req("turned", x.turned);
    v.req("hitRows", x.hit_rows);
}

}  // namespace pkc::codec
