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
        {BranchKind::cluster, "cluster"},
        {BranchKind::region, "region"},
        {BranchKind::walk_off, "walk_off"},
        {BranchKind::contact, "contact"}}};
};

PKC_RECORD(BranchChoice);
PKC_RECORD(Variant);

template <class R, class V>
void describe(R& b, V& v, BranchChoice*) {
    v.req("kind", b.kind);
    v.opt("clusterId", b.cluster_id);
    v.opt("begin", b.begin);
    v.opt("end", b.end);
    v.opt("sides", b.sides);
    v.opt("surface", b.surface);
    v.opt("solids", b.solids);
    v.opt("solid", b.solid);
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
    v.req("branchChoices", x.branch_choices);
    v.req("branchKey", x.branch_key);
}

}  // namespace pkc::codec
