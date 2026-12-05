// Codec descriptions of passages and encounter sides.
#pragma once

#include "pkc/spatial/passage.hpp"
#include "../codec.hpp"
#include "../program_records.hpp"

namespace pkc::codec {

template <>
struct EnumNames<PassageKind> {
    inline static constexpr std::array<std::pair<PassageKind, std::string_view>, 5> values{{
        {PassageKind::cross_neo, "cross_neo"},
        {PassageKind::long_neo, "long_neo"},
        {PassageKind::passage, "passage"},
        {PassageKind::vertical_passage, "vertical_passage"},
        {PassageKind::wide_neo, "wide_neo"}}};
};

template <>
struct EnumNames<EncounterAxis> {
    inline static constexpr std::array<std::pair<EncounterAxis, std::string_view>, 4> values{{
        {EncounterAxis::x, "X"}, {EncounterAxis::xz, "XZ"}, {EncounterAxis::y, "Y"}, {EncounterAxis::z, "Z"}}};
};

PKC_RECORD(SideBound);
PKC_RECORD(EncounterSide);
PKC_RECORD(BlockageCounts);
PKC_RECORD(PhaseReference);
PKC_RECORD(Passage);
PKC_RECORD(GateEvent);
PKC_RECORD(BlockageUsage);

template <class R, class V>
void describe(R& b, V& v, SideBound*) {
    v.req("axis", b.axis);
    v.req("direction", b.direction);
    v.req("plane", b.plane);
    v.req("owners", b.owners);
}

template <class R, class V>
void describe(R& s, V& v, EncounterSide*) {
    v.req("key", s.key);
    v.req("bounds", s.bounds);
    v.req("owners", s.owners);
    v.req("region", s.region);
    v.req("axis", s.axis);
    v.req("direction", s.direction);
    v.req("plane", s.plane);
}

template <class R, class V>
void describe(R& c, V& v, BlockageCounts*) {
    v.req("horizontal", c.horizontal);
    v.req("vertical", c.vertical);
    v.req("total", c.total);
}

template <class R, class V>
void describe(R& p, V& v, PhaseReference*) {
    v.req("leg", p.leg);
    v.req("offset", p.offset);
    v.req("phase", p.phase);
}

template <class R, class V>
void describe(R& p, V& v, Passage*) {
    v.req("leg", p.leg);
    v.req("clusterId", p.cluster_id);
    v.req("members", p.members);
    v.req("blockId", p.block_id);
    v.req("segment", p.segment);
    v.req("faces", p.faces);
    v.req("gates", p.gates);
    v.req("switchPhases", p.switch_phases);
    v.req("phaseSpans", p.phase_spans);
    v.req("entryFaces", p.entry_faces);
    v.req("exitFaces", p.exit_faces);
    v.req("kind", p.kind);
    v.req("blockageCounts", p.blockage_counts);
    v.req("blockageCount", p.blockage_count);
    v.opt("phaseReferences", p.phase_references);
}

template <class R, class V>
void describe(R& g, V& v, GateEvent*) {
    v.req("blockId", g.block_id);
    v.req("leg", g.leg);
    v.req("firstState", g.first_state);
    v.req("secondState", g.second_state);
    v.req("phase", g.phase);
    v.req("type", g.type);
    v.req("kind", g.kind);
}

template <class R, class V>
void describe(R& u, V& v, BlockageUsage*) {
    v.req("blockId", u.block_id);
    v.req("horizontal", u.horizontal);
    v.req("vertical", u.vertical);
    v.req("total", u.total);
}

}  // namespace pkc::codec
