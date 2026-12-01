// Codec descriptions of passages and encounter sides.
#pragma once

#include "pkc/constraints/passage.hpp"
#include "../codec.hpp"
#include "../program_records.hpp"

namespace pkc::codec {

PKC_RECORD(SideBound);
PKC_RECORD(EncounterSide);
PKC_RECORD(BlockageCounts);
PKC_RECORD(PhaseReference);
PKC_RECORD(Passage);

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

}  // namespace pkc::codec
