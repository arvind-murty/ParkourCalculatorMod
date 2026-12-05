// ConstraintVariants' saved frontier, typed: the state shared with the encounter covers that extend it.
#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "pkc/constraints/variants.hpp"
#include "pkc/ordered_map.hpp"
#include "pkc/value.hpp"
#include "../codec.hpp"
#include "../envelope_records.hpp"
#include "../program_records.hpp"
#include "contact_records.hpp"
#include "../spatial/passage_records.hpp"
#include "variant_records.hpp"

namespace pkc {

// The faces an encounter can touch at one movement phase (3 * tick + Y/X/Z), each with its rows and cost.
struct EncounterPhase {
    std::int64_t at = 0;
    OrderedMap<std::vector<ConstraintRow>> options;  // by side index
    OrderedMap<double> costs;
};

struct RequiredStates {
    std::vector<std::int64_t> x, z;
};

struct CheckIdentity {
    std::int64_t solid = 0, offset = 0;
};

enum class VariantRole { contact_region, walk_off };

// One item a variant picks an option for, flat as the saved state keeps it: a contact region, walk-off or contact
// check (with `rows`, its fixed options, once prepared), or an obstacle cluster's encounter on a stretch.
struct VariantItem {
    std::optional<ContactCheck> contact_check;  // an unprepared contact check
    std::optional<CheckIdentity> identity;
    std::optional<std::vector<std::vector<ConstraintRow>>> rows;
    std::optional<VariantRole> role;  // contact_region or walk_off
    std::optional<std::string> surface;
    std::optional<std::vector<std::int64_t>> solids;
    // An encounter: the cluster and the stretch begin..end it sweeps.
    std::optional<std::int64_t> cluster_id;
    std::optional<std::vector<std::int64_t>> basis, members;
    std::optional<std::vector<std::string>> names;
    std::optional<std::int64_t> begin, end;
    std::optional<std::string> owner;
    std::optional<std::int64_t> offset;
    // A prepared encounter (prepare_encounter).
    std::optional<std::vector<EncounterSide>> sides;
    std::optional<std::vector<EncounterPhase>> phases;
    std::optional<std::vector<std::array<std::int64_t, 2>>> vertical_clear;  // [phase, vertical side]
    std::optional<std::vector<std::tuple<std::int64_t, std::vector<std::int64_t>>>> covered_phases;  // [phase, sides]
    std::optional<std::vector<std::int64_t>> uncertain;
    std::optional<std::vector<std::array<std::int64_t, 2>>> excluded_faces;  // [phase, side]
    std::optional<std::vector<std::int64_t>> entry_faces, exit_faces;
    std::optional<RequiredStates> required;
    std::optional<std::vector<std::tuple<std::int64_t, MovementPhase>>> possible_phases;  // [tick, phase]
    std::optional<std::vector<double>> suffix_cost;
};

// An item's option: its rows, and for an encounter the passage they describe.
struct VariantOption {
    std::vector<ConstraintRow> rows;
    std::optional<Passage> passage;
};

// One partial side walk of an encounter cover (encounter_option's pending entries).
struct EncounterWalk {
    std::int64_t at = 0;
    std::vector<ConstraintRow> rows;
    std::vector<std::int64_t> history;
    std::vector<std::array<std::int64_t, 3>> spans;  // [first phase, last phase, side index]
};

// A node's option cursor: {index} for an item with rows, else an encounter cover's walk.
struct VariantCursor {
    std::optional<std::vector<EncounterWalk>> pending;
    std::optional<std::vector<std::string>> seen, completed;
    std::optional<std::vector<std::vector<ConstraintRow>>> covers;  // completed rows lists
    std::optional<std::int64_t> index;
};

// The option a node chose for an item: an encounter's side keys and switch ticks, else its rows' effective key, with
// the decision the branch records when it has one.
struct VariantChoice {
    std::int64_t item = 0;
    std::optional<std::vector<SideKey>> sides;
    std::optional<std::vector<std::int64_t>> switches;
    std::optional<std::string> key;
    std::optional<BranchChoice> branch;
};

struct VariantNode {
    std::int64_t item = 0;
    std::optional<std::vector<std::int64_t>> remaining;
    std::vector<ConstraintRow> rows;
    std::vector<Passage> passages;
    std::vector<VariantChoice> choices;
    std::optional<std::int64_t> chosen_item;
    std::optional<VariantItem> prepared;
    std::optional<VariantCursor> cursor;
    std::optional<VariantOption> selected;
};

struct VariantTimings {
    double preparation{}, generation{}, analysis{};
};

// A variant the reachability screen excluded: its rows' hash and the verdict, with the item and option that produced it
// when one did.
struct ScreenExclusion {
    std::string rows_hash;
    ReachVerdict proof;
    std::optional<std::int64_t> item;
    std::optional<std::vector<ConstraintRow>> option_rows;
    std::optional<std::optional<Passage>> passage;
};

// An encounter whose preparation left phases uncertain: the cluster, its members, the stretch it sweeps and the phases.
struct UncertainInteraction {
    std::int64_t cluster_id = 0;
    std::vector<std::int64_t> members;
    std::array<std::int64_t, 2> segment{};
    std::vector<std::int64_t> phases;
};

// One prepared encounter as the generation log records it.
struct EncounterLogEntry {
    std::int64_t cluster_id = 0;
    std::vector<std::int64_t> members;
    std::vector<std::string> names;
    std::string owner;
    std::array<std::int64_t, 2> segment{};
    std::vector<EncounterSide> sides;
    std::vector<std::tuple<std::int64_t, MovementPhase>> possible_phases;
    std::vector<std::tuple<std::int64_t, std::vector<std::int64_t>>> covered_phases;
    std::vector<std::array<std::int64_t, 2>> excluded_faces, vertical_clear;
    std::vector<std::int64_t> uncertain;
};

enum class DropReason { dominated, duplicate };

// An encounter option the walk dropped, and why.
struct DroppedOption {
    std::int64_t cluster_id = 0;
    std::vector<std::int64_t> members;
    std::array<std::int64_t, 2> segment{};
    DropReason reason = DropReason::duplicate;
    std::vector<ConstraintRow> rows;
};

struct ConstraintVariants::State {
    std::int64_t version = kVariantStateVersion;
    std::string context;
    std::vector<VariantItem> items;
    std::vector<ScreenExclusion> screen_exclusions;
    std::vector<VariantNode> pending;
    std::vector<std::string> seen, partial_seen;
    std::int64_t emitted = 0;
    bool exhausted = false;
    std::optional<std::vector<std::array<double, 2>>> reference;
    std::int64_t preparation_steps = 0, duplicate_variants = 0;
    std::optional<Obstacles> obstacles;
    OrderedMap<std::int64_t> metrics;
    std::vector<UncertainInteraction> uncertain_interactions;
    VariantTimings timings;
    std::vector<EncounterLogEntry> encounter_log;
    std::vector<DroppedOption> dropped_options;
};

// A saved variant state decoded; none for null.
std::unique_ptr<ConstraintVariants::State> variant_state_from_value(const Value& state);

Value to_value(const EncounterSide& side);
Value to_value(const VariantItem& item);

// The prepared encounter item (prepared on a copy), or the item itself when
// it already has phases.
VariantItem prepare_encounter(ConstraintVariants& owner, const VariantItem& item, const Envelopes& envelopes);
// The next encounter option of a prepared item at `cursor`.
std::optional<VariantOption> encounter_option(ConstraintVariants& owner, const VariantItem& item,
                                              VariantCursor& cursor, const Envelopes& envelopes);
// Rows in canonical form, and whether one row set entails another.
std::vector<ConstraintRow> canonical_rows(const std::vector<ConstraintRow>& rows);
bool rows_entailed(const Envelopes& envelopes, const std::vector<ConstraintRow>& selected,
                   const std::vector<ConstraintRow>& required);

}  // namespace pkc

namespace pkc::codec {

template <>
struct EnumNames<VariantRole> {
    inline static constexpr std::array<std::pair<VariantRole, std::string_view>, 2> values{{
        {VariantRole::contact_region, "contact_region"}, {VariantRole::walk_off, "walk_off"}}};
};

PKC_RECORD(VariantProfile);
PKC_RECORD(EncounterPhase);
PKC_RECORD(RequiredStates);
PKC_RECORD(CheckIdentity);
PKC_RECORD(VariantItem);
PKC_RECORD(VariantChoice);
PKC_RECORD(VariantOption);
PKC_RECORD(EncounterWalk);
PKC_RECORD(VariantCursor);
PKC_RECORD(VariantNode);
PKC_RECORD(VariantTimings);
PKC_RECORD(ScreenExclusion);
PKC_RECORD(UncertainInteraction);
PKC_RECORD(EncounterLogEntry);

template <>
struct EnumNames<DropReason> {
    inline static constexpr std::array<std::pair<DropReason, std::string_view>, 2> values{{
        {DropReason::dominated, "dominated"}, {DropReason::duplicate, "duplicate"}}};
};

PKC_RECORD(DroppedOption);
PKC_RECORD(ConstraintVariants::State);

template <class R, class V>
void describe(R& p, V& v, VariantProfile*) {
    v.req("grounded", p.grounded);
    v.req("contactEvents", p.contact_events);
    v.req("caseEvents", p.case_events);
    v.opt("regionChoices", p.region_choices);
}

template <class R, class V>
void describe(R& p, V& v, EncounterPhase*) {
    v.req("at", p.at);
    v.req("options", p.options);
    v.req("costs", p.costs);
}

template <class R, class V>
void describe(R& r, V& v, RequiredStates*) {
    v.req("X", r.x);
    v.req("Z", r.z);
}

template <class R, class V>
void describe(R& c, V& v, CheckIdentity*) {
    v.req("solid", c.solid);
    v.req("offset", c.offset);
}

template <class R, class V>
void describe(R& c, V& v, VariantChoice*) {
    v.req("item", c.item);
    v.opt("sides", c.sides);
    v.opt("switches", c.switches);
    v.opt("key", c.key);
    v.opt("branch", c.branch);
}

template <class R, class V>
void describe(R& i, V& v, VariantItem*) {
    v.opt("contactCheck", i.contact_check);
    v.opt("identity", i.identity);
    v.opt("rows", i.rows);
    v.opt("role", i.role);
    v.opt("surface", i.surface);
    v.opt("solids", i.solids);
    v.opt("clusterId", i.cluster_id);
    v.opt("basis", i.basis);
    v.opt("members", i.members);
    v.opt("names", i.names);
    v.opt("begin", i.begin);
    v.opt("end", i.end);
    v.opt("owner", i.owner);
    v.opt("offset", i.offset);
    v.opt("sides", i.sides);
    v.opt("phases", i.phases);
    v.opt("verticalClear", i.vertical_clear);
    v.opt("coveredPhases", i.covered_phases);
    v.opt("uncertain", i.uncertain);
    v.opt("excludedFaces", i.excluded_faces);
    v.opt("entryFaces", i.entry_faces);
    v.opt("exitFaces", i.exit_faces);
    v.opt("required", i.required);
    v.opt("possiblePhases", i.possible_phases);
    v.opt("suffixCost", i.suffix_cost);
}

template <class R, class V>
void describe(R& o, V& v, VariantOption*) {
    v.req("rows", o.rows);
    v.opt("passage", o.passage);
}

template <class R, class V>
void describe(R& w, V& v, EncounterWalk*) {
    v.req("at", w.at);
    v.req("rows", w.rows);
    v.req("history", w.history);
    v.req("spans", w.spans);
}

template <class R, class V>
void describe(R& c, V& v, VariantCursor*) {
    v.opt("pending", c.pending);
    v.opt("seen", c.seen);
    v.opt("completed", c.completed);
    v.opt("covers", c.covers);
    v.opt("index", c.index);
}

template <class R, class V>
void describe(R& n, V& v, VariantNode*) {
    v.req("item", n.item);
    v.opt("remaining", n.remaining);
    v.req("rows", n.rows);
    v.req("passages", n.passages);
    v.req("choices", n.choices);
    v.opt("chosenItem", n.chosen_item);
    v.opt("prepared", n.prepared);
    v.opt("cursor", n.cursor);
    v.opt("selected", n.selected);
}

template <class R, class V>
void describe(R& t, V& v, VariantTimings*) {
    v.req("preparationSeconds", t.preparation);
    v.req("variantGenerationSeconds", t.generation);
    v.req("conditionalAnalysisSeconds", t.analysis);
}

template <class R, class V>
void describe(R& e, V& v, ScreenExclusion*) {
    v.req("rowsHash", e.rows_hash);
    v.req("proof", e.proof);
    v.opt("item", e.item);
    v.opt("optionRows", e.option_rows);
    v.opt("passage", e.passage);
}

template <class R, class V>
void describe(R& u, V& v, UncertainInteraction*) {
    v.req("clusterId", u.cluster_id);
    v.req("members", u.members);
    v.req("segment", u.segment);
    v.req("phases", u.phases);
}

template <class R, class V>
void describe(R& e, V& v, EncounterLogEntry*) {
    v.req("clusterId", e.cluster_id);
    v.req("members", e.members);
    v.req("names", e.names);
    v.req("owner", e.owner);
    v.req("segment", e.segment);
    v.req("sides", e.sides);
    v.req("possiblePhases", e.possible_phases);
    v.req("coveredPhases", e.covered_phases);
    v.req("excludedFaces", e.excluded_faces);
    v.req("verticalClear", e.vertical_clear);
    v.req("uncertain", e.uncertain);
}

template <class R, class V>
void describe(R& d, V& v, DroppedOption*) {
    v.req("clusterId", d.cluster_id);
    v.req("members", d.members);
    v.req("segment", d.segment);
    v.req("reason", d.reason);
    v.req("rows", d.rows);
}

template <class R, class V>
void describe(R& s, V& v, ConstraintVariants::State*) {
    v.req("version", s.version);
    v.req("context", s.context);
    v.req("items", s.items);
    v.req("screenExclusions", s.screen_exclusions);
    v.req("pending", s.pending);
    v.req("seen", s.seen);
    v.req("partialSeen", s.partial_seen);
    v.req("emitted", s.emitted);
    v.req("exhausted", s.exhausted);
    v.req("reference", s.reference);
    v.req("preparationSteps", s.preparation_steps);
    v.req("duplicateVariants", s.duplicate_variants);
    v.opt("obstacles", s.obstacles);
    v.req("metrics", s.metrics);
    v.req("uncertainInteractions", s.uncertain_interactions);
    v.req("timings", s.timings);
    v.req("encounterLog", s.encounter_log);
    v.req("droppedOptions", s.dropped_options);
}

}  // namespace pkc::codec
