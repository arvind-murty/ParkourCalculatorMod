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
#include "../scene/records.hpp"
#include "../spatial/passage_records.hpp"
#include "variant_records.hpp"

namespace pkc {

// The sides of the hit face at one movement phase (3 * tick + Y/X/Z): the offered ones with their rows and cost, and
// every side of the move, offered or not. An extra phase is a window move outside the stretch.
struct EncounterPhase {
    std::int64_t at = 0;
    OrderedMap<std::vector<ConstraintRow>> options;  // by side index
    OrderedMap<double> costs;
    std::vector<std::int64_t> sides;
    bool extra = false;
};

// An opening of the hit side face (spatial/surfaces openings) on one move: its side index, and its family's direction
// and ordinal (WayPastFamily).
struct CornerOpening {
    std::int64_t side = 0, direction = 0, ordinal = 0;
};

// A move a corner may sit on (3 * tick + the face's axis) and the openings it may go through there.
struct CornerMove {
    std::int64_t at = 0;
    std::vector<CornerOpening> openings;
};

struct RequiredStates {
    std::vector<std::int64_t> x, z;
};

// One item a variant picks an option for, flat as the saved state keeps it: a hit face's encounter on a stretch.
struct VariantItem {
    // The hit face, the stretch begin..end it sweeps and the hit's tick and position.
    std::optional<std::vector<std::string>> faces;
    std::optional<std::int64_t> begin, end;
    std::optional<std::string> owner;
    std::optional<std::int64_t> hit_tick;
    std::optional<std::array<double, 3>> hit_position;
    // A prepared encounter (prepare_encounter).
    std::optional<std::vector<EncounterSide>> sides;
    std::optional<std::vector<EncounterPhase>> phases;
    std::optional<std::vector<CornerMove>> corner_moves;  // a side face's
    std::optional<std::vector<std::array<std::int64_t, 2>>> vertical_clear;  // [phase, vertical side]
    std::optional<std::vector<std::tuple<std::int64_t, std::vector<std::int64_t>>>> covered_phases;  // [phase, sides]
    std::optional<std::vector<std::array<std::int64_t, 2>>> excluded_faces;  // [phase, side]
    std::optional<std::vector<std::int64_t>> entry_faces, exit_faces;
    std::optional<RequiredStates> required;
    std::optional<std::vector<std::tuple<std::int64_t, MovementPhase>>> possible_phases;  // [tick, phase]
    // A top or underside: its ways off at its plane (ways_off), as side indices in that order.
    std::optional<std::vector<std::int64_t>> leave_sides;
    // The switch window [lo, hi] where corners may sit, the tick corners start at and whether they climb forward only.
    std::optional<std::array<std::int64_t, 2>> window;
    std::optional<std::int64_t> start;
    std::optional<bool> forward;
    // The stay-back region, the face's outward half-plane [x0, z0, x1, z1] (null unbounded); none across Y.
    std::optional<std::array<std::optional<double>, 4>> stay_back;
    // Stay back's run [first, last] (moves, 3 * tick + phase): the unbroken moves at the face's height holding the hit's,
    // from the first that can reach the face. Unset: none (a top or underside, or no such move).
    std::optional<std::array<std::int64_t, 2>> run;
    // The first move of the run where the player is wholly behind the face, beside it: no stay back.
    std::optional<std::int64_t> past_at;
};

// An item's option: its rows, for an encounter the passage they describe, and for a climbed way past its family, the
// tick it sits on and whether it steps forward only.
struct VariantOption {
    std::vector<ConstraintRow> rows;
    std::optional<Passage> passage;
    std::optional<WayPastFamily> family;
    std::optional<std::vector<std::int64_t>> switches;
    std::optional<bool> forward;
    std::vector<TurnedSide> turned;  // a corner's: the face at each edge it rounds (a gap has two)
    std::optional<std::vector<ConstraintRow>> hit_rows;  // a climbed way past's: its hit face's rows at its tick
};

// One built encounter option, not yet proved or deduplicated (encounter_option's pending entries).
struct EncounterOption {
    std::vector<ConstraintRow> rows;
    std::vector<std::array<std::int64_t, 3>> spans;  // [first phase, last phase, side index]
    std::optional<WayPastFamily> family;  // a climbed way past's (none: stay back or a top/underside side)
    std::int64_t switch_tick = 0;         // a climbed way past: the tick it sits on
    bool forward = false;                 // a climbed way past: its climb steps forward only
    std::vector<ConstraintRow> hit_rows;  // a climbed way past: its hit face's rows at its switch tick
};

// A node's option cursor: an encounter item's built options (next one last) and the effective keys of those already
// returned.
struct VariantCursor {
    std::optional<std::vector<EncounterOption>> pending;
    std::optional<std::vector<std::string>> completed;
};

// The option a node chose for an item: an encounter's side keys (or a climbed way past's family) and switch ticks,
// else its rows' effective key, with the decision the branch records when it has one.
struct VariantChoice {
    std::int64_t item = 0;
    std::optional<std::vector<SideKey>> sides;
    std::optional<WayPastFamily> family;
    std::optional<std::vector<std::int64_t>> switches;
    std::optional<bool> forward;
    std::optional<std::string> key;
    std::optional<BranchChoice> branch;
    std::vector<TurnedSide> turned;  // a corner's: the face at each edge it rounds (a gap has two)
    std::optional<std::vector<ConstraintRow>> hit_rows;  // a climbed way past's: its hit face's rows at its tick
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
    std::optional<Passage> passage;
};

// One prepared encounter as the generation log records it.
struct EncounterLogEntry {
    std::vector<std::string> faces;
    std::string owner;
    std::int64_t hit_tick = 0;
    std::array<std::int64_t, 2> window{};
    std::int64_t start = 0;
    bool forward = false;
    std::array<std::int64_t, 2> segment{};
    std::vector<EncounterSide> sides;
    std::vector<std::tuple<std::int64_t, MovementPhase>> possible_phases;
    std::vector<std::tuple<std::int64_t, std::vector<std::int64_t>>> covered_phases;
    std::vector<std::array<std::int64_t, 2>> excluded_faces, vertical_clear;
};

enum class DropReason { dominated, duplicate, ruled_out };  // ruled out: the reach on its path never meets its rows

// An encounter option the walk dropped, and why.
struct DroppedOption {
    std::vector<std::string> faces;
    std::array<std::int64_t, 2> segment{};
    DropReason reason = DropReason::duplicate;
    std::vector<ConstraintRow> rows;
};

struct ConstraintVariants::State {
    std::int64_t version = kVariantStateVersion;
    std::vector<VariantItem> items;
    std::vector<ScreenExclusion> screen_exclusions;
    std::vector<VariantNode> pending;
    std::vector<std::string> seen, partial_seen;
    std::int64_t emitted = 0;
    bool exhausted = false;
    std::optional<std::vector<std::array<double, 2>>> reference;
    std::int64_t preparation_steps = 0, duplicate_variants = 0;
    Obstacles obstacles;
    OrderedMap<std::int64_t> metrics;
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
// Whether `hit` is a re-hit of a corner the owner's path keeps, which its one option would hold on through the hit's move.
bool rehits_corner(const ConstraintVariants& owner, const Obstacle& hit);
// Rows in canonical form, and whether one row set entails another (up to the row widening).
std::vector<ConstraintRow> canonical_rows(const std::vector<ConstraintRow>& rows);
bool rows_entailed(const Envelopes& envelopes, const std::vector<ConstraintRow>& selected,
                   const std::vector<ConstraintRow>& required);

}  // namespace pkc

namespace pkc::codec {

template <>
struct EnumNames<DropReason> {
    inline static constexpr std::array<std::pair<DropReason, std::string_view>, 3> values{{
        {DropReason::dominated, "dominated"},
        {DropReason::duplicate, "duplicate"},
        {DropReason::ruled_out, "ruled_out"}}};
};

PKC_RECORD(Obstacle);
PKC_RECORD(VariantProfile);
PKC_RECORD(EncounterPhase);
PKC_RECORD(CornerOpening);
PKC_RECORD(CornerMove);
PKC_RECORD(RequiredStates);
PKC_RECORD(VariantItem);
PKC_RECORD(VariantChoice);
PKC_RECORD(VariantOption);
PKC_RECORD(EncounterOption);
PKC_RECORD(VariantCursor);
PKC_RECORD(VariantNode);
PKC_RECORD(VariantTimings);
PKC_RECORD(ScreenExclusion);
PKC_RECORD(EncounterLogEntry);
PKC_RECORD(DroppedOption);
PKC_RECORD(ConstraintVariants::State);

template <class R, class V>
void describe(R& o, V& v, Obstacle*) {
    v.req("begin", o.begin);
    v.req("face", o.face);
    v.req("tick", o.tick);
    v.req("position", o.position);
}

template <class R, class V>
void describe(R& p, V& v, VariantProfile*) {
    v.req("grounded", p.grounded);
    v.req("contactEvents", p.contact_events);
    v.req("caseEvents", p.case_events);
    v.req("positionConstraints", p.position_constraints);
}

template <class R, class V>
void describe(R& p, V& v, EncounterPhase*) {
    v.req("at", p.at);
    v.req("options", p.options);
    v.req("costs", p.costs);
    v.req("sides", p.sides);
    v.req("extra", p.extra);
}

template <class R, class V>
void describe(R& o, V& v, CornerOpening*) {
    v.req("side", o.side);
    v.req("direction", o.direction);
    v.req("ordinal", o.ordinal);
}

template <class R, class V>
void describe(R& m, V& v, CornerMove*) {
    v.req("at", m.at);
    v.req("openings", m.openings);
}

template <class R, class V>
void describe(R& r, V& v, RequiredStates*) {
    v.req("X", r.x);
    v.req("Z", r.z);
}

template <class R, class V>
void describe(R& c, V& v, VariantChoice*) {
    v.req("item", c.item);
    v.opt("sides", c.sides);
    v.opt("family", c.family);
    v.opt("switches", c.switches);
    v.opt("forward", c.forward);
    v.opt("key", c.key);
    v.opt("branch", c.branch);
    v.req("turned", c.turned);
    v.opt("hitRows", c.hit_rows);
}

template <class R, class V>
void describe(R& i, V& v, VariantItem*) {
    v.opt("faces", i.faces);
    v.opt("begin", i.begin);
    v.opt("end", i.end);
    v.opt("owner", i.owner);
    v.opt("hitTick", i.hit_tick);
    v.opt("hitPosition", i.hit_position);
    v.opt("sides", i.sides);
    v.opt("phases", i.phases);
    v.opt("cornerMoves", i.corner_moves);
    v.opt("verticalClear", i.vertical_clear);
    v.opt("coveredPhases", i.covered_phases);
    v.opt("excludedFaces", i.excluded_faces);
    v.opt("entryFaces", i.entry_faces);
    v.opt("exitFaces", i.exit_faces);
    v.opt("required", i.required);
    v.opt("possiblePhases", i.possible_phases);
    v.opt("leaveSides", i.leave_sides);
    v.opt("window", i.window);
    v.opt("start", i.start);
    v.opt("forward", i.forward);
    v.opt("stayBack", i.stay_back);
    v.opt("run", i.run);
    v.opt("pastAt", i.past_at);
}

template <class R, class V>
void describe(R& o, V& v, VariantOption*) {
    v.req("rows", o.rows);
    v.opt("passage", o.passage);
    v.opt("family", o.family);
    v.opt("switches", o.switches);
    v.opt("forward", o.forward);
    v.req("turned", o.turned);
    v.opt("hitRows", o.hit_rows);
}

template <class R, class V>
void describe(R& o, V& v, EncounterOption*) {
    v.req("rows", o.rows);
    v.req("spans", o.spans);
    v.opt("family", o.family);
    v.req("switch", o.switch_tick);
    v.req("forward", o.forward);
    v.req("hitRows", o.hit_rows);
}

template <class R, class V>
void describe(R& c, V& v, VariantCursor*) {
    v.opt("pending", c.pending);
    v.opt("completed", c.completed);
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
void describe(R& e, V& v, EncounterLogEntry*) {
    v.req("faces", e.faces);
    v.req("owner", e.owner);
    v.req("hitTick", e.hit_tick);
    v.req("window", e.window);
    v.req("start", e.start);
    v.req("forward", e.forward);
    v.req("segment", e.segment);
    v.req("sides", e.sides);
    v.req("possiblePhases", e.possible_phases);
    v.req("coveredPhases", e.covered_phases);
    v.req("excludedFaces", e.excluded_faces);
    v.req("verticalClear", e.vertical_clear);
}

template <class R, class V>
void describe(R& d, V& v, DroppedOption*) {
    v.req("faces", d.faces);
    v.req("segment", d.segment);
    v.req("reason", d.reason);
    v.req("rows", d.rows);
}

template <class R, class V>
void describe(R& s, V& v, ConstraintVariants::State*) {
    v.req("version", s.version);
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
    v.req("obstacles", s.obstacles);
    v.req("metrics", s.metrics);
    v.req("timings", s.timings);
    v.req("encounterLog", s.encounter_log);
    v.req("droppedOptions", s.dropped_options);
}

}  // namespace pkc::codec
