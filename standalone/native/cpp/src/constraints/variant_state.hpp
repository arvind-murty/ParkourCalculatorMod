// ConstraintVariants' saved frontier, typed: the state shared with the encounter covers that extend it.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "pkc/constraints/variants.hpp"
#include "pkc/value.hpp"

namespace pkc {

// One built encounter option, not yet proved or deduplicated (encounter_option's pending entries).
struct EncounterOption {
    Array rows;
    Array spans;                   // [first phase, last phase, side index]
    Value family{nullptr};         // a climbed way past: its family key (null: stay back or a top/underside side)
    std::int64_t switch_tick = 0;  // a climbed way past: the tick it sits on
    bool forward = false;          // a climbed way past: its climb steps forward only
};

// A node's option cursor: {index} for an item with rows, else an encounter item's built options (next one last)
// and the effective keys of those already returned.
struct VariantCursor {
    std::optional<std::int64_t> index;
    std::optional<std::vector<EncounterOption>> pending;
    std::optional<std::vector<std::string>> completed;
};

struct VariantNode {
    std::int64_t item = 0;
    std::optional<std::vector<std::int64_t>> remaining;
    Array rows, passages, choices;
    std::optional<std::int64_t> chosen_item;
    std::optional<Value> prepared, selected;
    std::optional<VariantCursor> cursor;
};

struct ConstraintVariants::State {
    std::string context;
    Array items, exclusions, screen_exclusions;
    std::vector<VariantNode> pending;
    std::vector<std::string> seen, partial_seen;
    std::int64_t emitted = 0, preparation_steps = 0, duplicate_variants = 0;
    bool exhausted = false;
    Value reference;
    std::vector<std::pair<std::string, std::int64_t>> metrics;
    Array uncertain_interactions, encounter_log, dropped_options;
    double preparation_seconds = 0., generation_seconds = 0., analysis_seconds = 0.;
};

// The prepared encounter item (prepared on a copy), or the item itself when
// it already has phases.
Value prepare_encounter(ConstraintVariants& owner, const Value& item, const Value& envelopes);
// The next encounter option of a prepared item at `cursor`.
std::optional<Value> encounter_option(ConstraintVariants& owner, const Value& item, VariantCursor& cursor,
                                      const Value& envelopes);
// Rows in canonical form, and whether one row set entails another (up to the row widening).
Array canonical_rows(const Array& rows);
bool rows_entailed(const Value& envelopes, const Array& selected, const Array& required);

}  // namespace pkc
