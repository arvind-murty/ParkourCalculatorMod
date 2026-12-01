// The timeline generators (the normal, ladder_fall and ladder_climb generators outside open mode), the unit programs,
// their materialization and the sneak domain, plus the ladder climb variants.
#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "pkc/program.hpp"

namespace pkc {

// What the unit generators read of a schedule context: the ticks, the entry and exit states, the exit kind, whether
// the primary climb is allowed, the first climb hit's lower bound, the contact events (a horizontal one forces its
// tick into a ladder unit), the normal generator's ends and the units' region (null without one).
struct UnitContext {
    std::int64_t ticks = 0, entry_state = 0, exit_state = 0;
    std::string exit_kind;
    std::optional<bool> allow_primary_climb;
    std::optional<std::int64_t> first_hit_lower_bound;
    std::vector<ContactEvent> contact_events;
    std::optional<std::vector<std::int64_t>> ends;
    Nullable<std::string> region_id;
};

struct UnitOptions {
    std::optional<std::int64_t> start;  // unset: the generator's default (0, or every first climb input)
    std::optional<std::vector<std::int64_t>> ends;
    bool contact_only = false;
};

using ClimbWindow = std::array<std::int64_t, 2>;  // [first, end)

// A generated unit with the climb hits it was asked for; a climb also gives its window (null when the hits set it)
// and whether it stops at its beginning or end.
struct UnitChoice {
    MovementUnit unit;
    std::vector<std::int64_t> primary_hit_inputs;
    std::optional<Nullable<ClimbWindow>> climb_window;
    std::optional<bool> beginning_stop, end_stop;
};

// One way to climb [first, end): its hits over the ticks and the stops at its beginning or end.
struct ClimbVariant {
    bool beginning_stop = false, end_stop = false;
    std::vector<std::int64_t> stop_inputs;
    ClimbWindow climb_window;
    std::vector<bool> hit;
};

// A unit program: the timeline's units with its climb's primary hits, window (null without a climb or when the hits
// set it), stops and stop flags.
struct UnitVariant {
    std::vector<MovementUnit> units;
    std::vector<bool> hit;
    Nullable<ClimbWindow> climb_window;
    std::vector<std::int64_t> stop_inputs;
    bool beginning_stop = false, end_stop = false;
};

// The choices of generator `kind` outside open mode.
std::vector<UnitChoice> generate_unit_choices(const std::string& kind, const UnitContext& context,
                                              const UnitOptions& options);
std::vector<ClimbVariant> climb_variants(std::int64_t first, std::int64_t end, std::int64_t ticks);
// Every unit program variant of `context`, in generation order.
std::vector<UnitVariant> generate_unit_programs(const UnitContext& context);

// The same variants as a lazy stream, built as it is consumed.
class UnitPrograms {
public:
    explicit UnitPrograms(UnitContext context);
    ~UnitPrograms();
    std::optional<UnitVariant> next();

private:
    struct State;
    std::unique_ptr<State> state_;
};

// The template units cut to `ticks`, each with the sneak inputs inside it.
std::vector<MovementUnit> materialize_generated_units(const std::vector<MovementUnit>& units, std::int64_t ticks,
                                                      const std::vector<bool>& sneak);
// The ticks that may sneak: every normal or falling tick, and a climbing tick that is not a primary hit (or is the
// entry state); sorted.
std::vector<std::int64_t> sneak_domain(const std::vector<MovementUnit>& units, const UnitContext& context,
                                       const std::vector<std::int64_t>& primary);

}  // namespace pkc
