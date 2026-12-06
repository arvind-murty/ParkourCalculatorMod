// Ladder transfers (the paths without an entry probe, which no caller passes), with the program seed of
// movement/contacts.hpp.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <variant>
#include <vector>

#include "pkc/movement/contacts.hpp"
#include "pkc/movement/ladder/episodes.hpp"
#include "pkc/program.hpp"

namespace pkc {

// The episode of a ladder event placed at input `offset`.
LadderEpisode episode_from_event(const LadderEvent& event, std::int64_t offset = 0);
// The program of one ladder event, airborne at its exit.
std::optional<LadderComposition> open_program(const LadderEvent& event);
// The prefix's start composed again over `episodes`, with its own sneaks and contacts unless given.
std::optional<LadderComposition> recompose(const LadderComposition& prefix, const std::vector<LadderEpisode>& episodes,
                                           const std::optional<double>& target_top, std::int64_t max_inputs,
                                           const std::optional<std::vector<bool>>& sneak,
                                           const std::optional<std::vector<ContactEvent>>& contacts);
// The program's contact seed within `horizon` (movement/contacts.hpp).
ContactSeed program_seed(const LadderComposition& program, std::int64_t horizon);

struct AppendOptions {  // append_ladder_programs' keyword arguments
    std::array<double, 2> toward{};
    std::int64_t max_inputs = 200, max_entry = 14, max_programs = 16, max_contact_variants = 16, max_events = 3,
                 min_climb_inputs = 0;
    std::vector<Box> solids;
};
// The programs that extend a prefix with one more ladder: the schedules generated, how their run and the mixed
// contact pool went (absent when the extension stopped before generating), the entry windows, whether any is an
// unprobed candidate (no entry probe runs), how many the 64-window cap dropped, the entry horizon and whether it
// clipped `max_entry`.
struct LadderExtensions {
    std::vector<LadderComposition> programs;
    std::int64_t generated = 0;
    std::optional<GenerationRun> generation;
    std::optional<MixedSchedulePool> mixed_contacts;  // its schedules are among the generated ones
    std::vector<LadderEntry> entry_windows;
    bool unprobed_entries = false;
    std::int64_t entry_window_drops = 0, entry_horizon = 0, max_programs = 0;
    bool entry_horizon_clipped = false;
};
LadderExtensions append_ladder_programs(const LadderComposition& prefix, const LadderRegion& column,
                                        const ClimbWall& wall, const AppendOptions& options,
                                        const ContactStops& stops);

// The programs that finish a prefix onto the target top, without and then with final-air contacts, and the contact
// search behind the latter (absent when it did not run).
struct FinishedPrograms {
    std::vector<LadderComposition> programs;
    std::optional<ContactVariants> final_air;
};
FinishedPrograms finish_programs(const LadderComposition& prefix, double target_top, const std::vector<Box>& solids,
                                 std::int64_t max_inputs, std::int64_t max_contact_variants, std::int64_t max_events,
                                 const ContactStops& stops);

struct ChainOptions {  // iter_chain_programs' keyword arguments
    std::int64_t max_inputs = 200, max_entry = 14, max_interactions = 12, max_programs = 16, max_prefixes = 64,
                 max_pending = 256, max_contact_variants = 16, max_events = 3, min_climb_inputs = 0;
    // Tests only, unset in production: the extension generator in place of append_ladder_programs.
    std::function<LadderExtensions(const LadderComposition& prefix, const LadderRegion& column, const ClimbWall& wall,
                                   const AppendOptions& options, const ContactStops& stops)>
        append_programs{};
};
enum class ChainTermination { cancelled, deadline, exhausted, invalid_initial_prefix, prefix_limit };

// A chain search's report: the extension schedules generated, the prefixes expanded and left, how it ended
// (exhausted, a limit, the deadline, cancelled or an invalid initial prefix), each finish's contact search and each
// extension in order (entries are always unprobed, and no minimum tick count is proven), and the interaction,
// queue-drop and pending bounds.
struct ChainReport {
    std::int64_t generated = 0, expanded_prefixes = 0, remaining_prefixes = 0;
    ChainTermination termination = ChainTermination::exhausted;
    std::vector<std::variant<FinishedPrograms, LadderExtensions>> generation;  // programs moved out
    std::int64_t max_interactions = 0, queue_drops = 0, max_pending = 0;
};
struct ChainPrograms {
    std::vector<LadderComposition> programs;  // in yield order
    ChainReport report;
};
ChainPrograms iter_chain_programs(const LadderEvent& first, const std::vector<LadderRegion>& regions,
                                  const std::vector<Box>& solids, const Support& target, const ChainOptions& options,
                                  const ContactStops& stops);

}  // namespace pkc
