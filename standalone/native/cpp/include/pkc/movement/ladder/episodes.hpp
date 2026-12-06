// One program composed from ladder episodes.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "pkc/program.hpp"

namespace pkc {

// A ladder episode of a composed program: a region and wall, entered at `entry_state` through `entry_face` and left
// at `exit_state` through `exit_face` (by `exit_kind`, side when absent), with its climb hits, the climb window when
// the hits do not set it, and the ladder units of the schedule it comes from.
struct LadderEpisode {
    LadderRegion column;
    ClimbWall wall;
    std::int64_t entry_state = 0, exit_state = 0;
    std::vector<std::int64_t> hit_inputs;
    LadderFace entry_face, exit_face;
    std::optional<LadderExitKind> exit_kind;
    std::optional<ClimbWindow> climb_window;
    std::optional<std::vector<MovementUnit>> generated_units;
};

struct EpisodeOptions {
    std::int64_t max_inputs = 200;
    std::optional<std::vector<bool>> sneak;
    std::vector<ContactEvent> contacts;
    std::optional<double> initial_velocity;  // none: REST_CARRY
    bool initial_ground = true, jump_at_start = true;
};

// A program composed from ladder episodes between two tops: its contact profile (its units the program's), ladder
// events, trace, movement units, terminal (airborne or landed) and episodes.
struct LadderComposition {
    Profile profile;
    std::vector<LadderEvent> ladder_events;
    Trace trace;
    std::vector<MovementUnit> movement_units;
    LadderTerminal terminal = LadderTerminal::airborne;
    std::vector<LadderEpisode> episodes;
};

// The program composed from `episodes` between the two tops (airborne at the last exit without a target), or none
// when it does not hold; malformed episodes throw std::invalid_argument.
std::optional<LadderComposition> compose_ladder_episodes(double source_top, const std::optional<double>& target_top,
                                                         const std::vector<LadderEpisode>& episodes,
                                                         const EpisodeOptions& options);

}  // namespace pkc
