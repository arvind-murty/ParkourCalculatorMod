// The rows of a transfer table's starts and endings, one variant for each rectangle, way or corner a player may take. The
// transfer table pairs them (transfer_table.cpp); transfer_targets.cpp only asks whether any pair is in reach.
#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include "pkc/constraints/contacts.hpp"
#include "pkc/movement/transfer_table.hpp"
#include "pkc/program.hpp"
#include "pkc/spatial/surfaces.hpp"

namespace pkc {

// A variant as the table lists it and, while the table is built, what its landing groups are judged by: a start
// variant's crossing (the edges a walk-off crosses from its launch rectangle, or the one line a grind entry or corner
// jump cancel crosses, each moving in its direction; none for a start with no crossing) and an ending variant's first
// rectangle (the landing rectangle, a blip family's lower rectangle).
struct JudgedVariant : TransferVariant {
    std::vector<SideBound> crossed;
    std::optional<Region> first;
};

// A table's reach for the transfers that jump on their first input, or those that don't. No limits: all is in reach.
struct Reach {
    const TransferReach* limits = nullptr;
    bool jumping = true;
    // Asked from anywhere on the launch face (choices_from_anywhere, and the map before it): one way for each edge a move crosses,
    // not for each way in and rectangle.
    bool anywhere = false;
    // An ending's: what each variant of its start holds. A start under a small ceiling gets to little of what is in reach
    // of a big launch face, so an ending none of them gets to is out before it is worked out.
    const std::vector<HeldRegions>* starts = nullptr;
    bool from_launch(const HeldRegions& held) const;
    bool all_along(const HeldRegions& a, const HeldRegions& b) const;
};

// Each variant once, in order, so generation makes no choice twice. Two launch rectangles leaving by one way
// write the same rows and stay two: generation takes one rectangle's.
std::vector<JudgedVariant> distinct(const std::vector<JudgedVariant>& all);

// Each variant's held_regions, its launch rectangle at kBeforeStart included, by index: a table pairs far more variants
// than it keeps, and most pairs contradict.
std::vector<HeldRegions> held_by(const std::vector<JudgedVariant>& variants);

// Leaves out the variants that aren't in reach.
void keep_in_reach(std::vector<JudgedVariant>& variants, const Reach& reach);

// The rows holding the player on each rectangle of `face` in reach at `state`, as a landing's or ceiling hit's contact
// writes them (generation's finite rows at the contact's region tick).
std::vector<JudgedVariant> contact_rectangles(const Face& face, std::int64_t state, const Reach& reach);

// Which edges and corners each kind of move may cross, and how. These four alone decide it, by the kind: the table lists the
// moves by them (transfer_table.cpp) and the map asks them where moves lead before there are any (transfer_targets.cpp). What one
// of the two knows and the other doesn't loses routes, so the pieces they choose from are the .cpp's own.

// The ways off `face` at the state of the first input off it, for a walk-off and a ground move that leaves_the_launch. A pretend
// face has no support to leave: one variant without rows.
std::vector<JudgedVariant> ways_off(const Face& face, bool supported, const Reach& reach);

// The ways of a ground move onto `onto` from beside it, at the feet height `y`: outside on its first input's state, over the top on
// the next. Without those off the launch.
std::vector<JudgedVariant> ways_onto(GroundKind kind, const Face& onto, double y, const Reach& reach);
// Whether that state is off the launch face too: a move that doesn't rise.
bool leaves_the_launch(GroundKind kind);

// A start's ways: past `face`, its `via`, or for a walk-off off the launch face itself. `y` is the launch's feet height, `state` the
// tick of a ceiling hit, and a walk-off's `supported` the launch's.
std::vector<JudgedVariant> start_ways(StartKind kind, const Face& face, double y, std::int64_t state, bool supported, const Reach& reach);

// A blip-family ending's ways onto the `higher` face, or past a corner of it, at the feet height `y` of the landing tick `landing`. Without
// those of the lower face. None for a plain landing.
std::vector<JudgedVariant> blip_ways(EndingKind kind, const Face& higher, double y, std::int64_t landing, const Reach& reach);

// Each variant of `entries` (ways_onto) with each way off the launch (`ways`, ways_off) on the same state, when the
// two hold together: the player is over neither face. The way in's rows stay first, so its span and judged rectangle do.
std::vector<JudgedVariant> off_and_entered(const std::vector<JudgedVariant>& ways, const std::vector<JudgedVariant>& entries);

// The level steps within `face`: from one rectangle of it (`launch`) onto another over a notch or gap between them, a
// way off the face that both border by edges of their own, near enough for the two ticks. Out and back over one straight
// edge is none, though two overlapping rectangles share it: the player is back where they left.
std::vector<JudgedVariant> over_notches(const Face& face);

// A blip-family ending's lower part: each rectangle of the face landed on in reach at the landing tick.
std::vector<JudgedVariant> blip_landings(const Face& lower, std::int64_t landing, const Reach& reach);
// Each of those, then each of `onto` (the ways into the higher face on the landing tick, or its corners) that holds with
// it (no start pairs with the others) and is in reach of it. Its first rectangle is the lower one, its judged rectangle and
// span `onto`'s (the span after the lower rectangle's rows). Each comes once, as `landings` and `onto` have them.
std::vector<JudgedVariant> off_landings(const std::vector<JudgedVariant>& landings, const std::vector<JudgedVariant>& onto, const Reach& reach);

}  // namespace pkc
