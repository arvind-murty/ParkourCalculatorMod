// The rows of a transfer table's starts and endings, one variant for each rectangle, way or corner a player may take. The
// transfer table pairs them (transfer_table.cpp); transfer_targets.cpp only asks whether any pair is in reach.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "pkc/constraints/contacts.hpp"
#include "pkc/heuristics/stepping.hpp"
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

// Each way into each rectangle of `face` in reach (entries at feet height `y` on `state`, named `name`), then the
// rectangle's rows at the next state under `after`'s name (a case's position after), as the stepping and grind cases
// write them. Its crossing: the entry's edge, moving into the face; the rectangle is the one judged, the entry's rows its
// span.
std::vector<JudgedVariant> entered(const Face& face, double y, std::int64_t state, const std::string& name, After after,
                                   const Reach& reach);

// The ways onto a top from beside it with one variant per edge, for a table that asks from anywhere
// (choices_from_anywhere): outside the edge at `state`, then in the box around the parts of the top's rectangles in reach
// that lie within a tick's move of it (kJumpTick). Edges that touch on one line are one, a gap or a wall parts them. The
// player meets the edge's side between its two ends, or would without a lower block in front, whose side makes Minecraft step
// as well: X moves before Z, so one facing x at the z of `state`, one facing z at the x of the next. `own_side_at`: the feet
// height at which the edge's own side has to be open, for a move the replay wants to meet it; none when any block's side will
// do, so a lower block that covers the edge's side closes nothing. What stands beside the edge and where the top has no floor
// is left to the repair.
std::vector<JudgedVariant> entered_by_edge(const Face& face, std::optional<double> own_side_at, std::int64_t state,
                                           const std::string& name, const Reach& reach);

// Each way a walk-off leaves `face` at the walk-off input's state: from a rectangle of it by a way off the face that
// rectangle borders, at any landing height, crossing only the edges between them: the face edges the way touches
// (way_class's, never a bound cut back at a wall) on the rectangle's side, so on a concave face one way is forward from
// one arm and backward from the other. A pretend face has no support to leave: one variant without rows.
std::vector<JudgedVariant> ways_off_launch(const Face& face, bool supported);

// The same for a table that asks from anywhere, by edge as in entered_by_edge: past the edge's line at the walk-off input's
// state, in a free area along the edge (Face::ways) as far as a tick moves from it. The areas differ mostly farther off, so
// that is one for most edges; where another part of the face is that near, there may be more, and none holds any of its floor.
// A walk-off meets no side, so wherever the player ends off the face they walked off it, also around the edge's end, but not
// past a wall that ends it. Each rectangle the edge borders has its own variant with the same rows: which landings lie behind
// the player is judged by the rectangle they leave.
std::vector<JudgedVariant> ways_off_by_edge(const Face& face, bool supported);

// Each variant of `entries` (entered) with each way off the launch (`ways`, a walk-off's) on the same state, when the
// two hold together: the player is over neither face. The way in's rows stay first, so its span and judged rectangle do.
std::vector<JudgedVariant> off_and_entered(const std::vector<JudgedVariant>& ways, const std::vector<JudgedVariant>& entries);

// The level steps within `face`: from one rectangle of it (`launch`) onto another over a notch or gap between them, a
// way off the face that both border by edges of their own, near enough for the two ticks. Out and back over one straight
// edge is none, though two overlapping rectangles share it: the player is back where they left.
std::vector<JudgedVariant> over_notches(const Face& face);

// Each convex corner of `face` at feet height `y`, over the four direction pairs, as corner_rows over `first` and the
// next state. Its crossing: the corner's X edge, moving in the corner's x direction (the Z edge is only passed); every
// row is its span.
std::vector<JudgedVariant> cornered_rows(const Face& face, double y, std::int64_t first);

// A blip-family ending's lower part: each rectangle of the face landed on in reach at the landing tick.
std::vector<JudgedVariant> blip_landings(const Face& lower, std::int64_t landing, const Reach& reach);
// Each of those, then each of `onto` (the ways into the higher face on the landing tick, or its corners) that holds with
// it (no start pairs with the others) and is in reach of it. Its first rectangle is the lower one, its judged rectangle and
// span `onto`'s (the span after the lower rectangle's rows). Each comes once, as `landings` and `onto` have them.
std::vector<JudgedVariant> off_landings(const std::vector<JudgedVariant>& landings, const std::vector<JudgedVariant>& onto, const Reach& reach);

}  // namespace pkc
