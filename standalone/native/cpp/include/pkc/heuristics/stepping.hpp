// Where a stepping case puts the player: its landing, the lower face it touches down on, and its position after.
// The position after is never a landing; each reader picks the one it needs.
// Cases: docs/design/STEPPING_CASES.md#where-a-case-puts-the-player.
#pragma once

#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "pkc/envelopes.hpp"
#include "pkc/program.hpp"

namespace pkc {

// Where the case's rows at input + 1 put the player against its face.
enum class After {
    top,        // on or over the higher top, in its `case:region` (normal step, slab boost, blip, blip-up)
    corner,     // past the higher face's corner, beside it (corner blip, corner blip-up, corner jump cancel)
    underside,  // under the face, the head at it (grind; a ceiling hit)
};

// The lower face a flight case touches down on during `input`, where its `case:lower_landing` rows hold the player.
struct CaseLanding {
    std::string face;
    std::int64_t input = 0;
};

struct Stepping {
    std::optional<CaseLanding> landing;  // none for the ground cases
    After after = After::top;
    std::optional<std::string> face;  // the case's face: the higher top, the cornered face or the underside
    std::int64_t state = 0;  // input + 1: the case's contact, where its move ends (a slab boost's lands one tick later)
};

Stepping stepping(const CaseEvent& event);

// The name of a flight case's rows over its lower face at its landing.
inline constexpr const char* kLandingRows = "case:lower_landing";
// The name of the rows bounding a top's or an underside's position after; a corner's rows are its edges' own.
const char* region_rows(After after);

// The horizontal rows among `rows` held at `state` alone, whatever their name: everything that holds the player there.
// Rows carry no owning move, so a position reads every move's rows at its tick (user: overlapping moves are not
// restricted; their rows only narrow).
std::vector<ConstraintRow> tick_rows(const std::vector<ConstraintRow>& rows, std::int64_t state);
// The rows among `rows` (a program's position rows) that bound the case's position after, at state input + 1:
// tick_rows there. On a top its `case:region`, under an underside its `case:finite`; past a corner its `case:cross_x`,
// its Z edge's `case:outside` and, along that edge, its tangent `case:finite` rows, so a corner's area is open only on
// its far Z side.
std::vector<ConstraintRow> after_rows(const CaseEvent& event, const std::vector<ConstraintRow>& rows);
// The rows among `rows` that hold a flight case at its landing input: tick_rows there, its `case:lower_landing` rows
// over its lower face's reachable rectangles and its own (a blip's `blip:wall_avoid` side, a blip-up's
// `blip_up:outside` side, a corner case's X edge `case:outside` and tangent `case:finite` rows); none for a case with
// no landing.
std::vector<ConstraintRow> landing_rows(const CaseEvent& event, const std::vector<ConstraintRow>& rows);
// The region [x0, z0, x1, z1] that horizontal rows bound, infinite on a side none bounds: kUnbounded narrowed by each row.
inline constexpr Region kUnbounded{-std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity(),
                                   std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity()};
void narrow(Region& region, const ConstraintRow& row);
Region rows_region(const std::vector<ConstraintRow>& rows);
// The same region with each side no row bounds taken from `reach` (its x and z), so it is finite.
Region rows_region(const std::vector<ConstraintRow>& rows, const SpaceBox& reach);
// `region` (rows_region's) with each infinite side taken from `reach`; finite sides stay.
Region closed_region(Region region, const SpaceBox& reach);
// The part of `region` within `bounds`, side by side; none when they do not overlap.
std::optional<Region> within(Region region, const Region& bounds);
// The part of `region` within a reach box's x and z: every clip of a face to reach.
std::optional<Region> within(const Region& region, const SpaceBox& reach);

}  // namespace pkc
