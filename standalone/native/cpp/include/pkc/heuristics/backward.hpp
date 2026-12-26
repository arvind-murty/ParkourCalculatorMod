// O10's landing rules, which call a move's start or end region backward, and the guide leg's direction class, which the
// side rule reads when the decision point faces no side (O12).
// Pure judges; the generators decide what happens to what they call backward.
// Index: docs/design/ANCHOR_POLICY_DECISIONS.md#heuristics-index.
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/spatial/cells.hpp"

namespace pkc {

// A unit horizontal guide leg's heading and the moves ('X'|'Z', +1|-1)
// its direction class allows. Within kAxisLegDegrees of an axis: that axis, forward and both sideways; otherwise its
// quadrant's diagonal and its two forward axes.
inline constexpr double kAxisLegDegrees = 22.5;
struct LegClass {
    std::array<double, 2> heading;
    std::set<Move> allowed;
};
LegClass leg_class(double dx, double dz);

// A landing rule's mode: off, measured and recorded only (count), or applied to what it fires on (on).
enum class RuleMode { off, count, on };

// The landing rules of O10 (anchorSearch.backwardRules): closer fires on a region a case holds the player in at a
// move's start (a ceiling hit's rectangle, a grind's or corner jump cancel's position after) or its end (a landing, a
// stepping case's position after) farther from the target than the decision point, arrives away on one past the
// target's line, each by more than its margin.
struct BackwardRules {
    RuleMode closer = RuleMode::off, arrives_away = RuleMode::off;
    std::optional<double> closer_margin, away_margin;  // each set when its rule is not off
};

struct Forward {  // an ordinary decision's point and the moves its guide leg allows (leg_class)
    std::array<double, 2> point;
    std::set<Move> allowed;
    std::vector<NumBox> target{};  // the guide set the heading aims at
    std::string target_face{};     // the face it is on
    BackwardRules rules{};
};

// The landing rules that are not off, measured on the reachable part of a region a move starts or ends in; none with
// every rule off.
// A region out of reach (no part) has empty measures.
std::optional<BackwardMeasures> backward_measures(const Forward& forward, const std::optional<Region>& reachable_part);
// The first landing rule that is on and fires on a region's `measures` (closer, then arrives_away), the verdict
// carrying them.
std::optional<BackwardVerdict> judge_region(const Forward& forward, const BackwardMeasures& measures);

}  // namespace pkc
