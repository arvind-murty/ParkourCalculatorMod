// O10 and the landing rules: which moves go backward against an ordinary decision's guide leg.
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

// The landing rules beside O10 (anchorSearch.backwardRules): closer fires on a region a move ends in (a landing, a
// ceiling hit, a stepping case's position after) farther from the target than the decision point, arrives away on one
// past the target's line, each by more than its margin.
struct BackwardRules {
    RuleMode closer = RuleMode::off, arrives_away = RuleMode::off;
    std::optional<double> closer_margin, away_margin;  // each set when its rule is not off
};

struct Forward {  // an ordinary decision's point and the moves its guide leg allows (leg_class)
    std::array<double, 2> point;
    std::set<Move> allowed;
    double margin{};
    std::vector<NumBox> target{};  // the guide set the heading aims at
    std::string target_face{};     // the face it is on
    BackwardRules rules{};
};

// The landing rules that are not off, measured on the reachable part of a region a move ends in; none with every rule
// off.
// A region out of reach (no part) has empty measures.
std::optional<BackwardMeasures> backward_measures(const Forward& forward, const std::optional<Region>& reachable_part);
// Whether reaching this reachable part of a player-centre region needs more than the margin of travel in a move the
// leg disallows (O10, behind_decision_point), else whether a landing rule that is on fires on `measures` (closer,
// then arrives_away). The verdict carries `measures`.
std::optional<BackwardVerdict> judge_region(const Forward& forward, const Region& reachable_part,
                                            const std::optional<BackwardMeasures>& measures);
// Whether entering the side facing `sign` along `axis` (moving -sign) is a move the leg disallows
// (entry_against_guide).
std::optional<BackwardVerdict> judge_entry(const Forward& forward, Axis axis, std::int64_t sign);

}  // namespace pkc
