#include "pkc/search/backward/twins.hpp"

#include <algorithm>
#include <map>
#include <utility>

#include "pkc/heuristics/stepping.hpp"

namespace pkc::backward {
namespace {

constexpr double kSameLimit = 1e-6;  // limits closer than this are the same

// Whether every path within `narrow`'s limits is within `wide`'s.
bool allows(const MadeMove& wide, const MadeMove& narrow) {
    std::map<std::pair<int, std::int64_t>, std::pair<double, double>> held;
    for (const Limit& l : narrow.limits) {
        auto& [low, high] = held.try_emplace({l.axis, l.state}, -kOpen, kOpen).first->second;
        low = std::max(low, l.low), high = std::min(high, l.high);
    }
    return std::all_of(wide.limits.begin(), wide.limits.end(), [&](const Limit& l) {
        const auto at = held.find({l.axis, l.state});
        const auto [low, high] = at == held.end() ? std::pair{-kOpen, kOpen} : at->second;
        return l.low <= low + kSameLimit && l.high >= high - kSameLimit;
    });
}

}  // namespace

std::optional<std::string> touched_at_the_end(const PlaceMoves& all, const PlaceMove& move) {
    const std::vector<CaseEvent>& cases = move.made->choice->profile.case_events;
    if (!cases.empty())
        if (const Stepping last = stepping(cases.back()); last.landing && last.state == move.ticks) return last.landing->face;
    const Place& to = all.place(move.to);
    return to.pretend() ? std::optional(to.launch.face) : std::nullopt;  // a step over
}

std::optional<int> plain_landing(const PlaceMoves& all, const PlaceMove& move) {
    const std::optional<std::string> lower = touched_at_the_end(all, move);
    if (!lower) return std::nullopt;
    for (const int id : all.out_of[static_cast<std::size_t>(move.from)]) {
        const PlaceMove& m = all.move(id);
        const Place& to = all.place(m.to);
        if (!to.pretend() && to.launch.face == *lower && m.ticks == move.ticks && m.made->pushes == move.made->pushes &&
            !touched_at_the_end(all, m) && allows(*m.made, *move.made))
            return id;
    }
    return std::nullopt;
}

}  // namespace pkc::backward
