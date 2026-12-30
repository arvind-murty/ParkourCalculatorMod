#include "travel.hpp"

#include <algorithm>

namespace pkc {
namespace {

// What a tick's strongest push adds, and what a tick keeps of its movement.
constexpr double kJumpPush = .3274, kRunPush = .13, kAirPush = .026, kGroundKeeps = .54601, kAirKeeps = .91001;
constexpr std::int64_t kTicks = 256;  // longer than any of the transfer table's flights (200 ticks)

}  // namespace

Travel::Travel(double fastest, bool jumps) : gone_{0., std::max(kMostOnGround, fastest)} {
    double tick = fastest + (jumps ? kJumpPush : kRunPush), keeps = kGroundKeeps;
    for (std::int64_t t = 0; t < kTicks; ++t) {
        gone_.push_back(gone_.back() + tick);
        tick = tick * keeps + kAirPush;
        keeps = kAirKeeps;
    }
}

bool Travel::from_launch(const Face& launch, const HeldRegions& held) const {
    return std::any_of(launch.regions.begin(), launch.regions.end(), [&](const Region& r) {
        return std::all_of(held.begin(), held.end(), [&](const auto& h) { return apart(r, h.second) <= most(kBeforeStart, h.first); });
    });
}

bool Travel::all_along(const HeldRegions& held) const {
    for (const auto& [i, a] : held)
        for (const auto& [j, b] : held)
            if (i < j && apart(a, b) > most(i, j)) return false;
    return true;
}

}  // namespace pkc
