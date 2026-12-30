// How far a player gets at most on ordinary ground in one move, pushing as hard as they can straight ahead all along: what
// rules out a move from anywhere on its launch face (TransferReach).
#pragma once

#include <cstdint>
#include <vector>

#include "pkc/movement/transfer_table.hpp"
#include "pkc/spatial/surfaces.hpp"

namespace pkc {

// From the tick before the move, which starts over the launch face at kBeforeStart.
class Travel {
public:
    // `fastest`: the most speed the player leaves the face with. Only their own start can be faster than kFastest; the tick
    // before it moved at least as far as what it left.
    Travel(double fastest, bool jumps);
    // The farthest from one state to a later one, with a little to spare for the rounded limits and the rows' margins.
    double most(std::int64_t from, std::int64_t to) const { return gone(to) - gone(from) + kSpare; }
    // Whether each held region is near enough to one rectangle of the launch face.
    bool from_launch(const Face& launch, const HeldRegions& held) const;
    // Whether each is near enough to every later one.
    bool all_along(const HeldRegions& held) const;

private:
    static constexpr double kSpare = .01;
    double gone(std::int64_t state) const { return gone_.at(static_cast<std::size_t>(state - kBeforeStart)); }
    std::vector<double> gone_;  // from kBeforeStart to each state
};

}  // namespace pkc
