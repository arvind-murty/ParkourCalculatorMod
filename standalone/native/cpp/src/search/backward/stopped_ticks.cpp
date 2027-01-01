// The ticks the game ends at a wall, cell by cell.
#include "stopped_ticks.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <optional>
#include <tuple>
#include <utility>

#include "pkc/spatial/surfaces.hpp"
#include "pkc/vertical.hpp"

namespace pkc::backward {
namespace {

using Lifted = PlaceMove::Hit::Lifted;
using Point = std::array<double, 2>;

constexpr double kSameCut = 1e-7;

// Where a move from one height ends: on each axis the plane it is stopped at, if any.
using End = std::array<std::optional<double>, 2>;

class Cells {
public:
    Cells(const std::vector<NumBox>& blocks, const PlaceMove::Hit& wall, const PlaceMove::Hit* corner, double from, double to, bool steps)
        : a_(static_cast<std::size_t>(wall.axis)), b_(1 - a_), wall_(wall), corner_(corner), from_(from), to_(to), steps_(steps) {
        const double tick = reach_radius(Takeoff::jump, 1);
        const double first = corner ? corner->plane : wall.low, last = corner ? corner->plane : wall.high;  // along the wall
        for (const NumBox& box : blocks)
            if (box[1] < from + kStepHeight && box[4] > std::min(from, to) && low(box, a_) <= wall.plane + tick && wall.plane - tick <= high(box, a_) &&
                low(box, b_) <= last + tick && first - tick <= high(box, b_))
                near_.push_back(&box);
        const auto side = [&](const PlaceMove::Hit& of, std::size_t axis, int way) {  // a tick in front of a wall, or behind it
            const double other = of.plane + way * of.direction * tick;
            return cuts(axis, std::min(other, of.plane), std::max(other, of.plane), {});
        };
        cuts_[0] = side(wall, a_, -1), cuts_[1] = side(wall, a_, 1);
        if (corner) cuts_[2] = side(*corner, b_, -1), cuts_[3] = side(*corner, b_, 1);
        else cuts_[2] = cuts_[3] = cuts(b_, wall.low - tick, wall.high + tick, {wall.low, wall.high});
    }

    std::vector<StoppedTicks> run(const std::vector<Stretch>& known) {
        for (std::size_t d = 0; d < 4; ++d) size_[d] = cuts_[d].size() - 1;
        answers_.assign(size_[0] * size_[1] * size_[2] * size_[3], kAny), done_.assign(answers_.size(), false);
        const double tick = reach_radius(Takeoff::jump, 1);
        // The wall is met at the coordinate along it that the tick starts with when it faces x, and ends with when it faces z.
        const std::size_t along = a_ == 0 ? 2 : 3;
        Index at{};
        bool some = false;
        for (at[2] = 0; at[2] < size_[2]; ++at[2])
            for (at[3] = 0; at[3] < size_[3]; ++at[3]) {
                if (cuts_[3][at[3]] > cuts_[2][at[2] + 1] + tick || cuts_[2][at[2]] > cuts_[3][at[3] + 1] + tick) continue;  // out of reach
                const double met = middle(along, at);  // in a corner that is the start of the one and the end of the other, and both are in front
                if (met < wall_.low || met > wall_.high) continue;
                const bool sure = std::any_of(known.begin(), known.end(), [&](const Stretch& s) { return s.low < met && met < s.high; });
                for (at[0] = 0; at[0] < size_[0]; ++at[0])
                    for (at[1] = 0; at[1] < size_[1]; ++at[1]) {
                        if (sure) {  // a box of ticks that are sure too may reach over it, no other one
                            answers_[number(at)] = kind({}), done_[number(at)] = true;
                            continue;
                        }
                        const int found = answer(at);
                        answers_[number(at)] = found;
                        some = some || found >= 0;
                    }
            }
        return some ? boxes() : std::vector<StoppedTicks>{};
    }

private:
    using Index = std::array<std::size_t, 4>;  // starts and ends across the wall, starts and ends along it
    static constexpr int kAny = -1, kNever = -2;  // no tick of this kind, or one that doesn't come to the wall; one that isn't stopped. Else a number of `lifted_`

    static double low(const NumBox& box, std::size_t axis) { return box[axis ? 2 : 0]; }
    static double high(const NumBox& box, std::size_t axis) { return box[axis ? 5 : 3]; }

    std::vector<double> cuts(std::size_t axis, double from, double to, std::vector<double> more) const {
        std::vector<double> out{from, to};
        for (const double at : more)
            if (from < at && at < to) out.push_back(at);
        for (const NumBox* box : near_)
            for (const double at : {low(*box, axis), high(*box, axis)})
                if (from < at && at < to) out.push_back(at);
        std::sort(out.begin(), out.end());
        out.erase(std::unique(out.begin(), out.end(), [](double x, double y) { return y - x < kSameCut; }), out.end());
        return out;
    }
    double middle(std::size_t d, const Index& at) const { return (cuts_[d][at[d]] + cuts_[d][at[d] + 1]) / 2; }
    std::size_t number(const Index& at) const { return ((at[0] * size_[1] + at[1]) * size_[2] + at[2]) * size_[3] + at[3]; }

    static bool covers(const NumBox& box, const Point& p) { return box[0] < p[0] && p[0] < box[3] && box[2] < p[1] && p[1] < box[5]; }

    // One move at a height: x, then z from where that ended.
    End go(double feet, const Point& start, const Point& wanted) const {
        End out;
        Point at = start;
        for (const std::size_t axis : {std::size_t{0}, std::size_t{1}}) {
            const std::size_t other = 1 - axis;
            const double to = wanted[axis];
            for (const NumBox* box : near_) {
                if (!((*box)[1] < feet && feet < (*box)[4]) || !(low(*box, other) < at[other] && at[other] < high(*box, other))) continue;
                if (const double side = low(*box, axis); to > at[axis] && at[axis] <= side && side < to && (!out[axis] || side < *out[axis])) out[axis] = side;
                if (const double side = high(*box, axis); to < at[axis] && side <= at[axis] && to < side && (!out[axis] || side > *out[axis])) out[axis] = side;
            }
            at[axis] = out[axis].value_or(to);
        }
        return out;
    }

    int answer(const Index& cell) {
        Point start, wanted;
        start[a_] = middle(0, cell), wanted[a_] = middle(1, cell), start[b_] = middle(2, cell), wanted[b_] = middle(3, cell);
        double over_start = from_ + kStepHeight, over_way = over_start;
        for (const NumBox* box : near_) {
            const bool there = covers(*box, start);
            if (there && (*box)[1] < std::max(from_, to_) && (*box)[4] > std::min(from_, to_)) return kAny;  // nobody starts in a block, or passes one up or down
            if ((*box)[1] < from_) continue;
            if (there) over_start = std::min(over_start, (*box)[1]);
            if (low(*box, 0) < std::max(start[0], wanted[0]) && std::min(start[0], wanted[0]) < high(*box, 0) && low(*box, 1) < std::max(start[1], wanted[1]) &&
                std::min(start[1], wanted[1]) < high(*box, 1))
                over_way = std::min(over_way, (*box)[1]);
        }
        // How a way compares with one that ends at the wall, and at the corner's other one or free: -1 less far, 0 as far, 1 farther.
        const auto against = [&](const std::optional<double>& end, const PlaceMove::Hit* of) {
            if (!of) return end ? -1 : 0;
            const double past = end ? of->direction * (*end - of->plane) : kOpen;
            return past > kSameCut ? 1 : past < -kSameCut ? -1 : 0;
        };
        const std::array<End, 2> ends{go(over_start, start, wanted), go(over_way, start, wanted)};
        const int along = corner_ ? corner_->direction : wanted[b_] > start[b_] ? 1 : -1;
        if (steps_) {
            bool all = true, farther = false;
            for (const End& end : ends) {
                const int across = against(end[a_], &wall_), beside = against(end[b_], corner_);
                all = all && across == 0 && beside == 0, farther = farther || across > 0 || (corner_ && beside > 0);
            }
            return all ? kind({}) : farther ? kNever : kAny;
        }
        const End plain = go(to_, start, wanted);
        if (against(plain[a_], &wall_) != 0 || against(plain[b_], corner_) != 0) return kAny;
        Past past;
        for (const End& end : ends) {
            const int across = against(end[a_], &wall_), beside = against(end[b_], corner_);
            if (across <= 0 && beside <= 0) continue;
            if (across >= 0 && beside >= 0) return kNever;
            if (across > 0) past.first.push_back({*end[b_], along, end[a_]});
            else past.second.push_back({*end[a_], wall_.direction, end[b_]});
        }
        for (std::vector<Lifted>* some : {&past.first, &past.second}) {
            std::sort(some->begin(), some->end());
            some->erase(std::unique(some->begin(), some->end(), [](const Lifted& x, const Lifted& y) { return !(x < y) && !(y < x); }), some->end());
        }
        return kind(past);
    }
    using Past = std::pair<std::vector<Lifted>, std::vector<Lifted>>;  // StoppedTicks::lifted, lifted_past_corner
    int kind(const Past& past) {
        const auto [known, fresh] = kinds_.try_emplace(past, static_cast<int>(lifted_.size()));
        if (fresh) lifted_.push_back(past);
        return known->second;
    }

    // Each box as large as it gets with one answer, over cells no such tick is in as well.
    std::vector<StoppedTicks> boxes() {
        std::vector<StoppedTicks> out;
        Index at{};
        for (at[0] = 0; at[0] < size_[0]; ++at[0])
            for (at[1] = 0; at[1] < size_[1]; ++at[1])
                for (at[2] = 0; at[2] < size_[2]; ++at[2])
                    for (at[3] = 0; at[3] < size_[3]; ++at[3]) {
                        const int kind = answers_[number(at)];
                        if (kind < 0 || done_[number(at)]) continue;
                        Index from = at, to = at;
                        for (bool grows = true; grows;) {
                            grows = false;
                            for (const std::size_t d : {3, 2, 1, 0})
                                for (const bool up : {true, false}) {
                                    if (up ? to[d] + 1 == size_[d] : from[d] == 0) continue;
                                    Index first = from, last = to;
                                    first[d] = last[d] = up ? to[d] + 1 : from[d] - 1;
                                    if (!all_of(first, last, [&](std::size_t n) { return answers_[n] == kind || answers_[n] == kAny; })) continue;
                                    (up ? to[d] : from[d]) = first[d];
                                    grows = true;
                                }
                        }
                        all_of(from, to, [&](std::size_t n) { return done_[n] = true; });
                        const auto bounds = [&](std::size_t d) {
                            return std::array<double, 2>{from[d] == 0 ? -kOpen : cuts_[d][from[d]], to[d] + 1 == size_[d] ? kOpen : cuts_[d][to[d] + 1]};
                        };
                        StoppedTicks box;
                        for (const auto& [region, across, along] : {std::tuple<Region*, std::size_t, std::size_t>{&box.starts, 0, 2}, {&box.ends, 1, 3}}) {
                            const std::array<double, 2> x = bounds(across), z = bounds(along);
                            (*region)[a_] = x[0], (*region)[a_ + 2] = x[1], (*region)[b_] = z[0], (*region)[b_ + 2] = z[1];
                        }
                        std::tie(box.lifted, box.lifted_past_corner) = lifted_[static_cast<std::size_t>(kind)];
                        out.push_back(std::move(box));
                    }
        return out;
    }
    template <class Test>
    bool all_of(const Index& first, const Index& last, const Test& test) const {
        Index at{};
        for (at[0] = first[0]; at[0] <= last[0]; ++at[0])
            for (at[1] = first[1]; at[1] <= last[1]; ++at[1])
                for (at[2] = first[2]; at[2] <= last[2]; ++at[2])
                    for (at[3] = first[3]; at[3] <= last[3]; ++at[3])
                        if (!test(number(at))) return false;
        return true;
    }

    const std::size_t a_, b_;
    const PlaceMove::Hit& wall_;
    const PlaceMove::Hit* corner_;
    const double from_, to_;
    const bool steps_;
    std::vector<const NumBox*> near_;
    std::array<std::vector<double>, 4> cuts_;
    Index size_{};
    std::vector<int> answers_;  // by cell
    std::vector<bool> done_;    // cells in a box already
    std::vector<Past> lifted_;  // by kind
    std::map<Past, int> kinds_;
};

}  // namespace

std::vector<StoppedTicks> ticks_stopped_at(const std::vector<NumBox>& blocks, const PlaceMove::Hit& wall, const PlaceMove::Hit* corner, double from, double to, bool steps,
                                           const std::vector<Stretch>& known) {
    return Cells(blocks, wall, corner, from, to, steps).run(known);
}

}  // namespace pkc::backward
