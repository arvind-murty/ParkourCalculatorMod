// The ways to arrive on a place, many asked about at once.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <map>
#include <optional>
#include <utility>
#include <vector>

#include "pkc/search/backward/list.hpp"

namespace pkc::backward {

// The ways to arrive on a place in groups, each split in two halves down to the single ways. A solve only knows an arrival by
// where its tick starts, where it ends and what it keeps. So no way of a group leads to more than the boxes around all their
// starts and ends do.
struct Groups {
    struct Group {
        Arrival around;  // for a single way the arrival's own boxes
        std::optional<std::array<int, 2>> halves;
    };
    std::vector<Group> groups;
    std::vector<int> whole;  // those that are no half of another

    explicit Groups(const std::vector<Arrival>& arrivals) {
        std::map<double, std::vector<Arrival>> alike;  // by what the tick keeps
        for (const Arrival& a : arrivals) {
            Arrival boxes;
            boxes.stood = a.stood, boxes.begin = a.begin, boxes.keeps = a.keeps;
            if (one_place(a))
                whole.push_back(add({boxes, {}}));  // its solve isn't the one of a box
            else
                alike[a.keeps].push_back(boxes);
        }
        for (auto& [keeps, ways] : alike) whole.push_back(group(ways.begin(), ways.end()));
    }

private:
    using Ways = std::vector<Arrival>::iterator;

    int add(Group g) {
        groups.push_back(std::move(g));
        return static_cast<int>(groups.size()) - 1;
    }

    int group(Ways first, Ways last) {
        Group out{*first, {}};
        if (last - first == 1) return add(out);
        const auto widen = [](Rect& box, const Rect& by) {
            for (std::size_t a = 0; a < 2; ++a) box[a] = std::min(box[a], by[a]), box[a + 2] = std::max(box[a + 2], by[a + 2]);
        };
        for (Ways w = first; w != last; ++w) widen(out.around.stood, w->stood), widen(out.around.begin, w->begin);
        const Rect& box = out.around.begin;
        const std::size_t axis = box[2] - box[0] >= box[3] - box[1] ? 0 : 1;  // halved along its longer side
        std::stable_sort(first, last, [&](const Arrival& a, const Arrival& b) { return a.begin[axis] + a.begin[axis + 2] < b.begin[axis] + b.begin[axis + 2]; });
        const Ways middle = first + (last - first) / 2;
        const int left = group(first, middle), right = group(middle, last);
        out.halves = {left, right};
        return add(out);
    }
};

inline constexpr double kPi = 3.14159265358979;
inline constexpr int kDirections = 16;  // the fastest arrivals are looked for in so many

// The most speed the last tick of a move leaves toward `angle`, from one way to arrive at `speed`: 0 unless feasible.
struct MostSpeed {
    TickVerdict verdict;
    double speed;
};
MostSpeed most_speed(const PlaceMoves& all, int move, const Arrival& arrival, double speed, double angle);

}  // namespace pkc::backward
