// Sorted distinct number tuples: value-equal items (1 == 1.0) keep the
// first one seen, then the rest sort by value.
#pragma once

#include <algorithm>
#include <array>
#include <vector>

#include "pkc/program.hpp"

namespace pkc {

template <std::size_t N>
bool value_less(const std::array<double, N>& a, const std::array<double, N>& b) {
    for (std::size_t i = 0; i < N; ++i) {
        if (a[i] < b[i]) return true;
        if (b[i] < a[i]) return false;
    }
    return false;
}

template <std::size_t N>
bool value_equal(const std::array<double, N>& a, const std::array<double, N>& b) {
    for (std::size_t i = 0; i < N; ++i)
        if (a[i] != b[i]) return false;
    return true;
}

template <std::size_t N>
std::vector<std::array<double, N>> sorted_set(const std::vector<std::array<double, N>>& items) {
    std::vector<std::array<double, N>> out;
    for (const auto& item : items)
        if (std::none_of(out.begin(), out.end(), [&](const auto& seen) { return value_equal(seen, item); }))
            out.push_back(item);
    std::stable_sort(out.begin(), out.end(), value_less<N>);
    return out;
}

inline std::vector<double> sorted_set(const std::vector<double>& items) {
    std::vector<double> out;
    for (const auto& item : items)
        if (std::none_of(out.begin(), out.end(), [&](double seen) { return seen == item; }))
            out.push_back(item);
    std::stable_sort(out.begin(), out.end(), [](double a, double b) { return a < b; });
    return out;
}

}  // namespace pkc
