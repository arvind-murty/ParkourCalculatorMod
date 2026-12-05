// Sorted distinct values: of equal items (such as 0.0 and -0.0) the first one seen stays.
#pragma once

#include <algorithm>
#include <vector>

namespace pkc {

template <class T>
std::vector<T> sorted_set(std::vector<T> items) {
    std::stable_sort(items.begin(), items.end());
    items.erase(std::unique(items.begin(), items.end()), items.end());
    return items;
}

}  // namespace pkc
