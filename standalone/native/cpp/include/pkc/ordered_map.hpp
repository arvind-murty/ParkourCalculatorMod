// A map that keeps insertion order, for state whose iteration order decides what runs next.
// It is saved as a JSON object; a key that is not a string is saved in its codec text form (codec.hpp TextCodec).
#pragma once

#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace pkc {

template <class T, class K = std::string>
struct OrderedMap {
    std::vector<std::pair<K, T>> items;

    template <class Q>
    T* find(const Q& key) {
        for (auto& [name, value] : items)
            if (name == key) return &value;
        return nullptr;
    }
    template <class Q>
    const T* find(const Q& key) const {
        return const_cast<OrderedMap*>(this)->find(key);
    }
    template <class Q>
    bool contains(const Q& key) const {
        return find(key) != nullptr;
    }

    // d[key]: the existing entry, or a default one appended.
    template <class Q>
    T& operator[](const Q& key) {
        if (T* found = find(key)) return *found;
        items.emplace_back(K(key), T{});
        return items.back().second;
    }

    bool operator==(const OrderedMap& other) const { return items == other.items; }  // same entries, same order
    bool operator!=(const OrderedMap& other) const { return !(*this == other); }
};

}  // namespace pkc
