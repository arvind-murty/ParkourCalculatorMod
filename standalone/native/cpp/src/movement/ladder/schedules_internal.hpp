// File-local parts of schedules.cpp that the C++ tests reach.
#pragma once

#include <algorithm>
#include <cstdint>
#include <optional>
#include <set>
#include <utility>
#include <vector>

#include "../../schema.hpp"

namespace pkc {

// sneak_patterns(ticks, eligible, first_clamped): seeds first, then every subset by size, as a lazy stream.
class SneakPatterns {
public:
    SneakPatterns(std::int64_t ticks, std::vector<std::int64_t> eligible, std::optional<std::int64_t> first_clamped)
        : ticks_(ticks), eligible_(std::move(eligible)), first_clamped_(first_clamped) {}

    std::optional<std::vector<bool>> next() {
        if (!started_) start();
        while (seed_ < seeds_.size()) {
            const std::vector<bool>& bits = seeds_[seed_++];
            if (seen_.insert(bits).second) return mask(bits);
        }
        while (count_ <= size_) {
            if (!chosen_) {
                chosen_.emplace();
                for (std::size_t i = 0; i < count_; ++i) chosen_->push_back(i);
            } else if (!advance()) {
                ++count_;
                chosen_.reset();
                continue;
            }
            std::vector<bool> bits(size_, false);
            for (const std::size_t i : *chosen_) bits[i] = true;
            if (!seen_.count(bits)) return mask(bits);
        }
        return std::nullopt;
    }

private:
    void start() {
        started_ = true;
        integer(integer_value(ticks_), "ticks", 1, 200);
        for (const std::int64_t tick : eligible_) integer(integer_value(tick), "Sneak input", 0, ticks_ - 1);
        if (std::set<std::int64_t>(eligible_.begin(), eligible_.end()).size() != eligible_.size())
            fail("Duplicate Sneak input");
        if (first_clamped_) integer(integer_value(*first_clamped_), "first clamped input", 0, ticks_ - 1);
        ordered_ = eligible_;
        std::sort(ordered_.rbegin(), ordered_.rend());
        const bool clamped = first_clamped_ && std::count(ordered_.begin(), ordered_.end(), *first_clamped_);
        if (clamped) {
            ordered_.erase(std::find(ordered_.begin(), ordered_.end(), *first_clamped_));
            ordered_.insert(ordered_.begin(), *first_clamped_);
        }
        size_ = ordered_.size();
        std::vector<std::int64_t> ascending = eligible_;
        std::sort(ascending.begin(), ascending.end());
        const std::set<std::int64_t> upper(ascending.begin() + static_cast<std::ptrdiff_t>(size_ / 2), ascending.end());
        const auto where = [&](auto selected) {
            std::vector<bool> bits(size_);
            for (std::size_t i = 0; i < size_; ++i) bits[i] = selected(ordered_[i]);
            return bits;
        };
        seeds_.push_back(std::vector<bool>(size_, false));
        if (clamped) {
            std::vector<bool> first(size_, false);
            first[0] = true;
            seeds_.push_back(first);
        }
        seeds_.push_back(std::vector<bool>(size_, true));
        seeds_.push_back(where([](std::int64_t t) { return t % 2 == 0; }));
        seeds_.push_back(where([](std::int64_t t) { return t % 2 != 0; }));
        seeds_.push_back(where([&](std::int64_t t) { return upper.count(t) > 0; }));
    }

    bool advance() {  // the next combination's indices, in lexicographic order
        std::vector<std::size_t>& c = *chosen_;
        std::size_t i = count_;
        while (i > 0 && c[i - 1] == i - 1 + size_ - count_) --i;
        if (i == 0) return false;
        ++c[i - 1];
        for (std::size_t j = i; j < count_; ++j) c[j] = c[j - 1] + 1;
        return true;
    }

    std::vector<bool> mask(const std::vector<bool>& bits) const {
        std::vector<bool> out(static_cast<std::size_t>(ticks_), false);
        for (std::size_t i = 0; i < size_; ++i)
            if (bits[i]) out[static_cast<std::size_t>(ordered_[i])] = true;
        return out;
    }

    std::int64_t ticks_;
    std::vector<std::int64_t> eligible_;
    std::optional<std::int64_t> first_clamped_;
    bool started_ = false;
    std::vector<std::int64_t> ordered_;
    std::size_t size_ = 0;
    std::vector<std::vector<bool>> seeds_;
    std::size_t seed_ = 0;
    std::set<std::vector<bool>> seen_;
    std::size_t count_ = 0;
    std::optional<std::vector<std::size_t>> chosen_;
};

}  // namespace pkc
