#include "support/py_random.hpp"

#include <cmath>
#include <set>
#include <stdexcept>

namespace pkc::test {
namespace {

constexpr int kN = 624, kM = 397;

}  // namespace

PyRandom::PyRandom(std::uint64_t seed) {
    std::vector<std::uint32_t> key;
    do {
        key.push_back(static_cast<std::uint32_t>(seed));
        seed >>= 32;
    } while (seed);
    // init_genrand(19650218), then init_by_array(key), as CPython's random_seed does for an int.
    state_[0] = 19650218U;
    for (int i = 1; i < kN; ++i) state_[i] = 1812433253U * (state_[i - 1] ^ (state_[i - 1] >> 30)) + static_cast<std::uint32_t>(i);
    int i = 1;
    std::size_t j = 0;
    for (std::size_t k = std::max<std::size_t>(kN, key.size()); k; --k) {
        state_[i] = (state_[i] ^ ((state_[i - 1] ^ (state_[i - 1] >> 30)) * 1664525U)) + key[j] + static_cast<std::uint32_t>(j);
        ++i;
        ++j;
        if (i >= kN) {
            state_[0] = state_[kN - 1];
            i = 1;
        }
        if (j >= key.size()) j = 0;
    }
    for (int k = kN - 1; k; --k) {
        state_[i] = (state_[i] ^ ((state_[i - 1] ^ (state_[i - 1] >> 30)) * 1566083941U)) - static_cast<std::uint32_t>(i);
        if (++i >= kN) {
            state_[0] = state_[kN - 1];
            i = 1;
        }
    }
    state_[0] = 0x80000000U;
}

std::uint32_t PyRandom::next() {
    if (index_ >= kN) {
        for (int k = 0; k < kN; ++k) {
            const std::uint32_t y = (state_[k] & 0x80000000U) | (state_[(k + 1) % kN] & 0x7fffffffU);
            state_[k] = state_[(k + kM) % kN] ^ (y >> 1) ^ ((y & 1U) ? 0x9908b0dfU : 0U);
        }
        index_ = 0;
    }
    std::uint32_t y = state_[index_++];
    y ^= y >> 11;
    y ^= (y << 7) & 0x9d2c5680U;
    y ^= (y << 15) & 0xefc60000U;
    return y ^ (y >> 18);
}

double PyRandom::random() {
    const std::uint32_t a = next() >> 5, b = next() >> 6;
    return (a * 67108864.0 + b) * (1.0 / 9007199254740992.0);
}

double PyRandom::uniform(double a, double b) { return a + (b - a) * random(); }

std::uint64_t PyRandom::getrandbits(int k) {
    if (k <= 0) return 0;
    if (k <= 32) return next() >> (32 - k);
    if (k > 64) throw std::invalid_argument("getrandbits above 64 bits");
    const std::uint64_t low = next(), high = next() >> (64 - k);
    return low | (high << 32);
}

std::int64_t PyRandom::randbelow(std::int64_t n) {
    if (n <= 0) throw std::invalid_argument("randbelow needs n >= 1");
    int k = 0;
    for (std::uint64_t m = static_cast<std::uint64_t>(n); m; m >>= 1) ++k;
    std::uint64_t r = getrandbits(k);
    while (r >= static_cast<std::uint64_t>(n)) r = getrandbits(k);
    return static_cast<std::int64_t>(r);
}

std::vector<std::size_t> PyRandom::sample(std::size_t n, std::size_t k) {
    if (k > n) throw std::invalid_argument("sample larger than population");
    std::size_t setsize = 21;
    if (k > 5) setsize += static_cast<std::size_t>(std::pow(4.0, std::ceil(std::log(static_cast<double>(k * 3)) / std::log(4.0))));
    std::vector<std::size_t> result(k);
    if (n <= setsize) {
        std::vector<std::size_t> pool(n);
        for (std::size_t i = 0; i < n; ++i) pool[i] = i;
        for (std::size_t i = 0; i < k; ++i) {
            const auto j = static_cast<std::size_t>(randbelow(static_cast<std::int64_t>(n - i)));
            result[i] = pool[j];
            pool[j] = pool[n - i - 1];
        }
        return result;
    }
    std::set<std::size_t> selected;
    for (std::size_t i = 0; i < k; ++i) {
        auto j = static_cast<std::size_t>(randbelow(static_cast<std::int64_t>(n)));
        while (selected.count(j)) j = static_cast<std::size_t>(randbelow(static_cast<std::int64_t>(n)));
        selected.insert(j);
        result[i] = j;
    }
    return result;
}

}  // namespace pkc::test
