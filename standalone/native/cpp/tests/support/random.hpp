// A seeded Mersenne Twister (MT19937, seeded with init_by_array) with the draws the randomized tests use. Its draws
// are pinned (random_test.cpp), so a randomized test checks the same samples on every run and machine.
#pragma once

#include <cstdint>
#include <utility>
#include <vector>

namespace pkc::test {

class Random {
public:
    explicit Random(std::uint64_t seed);

    double random();                                  // uniform in [0, 1), 53 bits
    double uniform(double a, double b);               // a + (b - a) * random()
    std::uint64_t getrandbits(int k);                 // k random bits, k <= 64
    std::int64_t randbelow(std::int64_t n);           // uniform in [0, n) by rejection, n >= 1
    std::int64_t randint(std::int64_t a, std::int64_t b) { return a + randbelow(b - a + 1); }
    std::int64_t randrange(std::int64_t a, std::int64_t b) { return a + randbelow(b - a); }
    template <class T>
    const T& choice(const std::vector<T>& values) { return values.at(static_cast<std::size_t>(randbelow(static_cast<std::int64_t>(values.size())))); }
    template <class T>
    void shuffle(std::vector<T>& values) {  // Fisher-Yates from the back
        for (std::size_t i = values.size(); i-- > 1;) std::swap(values[i], values[static_cast<std::size_t>(randbelow(static_cast<std::int64_t>(i) + 1))]);
    }
    std::vector<std::size_t> sample(std::size_t n, std::size_t k);  // k distinct indices of n, in draw order

private:
    std::uint32_t next();
    std::uint32_t state_[624];
    int index_ = 624;
};

}  // namespace pkc::test
