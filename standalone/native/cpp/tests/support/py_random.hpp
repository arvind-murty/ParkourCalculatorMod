// Python's random.Random (CPython 3.12): the same Mersenne Twister, seeding and draws, so a ported random property
// test checks exactly the samples the Python test checked.
#pragma once

#include <cstdint>
#include <utility>
#include <vector>

namespace pkc::test {

class PyRandom {
public:
    explicit PyRandom(std::uint64_t seed);  // random.Random(seed) for a non-negative int seed

    double random();                                  // random.random()
    double uniform(double a, double b);               // random.uniform(a, b)
    std::uint64_t getrandbits(int k);                 // random.getrandbits(k), k <= 64
    std::int64_t randbelow(std::int64_t n);           // random._randbelow(n), n >= 1
    std::int64_t randint(std::int64_t a, std::int64_t b) { return a + randbelow(b - a + 1); }
    std::int64_t randrange(std::int64_t a, std::int64_t b) { return a + randbelow(b - a); }
    template <class T>
    const T& choice(const std::vector<T>& values) { return values.at(static_cast<std::size_t>(randbelow(static_cast<std::int64_t>(values.size())))); }
    template <class T>
    void shuffle(std::vector<T>& values) {  // random.shuffle
        for (std::size_t i = values.size(); i-- > 1;) std::swap(values[i], values[static_cast<std::size_t>(randbelow(static_cast<std::int64_t>(i) + 1))]);
    }
    std::vector<std::size_t> sample(std::size_t n, std::size_t k);  // the indices random.sample(population, k) takes

private:
    std::uint32_t next();
    std::uint32_t state_[624];
    int index_ = 624;
};

}  // namespace pkc::test
