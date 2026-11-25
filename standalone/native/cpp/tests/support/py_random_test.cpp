#include "support/py_random.hpp"

#include <gtest/gtest.h>

namespace pkc::test {
namespace {

// Expected values printed by CPython 3.12.2's random module for the same seeds and calls.
TEST(PyRandomTests, DrawsWhatPythonDraws) {
    PyRandom r42(42);
    EXPECT_EQ(0.6394267984578837, r42.random());
    EXPECT_EQ(0.025010755222666936, r42.random());
    EXPECT_EQ(0.27502931836911926, r42.random());
    PyRandom r(20261118);
    for (const std::int64_t expected : {10, 3, 5, 1, 0}) EXPECT_EQ(expected, r.randint(0, 10));
    EXPECT_EQ(1, r.choice(std::vector<int>{1, 2}));
    EXPECT_EQ((std::vector<std::size_t>{57, 97, 80, 126, 108, 42, 55, 0, 58, 139, 13, 94, 1, 53, 70}), r.sample(168, 15));
    PyRandom u(12661);
    EXPECT_EQ(-1.7751378838809675, u.uniform(-3.5, 2.25));
    EXPECT_EQ(35u, u.getrandbits(7));
    EXPECT_EQ(7, u.randrange(5, 9));
    PyRandom s(163);
    std::vector<int> values{0, 1, 2, 3, 4, 5, 6, 7, 8, 9};
    s.shuffle(values);
    EXPECT_EQ((std::vector<int>{6, 4, 0, 5, 1, 9, 3, 2, 7, 8}), values);
    EXPECT_EQ(0.5043802970418443, PyRandom((std::uint64_t{1} << 40) + 5).random());
}

}  // namespace
}  // namespace pkc::test
