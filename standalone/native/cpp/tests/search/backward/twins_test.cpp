#include "pkc/search/backward/twins.hpp"

#include <optional>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "support/backward.hpp"

namespace pkc::backward {
namespace {

TEST(BackwardTwinsTests, ABlipHasThePlainLandingInAsManyTicks) {
    const PlaceMoves all = test::every_move(test::stairs(), {"start", "goal"});
    int over = 0, onto = 0;
    for (const PlaceMove& m : all.moves) {
        const std::optional<std::string> touched = touched_at_the_end(all, m);
        const bool pretend = all.place(m.to).pretend();
        if (pretend) EXPECT_TRUE(touched) << m.made->name;
        if (!touched) {
            EXPECT_FALSE(plain_landing(all, m)) << m.made->name;
            continue;
        }
        ++(pretend ? over : onto);
        const std::optional<int> landing = plain_landing(all, m);
        ASSERT_TRUE(landing) << in_words(all, {static_cast<int>(&m - all.moves.data())});
        const PlaceMove& plain = all.move(*landing);
        EXPECT_EQ(m.from, plain.from);
        EXPECT_EQ(*touched, all.place(plain.to).launch.face);
        EXPECT_FALSE(all.place(plain.to).pretend());
        EXPECT_EQ(m.ticks, plain.ticks);
        EXPECT_EQ(m.made->pushes, plain.made->pushes);
        EXPECT_FALSE(touched_at_the_end(all, plain));
    }
    EXPECT_GT(over, 0);
    EXPECT_GT(onto, 0);  // steps up from `low` onto `high` as it lands
}

TEST(BackwardTwinsTests, ALandingThatDiffersIsNone) {
    // Another number of ticks (as under a ceiling), a weaker push, narrower limits or another place: each alone is enough.
    const PlaceMoves all = test::every_move(test::stairs(), {"start", "goal"});
    for (std::size_t id = 0; id < all.moves.size(); ++id) {
        if (!all.place(all.moves[id].to).pretend()) continue;
        const int landing = plain_landing(all, all.moves[id]).value();
        const auto without = [&](const auto& change) {
            PlaceMoves other = all;
            // Every landing on that face from there, so that no other one stands in.
            for (const int m : all.out_of[static_cast<std::size_t>(all.moves[id].from)])
                if (all.move(m).to == all.move(landing).to) change(other.moves[static_cast<std::size_t>(m)]);
            return !plain_landing(other, other.moves[id]);
        };
        EXPECT_TRUE(without([](PlaceMove& m) { ++m.ticks; }));
        const auto without_made = [&](const auto& change) { return without([&](PlaceMove& m) { test::remake(m, change); }); };
        EXPECT_TRUE(without_made([](MadeMove& m) { m.pushes.back() *= .5; }));
        EXPECT_TRUE(without_made([](MadeMove& m) { m.limits.push_back({0, m.ticks, 0., 0.}); }));
        EXPECT_TRUE(without([&](PlaceMove& m) { m.to = all.goal; }));
        EXPECT_FALSE(without_made([](MadeMove& m) { m.limits.clear(); }));  // wider is fine
    }
}

}  // namespace
}  // namespace pkc::backward
