#include "pkc/constraints/hit_events.hpp"

#include <optional>
#include <set>
#include <stdexcept>
#include <string>

#include <gtest/gtest.h>

#include "pkc/scene/route.hpp"
#include "schema.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

bool ends_with(const std::string& s, const std::string& suffix) {
    return s.size() >= suffix.size() && s.compare(s.size() - suffix.size(), suffix.size(), suffix) == 0;
}

TEST(HitEventTests, RelativeHitAndAllAvoidanceRowsFollowInsertedRuns) {
    const Value route = prepare_route(json(R"({"version": 1, "initial": {"position": [0.5, 1, 0.5], "velocity": [0, 0, 0]},
        "blocks": [{"bounds": [0, 1, 0, 1], "top": 1}, {"bounds": [0, 1, 2, 3], "top": 1}],
        "airtimes": [12], "sharedMovement": true,
        "hitEvents": [{"leg": 0, "offset": 2, "axis": "X", "direction": 1, "plane": 1.699999988079071,
                       "box": [2, 0, -1, 3, 5, 2], "solidIndex": 2,
                       "avoidOffsets": [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]}]})"));
    const Value first = schedule(route, {0}), later = schedule(route, {3});
    EXPECT_TRUE(py_eq(json("3"), key(items(key(first, "contacts")).at(0), "state")));
    EXPECT_TRUE(py_eq(json("6"), key(items(key(later, "contacts")).at(0), "state")));
    std::set<std::int64_t> avoid;
    std::optional<std::int64_t> reverse;
    for (const Value& r : items(key(later, "walls"))) {
        const std::string& name = as_text(key(r, "name"));
        if (ends_with(name, ":avoid")) avoid.insert(as_int(key(r, "t1")));
        if (!reverse && ends_with(name, ":reverse")) reverse = as_int(key(r, "t1"));
    }
    std::set<std::int64_t> expected;
    for (std::int64_t t = 0; t < 16; ++t) expected.insert(t);
    EXPECT_EQ(expected, avoid);
    ASSERT_TRUE(reverse);
    EXPECT_EQ(7, *reverse);
    EXPECT_TRUE(py_eq(json("[]"), key(schedule(route, {3}, "run"), "contacts")));
    Object invalid = fields(route);
    Array hits = items(at(invalid, "hitEvents"));
    hits[0] = object(with(fields(hits[0]), "offset", integer_value(11)));
    put(invalid, "hitEvents", array(hits));
    EXPECT_THROW(prepare_route(object(invalid)), std::invalid_argument);
}

}  // namespace
}  // namespace pkc
