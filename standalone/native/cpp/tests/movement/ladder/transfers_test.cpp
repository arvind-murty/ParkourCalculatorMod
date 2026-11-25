#include "pkc/movement/ladder/transfers.hpp"

#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/io/store.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/validation/numerical.hpp"
#include "schema.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

const std::string kStandalone = std::string(PKC_TEST_FIXTURES) + "/../..";

// tests/support/paths.AUTONOMY_DATA / relative: fixtures/ under tests/fixtures/movement, experiments/ under research.
std::string recorded(const std::string& relative) {
    if (relative.rfind("fixtures/", 0) == 0) return kStandalone + "/tests/fixtures/movement/" + relative.substr(9);
    if (relative.rfind("experiments/", 0) == 0) return kStandalone + "/research/" + relative.substr(12);
    throw std::invalid_argument("Unrecognized recorded fixture location: " + relative);
}

std::string file_sha256(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("cannot read " + path);
    const std::string bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    return sha256_hex(bytes);
}

// PythonCompiler.check_scene under the native core, as validation/scene.check_geometry calls it.
SolveHooks compiler() {
    SolveHooks h;
    h.check_scene = [](const Value& geometry, const Value& positions, const Value& movement, const Value& ground,
                       double seconds, const Value& contacts, const Object& contract) {
        for (const auto& [name, _] : contract)
            if (name != "sneak" && name != "ladderTicks" && name != "velocities" && name != "friction")
                throw std::invalid_argument("Unsupported scene contract");
        Object message{{"action", text("sceneCheck")}, {"scene", geometry},        {"positions", positions},
                       {"movement", movement},         {"expectedGround", ground},
                       {"contacts", is_null(contacts) ? array({}) : contacts}};
        for (const auto& [name, v] : contract) put(message, name, v);
        return check_scene(object(message), seconds);
    };
    return h;
}

bool any_between(const Value& list, std::size_t from, std::size_t before_end) {  // any(list[from:-before_end])
    const Array& all = items(list);
    for (std::size_t t = from; t + before_end < all.size(); ++t)
        if (py_truthy(all[t])) return true;
    return false;
}

std::int64_t count_true(const Value& list) {  // sum(list)
    std::int64_t n = 0;
    for (const Value& v : items(list)) n += py_truthy(v);
    return n;
}

// ---- LongLadderChainTests (tests/unit/movement/test_long_ladder_chains.py; Python skips it without PKC_IPOPT_PYTHON,
// this one runs no IPOPT)

TEST(LongLadderChainTests, SavedColdThreeAndPrescribedFiveClimbsRevalidateFullScene) {
    const std::vector<std::tuple<std::string, std::size_t, std::int64_t>> cases{{"three-climbing-ladders", 3, 50},
                                                                                 {"five-climbing-ladders", 5, 99}};
    for (const auto& [name, count, ticks] : cases) {
        SCOPED_TRACE(name);
        const Value e = read_json(recorded("experiments/contact-combinations/" + name + ".json"));
        EXPECT_EQ(as_text(key(e, "fixtureSha256")), file_sha256(recorded(as_text(key(e, "fixture")))));
        const Value p = prepare_problem(key(e, "problem"));
        const Value c = validate(p, key(key(e, "candidate"), "yaw"));
        EXPECT_TRUE(py_truthy(key(c, "feasible")));
        EXPECT_TRUE(py_eq(key(key(e, "candidate"), "positions"), key(c, "positions")));
        EXPECT_TRUE(py_eq(key(key(e, "candidate"), "velocity"), key(c, "velocity")));
        EXPECT_TRUE(py_eq(key(key(e, "candidate"), "y"), key(c, "y")));
        EXPECT_TRUE(py_eq(integer_value(ticks), key(key(e, "plan"), "ticks")));
        const Value& events = key(key(e, "route"), "ladderEvents");
        EXPECT_EQ(count, items(events).size());
        bool climbs = true;
        for (const Value& v : items(events)) climbs = climbs && count_true(key(key(v, "schedule"), "hit")) >= 2;
        EXPECT_TRUE(climbs);
        EXPECT_FALSE(any_between(key(c, "onGround"), 1, 1));
        EXPECT_EQ(1, count_true(key(key(e, "plan"), "jump")));
        const Object vertical{{"vertical", key(p, "vertical")}, {"y", key(c, "y")}, {"vy", key(c, "vy")},
                              {"onGround", key(c, "onGround")}};
        EXPECT_TRUE(py_truthy(key(check_geometry(key(e, "geometry"), fields(key(e, "plan")), fields(key(e, "candidate")),
                                                 vertical, compiler(), 5),
                                  "feasible")));
    }
}

}  // namespace
}  // namespace pkc
