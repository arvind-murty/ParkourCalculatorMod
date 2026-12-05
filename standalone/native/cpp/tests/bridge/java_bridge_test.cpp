#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/coefficients.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/vertical.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::expected;
using test::identical;
using test::json;
using test::key;

// The Java movement compiler's reply to every message the solver sends it, once per request.
const Value& recorded() {
    static const Value set = expected("movement-compiler");
    return set;
}

const Value& exchanges() { return key(recorded(), "exchanges"); }

std::string action(const Value& request) {
    const Value* name = get(fields(request), "action");
    return name == nullptr ? std::string() : as_text(*name);
}

// Java's error text is the Java exception's toString(); the shared text follows the IllegalArgumentException class
// name. `nativeError` names the refusal where Java differs: an out-of-domain forward Java answers, or a request Java
// rejects at a later check.
std::string native_error(const Value& row) {
    if (const Value* text = get(fields(row), "nativeError")) return as_text(*text);
    constexpr std::string_view prefix = "java.lang.IllegalArgumentException: ";
    const std::string& java = as_text(key(row, "error"));
    EXPECT_EQ(0U, java.rfind(prefix, 0)) << java;
    return java.substr(std::min(java.size(), prefix.size()));
}

int replies_like_java(const std::string& kind, const std::function<Value(const Value&)>& native) {
    int checked = 0, index = -1;
    for (const Value& row : items(exchanges())) {
        ++index;
        const Value& request = key(row, "request");
        if (action(request) != kind) continue;
        SCOPED_TRACE("exchange " + std::to_string(index));
        if (get(fields(row), "error") != nullptr || get(fields(row), "nativeError") != nullptr) {
            const std::string expected = native_error(row);
            try {
                native(request);
                ADD_FAILURE() << "no error; expected " << expected;
            } catch (const std::invalid_argument& raised) {
                EXPECT_EQ(expected, raised.what());
            }
        } else {
            EXPECT_TRUE(identical(key(row, "reply"), native(request)));
        }
        ++checked;
    }
    return checked;
}

Value footprints_reply(const Value& request, bool standing) {
    Object reply;
    put(reply, "footprints", route_footprints(key(request, "blocks"), standing));
    put(reply, "geometryModel", text("ConstraintDeriver.deriveFootprint:legacy"));
    return object(std::move(reply));
}

TEST(JavaBridgeTests, EveryRecordedMessageHasANativeCounterpart) {
    std::size_t known = 0;
    for (const Value& row : items(exchanges())) {
        const std::string kind = action(key(row, "request"));
        known += kind.empty() || kind == "sceneCheck" || kind == "footprints" || kind == "standingFootprints";
    }
    EXPECT_EQ(items(exchanges()).size(), known);
}

TEST(JavaBridgeTests, OutOfDomainForwardsAreTheMarkedRows) {
    std::int64_t marked = 0;
    for (const Value& row : items(exchanges())) marked += get(fields(row), "outOfDomainForward") != nullptr;
    EXPECT_GT(marked, 0);
    EXPECT_TRUE(identical(key(recorded(), "outOfDomainForwards"), integer_value(marked)));
}

TEST(JavaBridgeTests, CoefficientsReplyLikeJava) {
    EXPECT_GT(replies_like_java("", [](const Value& request) { return compile_coefficients(request); }), 0);
}

TEST(JavaBridgeTests, SceneChecksReplyLikeJava) {
    // A native clip also names its move's direction and where the move stopped (the solver keys hits by face), which
    // Java's reply lacks.
    const auto java_fields = [](const Value& request) {
        Object reply = fields(check_scene(request, std::nullopt));
        if (const Value* clips = get(reply, "clips")) {
            Array kept;
            for (const Value& clip : items(*clips)) {
                Object c;
                for (const auto& [k, v] : fields(clip))
                    if (k != "direction" && k != "position") c.emplace_back(k, v);
                kept.push_back(object(std::move(c)));
            }
            put(reply, "clips", array(std::move(kept)));
        }
        return object(std::move(reply));
    };
    EXPECT_GT(replies_like_java("sceneCheck", java_fields), 0);
}

TEST(JavaBridgeTests, FootprintsReplyLikeJava) {
    EXPECT_GT(replies_like_java("footprints", [](const Value& request) { return footprints_reply(request, false); }), 0);
}

TEST(JavaBridgeTests, StandingFootprintsReplyLikeJava) {
    EXPECT_GT(replies_like_java("standingFootprints",
                                [](const Value& request) { return footprints_reply(request, true); }),
              0);
}


// ---- the compiler services: support edges and request dispatch

TEST(CompilerServiceTests, SupportEdgesAreTheExactStrictOverlapLimits) {
    const double half = f32(0.6) / 2;  // half the player's width
    for (const auto& [lo, hi] : std::vector<std::pair<double, double>>{{0, 1}, {half, 2}, {-1, -half}, {-half, half},
                                                                        {729, 730}, {-1095.5, -1093}, {1e9, 1e9 + 1},
                                                                        {-2.5e-17, 3e-17}}) {
        SCOPED_TRACE(std::to_string(lo) + " " + std::to_string(hi));
        const auto [first, last] = support_center_interval(lo, hi);
        const auto supports = [&, lo = lo, hi = hi](double center) { return center + half > lo && center - half < hi; };
        EXPECT_TRUE(supports(first) && supports(last));
        EXPECT_FALSE(supports(std::nextafter(first, -INFINITY)));
        EXPECT_FALSE(supports(std::nextafter(last, INFINITY)));
    }
}

// A footprints message goes to route_footprints, a sceneCheck to check_scene and any other message to the coefficient
// compiler.
TEST(CompilerServiceTests, MalformedRequestsAreInvalidArguments) {
    const Value scene = json(R"({"version": 1, "profile": "minecraft-1.8.9", "bounds": [-5, -4, -5, 5, 7, 5],
                                 "solids": [[-4, -1, -4, 4, 0, 4]]})");
    const Value footprints = json(R"({"action": "footprints", "blocks": [{"top": 0}, {"top": 0}]})");
    EXPECT_THROW(route_footprints(key(footprints, "blocks"), false), std::invalid_argument);
    Object check = fields(json(R"({"action": "sceneCheck", "positions": [[0, 0, 0]], "movement": [[0, 0]],
                                   "expectedGround": [true, true]})"));
    put(check, "scene", scene);
    EXPECT_THROW(check_scene(object(check), 5.), std::invalid_argument);
    EXPECT_THROW(compile_coefficients(json(R"({"grounded": [true], "jump": [true], "inputs": {"forward": 0.5, "strafe": 0.0}})")),
                 std::invalid_argument);
}

}  // namespace
}  // namespace pkc
