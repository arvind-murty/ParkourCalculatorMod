#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include <gtest/gtest.h>

#include "pkc/coefficients.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/scene/static_collision.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::golden;
using test::identical;
using test::key;

// The Java bridge's replies to every message a gate run sent it (tools/goldens.py java), once per request.
const Value& recorded() {
    static const Value set = golden("java/bridge");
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
    EXPECT_GT(replies_like_java("sceneCheck", [](const Value& request) { return check_scene(request, std::nullopt); }),
              0);
}

TEST(JavaBridgeTests, FootprintsReplyLikeJava) {
    EXPECT_GT(replies_like_java("footprints", [](const Value& request) { return footprints_reply(request, false); }), 0);
}

TEST(JavaBridgeTests, StandingFootprintsReplyLikeJava) {
    EXPECT_GT(replies_like_java("standingFootprints",
                                [](const Value& request) { return footprints_reply(request, true); }),
              0);
}

}  // namespace
}  // namespace pkc
