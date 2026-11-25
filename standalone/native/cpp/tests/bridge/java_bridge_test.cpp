#include <cstddef>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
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

// The Java bridge's replies to every message a gate run sent it (tools/goldens.py java), once per request. Java's
// error text names the Java exception, so an error reply is matched by the native std::invalid_argument alone.
const Value& exchanges() {
    static const Value recorded = golden("java/bridge");
    return key(recorded, "exchanges");
}

std::string action(const Value& request) {
    const Value* name = get(fields(request), "action");
    return name == nullptr ? std::string() : as_text(*name);
}

int replies_like_java(const std::string& kind, const std::function<Value(const Value&)>& native) {
    int checked = 0, index = -1;
    for (const Value& row : items(exchanges())) {
        ++index;
        const Value& request = key(row, "request");
        if (action(request) != kind) continue;
        SCOPED_TRACE("exchange " + std::to_string(index));
        if (const Value* error = get(fields(row), "error")) {
            EXPECT_THROW(native(request), std::invalid_argument) << "Java replied " << as_text(*error);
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
