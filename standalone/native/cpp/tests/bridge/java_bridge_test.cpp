#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/coefficients.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/vertical.hpp"
#include "coefficient_records.hpp"
#include "schema.hpp"
#include "support/values.hpp"
#include "value_ops.hpp"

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
    EXPECT_GT(replies_like_java("",
                                [](const Value& request) {
                                    return codec::encode(compile_coefficients(
                                        codec::from_value<CoefficientRequest>(request, "request")));
                                }),
              0);
}

// A recorded scene's face table, each solid named "s<index>"; a scene whose solids do not make one gets the empty
// table (its check fails validating them, before any collision).
SceneGeometry face_table(const Value& request) {
    try {
        const Value& solids = key(key(request, "scene"), "solids");
        std::vector<std::string> ids;
        for (std::size_t i = 0; i < items(solids).size(); ++i) ids.push_back("s" + std::to_string(i));
        return SceneGeometry(codec::from_value<std::vector<Box>>(solids, "solids"), std::move(ids));
    } catch (const std::exception&) {
        return SceneGeometry(std::vector<Box>{}, {});
    }
}

std::int64_t solid_index(const Value& scene, const Value& box) {
    const Array& solids = items(key(scene, "solids"));
    const auto found = std::find_if(solids.begin(), solids.end(), [&](const Value& s) { return json_equal(s, box); });
    if (found == solids.end()) throw std::logic_error("A recorded box is not a solid of its scene");
    return found - solids.begin();
}

// The faces of `geometry` holding solid `solid` on `axis` facing `sign`.
std::vector<const Face*> faces_holding(const SceneGeometry& geometry, std::int64_t solid, int axis, std::int64_t sign) {
    std::vector<const Face*> out;
    for (const Face& f : geometry.faces(axis, sign))
        if (std::binary_search(f.members.begin(), f.members.end(), solid)) out.push_back(&f);
    return out;
}

// The request with each recorded contact naming the face its boxes lie on: a step or case contact the top it steps onto,
// any other the face toward its move on its axis. Null when one contact's boxes lie on several faces.
std::optional<Value> named_contacts(const SceneGeometry& geometry, const Value& request) {
    Object out = fields(request);
    const Value* contacts = get(out, "contacts");
    if (!contacts || !is_list(*contacts)) return object(std::move(out));
    Array named;
    for (const Value& c : items(*contacts)) {
        Object contact = fields(c);
        if (const Value* boxes = get(contact, "boxes")) {
            const int axis = static_cast<int>(as_int(at(contact, "axis")));
            const std::int64_t sign = -as_int(at(contact, "direction"));
            std::set<std::string> faces;
            for (const Value& box : items(*boxes))
                for (const Face* f : faces_holding(geometry, solid_index(key(request, "scene"), box), axis, sign))
                    if (std::abs(f->plane - num(at(contact, "plane"))) <= 1e-9 || get(contact, "movementCase"))
                        faces.insert(f->name);
            if (faces.size() != 1) {
                std::string names;
                for (const std::string& f : faces) names += " [" + f + "]";
                ADD_FAILURE() << "contact " << canonical_json(c) << " lies on " << faces.size() << " faces:" << names;
                return std::nullopt;
            }
            erase(contact, "boxes");
            put(contact, "face", text(*faces.begin()));
        }
        named.push_back(object(std::move(contact)));
    }
    put(out, "contacts", array(std::move(named)));
    return object(std::move(out));
}

TEST(JavaBridgeTests, SceneChecksReplyLikeJava) {
    // The native check collides with the face table and names faces where Java names boxes: verdicts, reasons, ticks,
    // mismatch flags and errors agree exactly, positions and errors within 1e-9 (the point against expanded faces
    // rounds differently), and each clip's axis agrees with Java's and its face holds Java's box.
    int checked = 0, index = -1, split = 0;
    for (const Value& row : items(exchanges())) {
        ++index;
        const Value& request = key(row, "request");
        if (action(request) != "sceneCheck") continue;
        SCOPED_TRACE("exchange " + std::to_string(index));
        ++checked;
        const SceneGeometry geometry = face_table(request);
        const std::optional<Value> native_request = named_contacts(geometry, request);
        if (!native_request) {
            ++split;
            continue;
        }
        if (get(fields(row), "error") != nullptr || get(fields(row), "nativeError") != nullptr) {
            const std::string expected = native_error(row);
            try {
                check_scene(geometry, *native_request, std::nullopt);
                ADD_FAILURE() << "no error; expected " << expected;
            } catch (const std::invalid_argument& raised) {
                EXPECT_EQ(expected, raised.what());
            }
            continue;
        }
        const Value java = key(row, "reply"), native = check_scene(geometry, *native_request, std::nullopt);
        if (!identical(key(java, "feasible"), key(native, "feasible")) ||
            !identical(get_or_null(fields(java), "reason"), get_or_null(fields(native), "reason"))) {
            ADD_FAILURE() << "verdict: java " << canonical_json(java) << " native " << canonical_json(native);
            continue;
        }
        for (const auto& [k, v] : fields(java)) {
            if (k == "clips") continue;
            const Value& mine = key(native, k);
            if (k == "positionError" || k == "velocityError") {
                EXPECT_NEAR(num(v), num(mine), 1e-9) << k;
            } else if (k == "actualPosition") {
                for (std::size_t i = 0; i < 3; ++i) EXPECT_NEAR(num(items(v)[i]), num(items(mine)[i]), 1e-9) << k;
            } else {
                EXPECT_TRUE(identical(v, mine)) << k;
            }
        }
        EXPECT_EQ(fields(java).size(), fields(native).size());
        if (const Value* clips = get(fields(java), "clips")) {
            const Array& mine = items(key(native, "clips"));
            ASSERT_EQ(items(*clips).size(), mine.size());
            for (std::size_t i = 0; i < mine.size(); ++i) {
                const Value& clip = items(*clips)[i];
                EXPECT_TRUE(identical(key(clip, "axis"), key(mine[i], "axis")));
                const Face& face = geometry.face(as_text(key(mine[i], "face")));
                const std::int64_t solid = solid_index(key(request, "scene"), key(clip, "box"));
                EXPECT_TRUE(std::binary_search(face.members.begin(), face.members.end(), solid)) << face.name;
            }
        }
    }
    EXPECT_GT(checked, 0);
    EXPECT_EQ(0, split) << "recorded contacts whose boxes lie on several faces";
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
    EXPECT_THROW(check_scene(face_table(object(check)), object(check), 5.), std::invalid_argument);
    const CoefficientRequest legacy{
        {true}, {true}, InputPolicy{.5, 0., false, false, false}, false, {}, {}, false};
    EXPECT_THROW(compile_coefficients(legacy), std::invalid_argument);
}

}  // namespace
}  // namespace pkc
