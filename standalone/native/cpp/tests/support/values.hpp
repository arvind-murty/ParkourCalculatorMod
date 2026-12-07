// Shared helpers for the solver tests: JSON literals and fixtures as Values, and value equality with the first differing
// path.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/scene/route.hpp"
#include "pkc/value.hpp"
#include "value_ops.hpp"

namespace pkc::test {

Value json(std::string_view text);                // a JSON literal, ints and floats kept apart
Value fixture(const std::string& relative_path);  // a file under standalone/tests/fixtures
// Value equality: numbers by value (1 == 1.0), object keys unordered, lists elementwise.
testing::AssertionResult json_eq(const Value& expected, const Value& actual);
const Value& key(const Value& object, std::string_view name);  // object[name], throwing when absent
bool is(const Value& v, const char* expected);                 // v is the string `expected`
double number(const Value& v);                                 // v as a double
Value with_field(const Value& row, std::string_view name, Value value);  // a copy with `name` set
bool almost_equal(double first, double second);                // equal to 7 decimal places
// The value without wall-clock fields (keys holding "econds", "timings").
Value timeless(const Value& value);

// tests/fixtures/expected/<name>.json.gz, an expected-output fixture, with its {"$float": ...} tags decoded.
Value expected(const std::string& name);
// The same canonical JSON: integers and reals distinct, floats bit for bit, object keys
// unordered; names the first differing path.
testing::AssertionResult identical(const Value& expected, const Value& actual);
// Archived contact and case events get `boxes` (and contacts
// `surface`/`regions`), profiles their `duration` name; returned as a converted copy.
Value current_events(const Value& node);
// Archived events from before events named their faces get `face` (and a case's lower landing `lowerFace`): the face
// of `scene`'s face table holding the event's boxes, facing the motion (a case's top, a grind's underside).
Value with_event_faces(const Value& node, const Value& scene);
// A saved route face's rectangles as a route face; other keys are ignored.
RouteFace route_face(const Value& face);
using Named = std::vector<std::pair<std::string, Value>>;  // named blocks in order
// A box-scene request from `initial` with `velocity` and `yaw` over the named blocks.
Value boxes_request(const Value& initial, const Value& velocity, std::int64_t yaw, const Named& blocks);
// A path a saved candidate names: fixtures/ under tests/fixtures/movement.
std::string recorded(const std::string& relative);
std::string fixture_path(const std::string& relative);  // tests/fixtures/<relative>
std::string read_bytes(const std::string& path);
std::string file_sha256(const std::string& path);  // lowercase hex
// A copy of `root` with the value at `path` replaced; a segment of digits indexes a list.
Value replaced(const Value& root, const std::vector<std::string>& path, std::size_t depth, const Value& replacement);
Value replaced(const Value& root, const std::vector<std::string>& path, const Value& replacement);
Value head(const Value& list, std::size_t n);  // the first n items
Value every_other(const Value& vector3);       // [x, z] of [x, y, z]
// expanded_face of a fixture box as a fixture region.
Value face_region(const Array& box, int axis, double clearance);
// The first item that matches, failing when none does.
const Value& first_where(const Value& list, const std::function<bool(const Value&)>& match);
bool any_of(const Value& list);                      // any item is truthy
Array flags(const std::vector<bool>& values);        // a list of JSON booleans
// The call throws std::invalid_argument with a message `pattern` matches somewhere.
void expect_invalid(const std::function<void()>& call, const std::string& pattern);
// SplitMix64: the fuzz input stream behind the expected-output fixtures.
class SplitMix {
public:
    explicit SplitMix(std::uint64_t seed) : state_(seed) {}
    std::uint64_t next();

private:
    std::uint64_t state_;
};

}  // namespace pkc::test
