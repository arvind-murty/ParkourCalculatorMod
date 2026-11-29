#include "support/values.hpp"

#include <cmath>
#include <optional>

#include "pkc/canonical.hpp"
#include "pkc/io/store.hpp"

namespace pkc::test {
namespace {

std::optional<std::string> difference(const Value& expected, const Value& actual, const std::string& path) {
    double x, y;
    const bool numbers = numeric(expected, x) && numeric(actual, y);
    if (!numbers && is_list(expected) && is_list(actual)) {
        const Array &left = items(expected), &right = items(actual);
        for (std::size_t i = 0; i < std::min(left.size(), right.size()); ++i)
            if (auto found = difference(left[i], right[i], path + "[" + std::to_string(i) + "]")) return found;
        if (left.size() != right.size())
            return path + ": length " + std::to_string(left.size()) + " != " + std::to_string(right.size());
        return std::nullopt;
    }
    if (!numbers && is_object(expected) && is_object(actual)) {
        const Object &left = fields(expected), &right = fields(actual);
        for (const auto& [name, value] : left) {
            const Value* other = get(right, name);
            if (!other) return path + "." + name + ": missing from actual";
            if (auto found = difference(value, *other, path + "." + name)) return found;
        }
        for (const auto& [name, value] : right)
            if (!get(left, name)) return path + "." + name + ": not expected";
        return std::nullopt;
    }
    if (py_equal(expected, actual)) return std::nullopt;
    return path + ": " + dumps(expected, true, true) + " != " + dumps(actual, true, true);
}

std::optional<std::string> mismatch(const Value& expected, const Value& actual, const std::string& path) {
    if (expected.data.index() != actual.data.index())
        return path + ": " + dumps(expected, true, true) + " != " + dumps(actual, true, true) + " (types differ)";
    if (const auto* x = std::get_if<double>(&expected.data)) {
        const double y = std::get<double>(actual.data);
        if (std::isnan(*x) && std::isnan(y)) return std::nullopt;
        if (std::isinf(*x) || std::isinf(y)) return *x == y ? std::nullopt : std::optional<std::string>(path + ": infinities differ");
        if (float_repr(*x) == float_repr(y)) return std::nullopt;
        return path + ": " + float_repr(*x) + " != " + float_repr(y);
    }
    if (is_list(expected)) {
        const Array &left = items(expected), &right = items(actual);
        for (std::size_t i = 0; i < std::min(left.size(), right.size()); ++i)
            if (auto found = mismatch(left[i], right[i], path + "[" + std::to_string(i) + "]")) return found;
        if (left.size() != right.size())
            return path + ": length " + std::to_string(left.size()) + " != " + std::to_string(right.size());
        return std::nullopt;
    }
    if (is_object(expected)) {
        const Object &left = fields(expected), &right = fields(actual);
        for (const auto& [name, value] : left) {
            const Value* other = get(right, name);
            if (!other) return path + "." + name + ": missing from actual";
            if (auto found = mismatch(value, *other, path + "." + name)) return found;
        }
        for (const auto& [name, value] : right)
            if (!get(left, name)) return path + "." + name + ": not expected";
        return std::nullopt;
    }
    if (py_equal(expected, actual)) return std::nullopt;
    return path + ": " + dumps(expected, true, true) + " != " + dumps(actual, true, true);
}

Value decoded(const Value& value) {
    if (is_list(value)) {
        Array out;
        for (const Value& v : items(value)) out.push_back(decoded(v));
        return array(std::move(out));
    }
    if (!is_object(value)) return value;
    const Object& f = fields(value);
    if (f.size() == 1 && f[0].first == "$float") {
        const std::string& tag = as_text(f[0].second);
        return real(tag == "nan" ? std::nan("") : tag == "inf" ? INFINITY : -INFINITY);
    }
    Object out;
    for (const auto& [name, v] : f) out.emplace_back(name, decoded(v));
    return object(std::move(out));
}

}  // namespace

Value json(std::string_view text) { return loads(text); }

Value fixture(const std::string& relative_path) { return read_json(std::string(PKC_TEST_FIXTURES) + "/" + relative_path); }

testing::AssertionResult py_eq(const Value& expected, const Value& actual) {
    if (auto found = difference(expected, actual, "$")) return testing::AssertionFailure() << *found;
    return testing::AssertionSuccess();
}

const Value& key(const Value& object, std::string_view name) { return at(fields(object), name); }

Value timeless(const Value& value) {
    if (is_list(value)) {
        Array out;
        for (const Value& v : items(value)) out.push_back(timeless(v));
        return array(std::move(out));
    }
    if (!is_object(value)) return value;
    Object out;
    for (const auto& [name, v] : fields(value))
        if (name.find("econds") == std::string::npos && name != "timings") out.emplace_back(name, timeless(v));
    return object(std::move(out));
}

Value golden(const std::string& set) {
    return decoded(key(read_json(std::string(PKC_TEST_GOLDEN) + "/" + set + ".json.gz"), "golden"));
}

testing::AssertionResult identical(const Value& expected, const Value& actual) {
    if (auto found = mismatch(expected, actual, "$")) return testing::AssertionFailure() << *found;
    return testing::AssertionSuccess();
}

std::uint64_t SplitMix::next() {
    std::uint64_t z = (state_ += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}

Value boxes_request(const Value& initial, const Value& velocity, std::int64_t yaw, const Named& blocks) {
    Array list;
    for (const auto& [id, box] : blocks) list.push_back(object({{"id", text(id)}, {"boxes", array({box})}}));
    Object request = fields(json(R"({"version": 1, "sceneModel": "collision_boxes",
        "geometryBounds": [-10, -6, -10, 20, 12, 10], "startBlock": "start", "goalBlock": "goal",
        "maxWallHits": 0, "maxContactCombinations": 0, "movementSearch": {"types": ["normal"], "maxInputs": 30}})"));
    put(request, "initial", object({{"position", initial}, {"velocity", velocity}, {"yaw", integer_value(yaw)}}));
    put(request, "blocks", array(list));
    return object(request);
}

}  // namespace pkc::test
