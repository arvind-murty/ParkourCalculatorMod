#include "support/values.hpp"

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

}  // namespace

Value json(std::string_view text) { return loads(text); }

Value fixture(const std::string& relative_path) { return read_json(std::string(PKC_TEST_FIXTURES) + "/" + relative_path); }

testing::AssertionResult py_eq(const Value& expected, const Value& actual) {
    if (auto found = difference(expected, actual, "$")) return testing::AssertionFailure() << *found;
    return testing::AssertionSuccess();
}

const Value& key(const Value& object, std::string_view name) { return at(fields(object), name); }

}  // namespace pkc::test
