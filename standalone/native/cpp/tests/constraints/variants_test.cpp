#include "pkc/constraints/variants.hpp"

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <regex>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/envelopes.hpp"
#include "pkc/scene/static_collision.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

Value reals(const std::vector<double>& values) {
    Array out;
    for (double v : values) out.push_back(real(v));
    return array(out);
}

// reachable_envelopes(model, y) as the Python returns it: with its `model` entry, which the native result leaves out.
Value envelopes(const Value& model, const Value& y) {
    Object e = fields(reachable_envelopes(model, y, std::nullopt));
    e.emplace_back("model", model);
    return object(std::move(e));
}

std::vector<Value> drain(ConstraintVariants& owner, std::size_t limit = SIZE_MAX) {
    std::vector<Value> out;
    while (out.size() < limit)
        if (auto v = owner.next()) out.push_back(*v);
        else break;
    return out;
}

Value list_of(const std::vector<Value>& values) { return array(Array(values.begin(), values.end())); }

Value round_trip(const Value& v) { return json(dumps(v, false, false)); }  // json.loads(json.dumps(v, allow_nan=False))

void expect_invalid(const std::function<void()>& call, const std::string& pattern) {
    try {
        call();
        ADD_FAILURE() << "no std::invalid_argument, expected /" << pattern << "/";
    } catch (const std::invalid_argument& error) {
        EXPECT_TRUE(std::regex_search(error.what(), std::regex(pattern))) << error.what() << " !~ /" << pattern << "/";
    }
}

// test_option_keys.source(n, state); `check` is the Python's owner.check replacement.
std::unique_ptr<ConstraintVariants> option_source(int n = 4, const Value& state = kNull, std::function<void()> check = {}) {
    const Value model = object({{"ticks", integer_value(n)},
                                {"position", reals({-1., 0.})},
                                {"velocity", reals({0., 0.})},
                                {"magnitude", reals(std::vector<double>(n, 1.))},
                                {"friction", reals(std::vector<double>(n, .9))},
                                {"walls", json("[]")}});
    const Value y = reals(std::vector<double>(n + 1, 1.));
    VariantInputs inputs;
    inputs.route = object({});
    inputs.profile = object({{"position", y}});
    inputs.geometry = json(R"({"solids": [[0.0, 0.0, -0.2, 1.0, 3.0, 0.2]]})");
    inputs.envelopes = envelopes(model, y);
    inputs.scope = object({{"through", integer_value(n)}, {"solidIndices", json("[0]")}});
    inputs.check = std::move(check);
    return std::make_unique<ConstraintVariants>(std::move(inputs), std::nullopt, state);
}

TEST(OptionKeyTests, SignedZeroAndNonpreferredExactTimingsRemainDistinct) {
    auto owner = option_source();
    const Value row = json(R"({"mode": "Z", "offset": 1, "cmp": "GE", "rhs": -0.0})");
    EXPECT_NE(owner->effective_key({row}), owner->effective_key({object(with(fields(row), "rhs", real(0.)))}));
    const std::vector<Value> options = drain(*owner);
    EXPECT_GT(options.size(), 1u);
    std::set<std::string> keys;
    for (const Value& o : options) keys.insert(owner->effective_key(items(key(o, "rows"))));
    EXPECT_EQ(options.size(), keys.size());
}

TEST(OptionKeyTests, EveryBudgetBoundaryRestoresIdenticalUnfinishedAlternatives) {
    const std::vector<Value> expected = drain(*option_source());
    for (int allowance : {1, 5, 18, 40, 90, 180}) {
        SCOPED_TRACE(allowance);
        int calls = 0;
        auto owner = option_source(4, kNull, [&] {
            if (++calls > allowance) throw Timeout("global budget");
        });
        std::vector<Value> actual;
        try {
            while (auto v = owner->next()) actual.push_back(*v);
        } catch (const Timeout&) {
        }
        for (const Value& v : drain(*option_source(4, round_trip(owner->state())))) actual.push_back(v);
        EXPECT_TRUE(py_eq(list_of(expected), list_of(actual)));
    }
}

TEST(OptionKeyTests, OldRawFaceCursorsAreExplicitlyRejected) {
    const Value saved = object(with(fields(option_source()->state()), "version", integer_value(2)));
    expect_invalid([&] { option_source(4, saved); }, "Incompatible constraint-generation");
}

}  // namespace
}  // namespace pkc
