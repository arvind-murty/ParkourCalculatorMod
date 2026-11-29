#include "support/variants.hpp"

#include <optional>
#include <utility>

#include "pkc/envelopes.hpp"
#include "support/values.hpp"

namespace pkc::test {

Value reals(const std::vector<double>& values) {
    Array out;
    for (double v : values) out.push_back(real(v));
    return array(out);
}

std::vector<Value> drain(ConstraintVariants& owner, std::size_t limit) {
    std::vector<Value> out;
    while (out.size() < limit)
        if (auto v = owner.next()) out.push_back(*v);
        else break;
    return out;
}

Value list_of(const std::vector<Value>& values) { return array(Array(values.begin(), values.end())); }

Value envelopes(const Value& model, const Value& y) {
    Object e = fields(reachable_envelopes(model, y, std::nullopt));
    e.emplace_back("model", model);
    return object(std::move(e));
}

std::unique_ptr<ConstraintVariants> option_source(int n, const Value& state, std::function<void()> check) {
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

}  // namespace pkc::test
