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
    inputs.owners = json(R"(["w0"])");
    inputs.envelopes = envelopes(model, y);
    inputs.scope = object({{"through", integer_value(n)}, {"solidIndices", json("[0]")}});
    inputs.check = std::move(check);
    inputs.refine = true;  // the screens these sources' expectations were derived with
    // The player starts at x = -1 and runs into the wall's X- face.
    return std::make_unique<ConstraintVariants>(std::move(inputs), Obstacles{{0, "w0 X-"}}, state);
}

std::unique_ptr<ConstraintVariants> walls(int count, Obstacles obstacles, const Value& state, int ticks) {
    const std::unique_ptr<ConstraintVariants> base = option_source(ticks);
    VariantInputs inputs = base->inputs();
    inputs.refine = false;  // a node solve's generator
    Array solids, owners, indices;
    for (int k = 0; k < count; ++k) {
        solids.push_back(array({real(2. * k), real(0.), real(-.2), real(2. * k + 1), real(3.), real(.2)}));
        owners.push_back(text("w" + std::to_string(k)));
        indices.push_back(integer_value(k));
    }
    inputs.geometry = object({{"solids", array(std::move(solids))}});
    inputs.owners = array(std::move(owners));
    inputs.scope = object({{"through", integer_value(ticks)}, {"solidIndices", array(std::move(indices))}});
    return std::make_unique<ConstraintVariants>(std::move(inputs), std::move(obstacles), state);
}

std::unique_ptr<ConstraintVariants> front_faces(int count, int ticks, const Value& state) {
    Obstacles hit;
    for (int k = 0; k < count; ++k) hit.push_back({0, "w" + std::to_string(k) + " X-"});
    return walls(count, std::move(hit), state, ticks);
}

}  // namespace pkc::test
