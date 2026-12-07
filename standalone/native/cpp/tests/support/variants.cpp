#include "support/variants.hpp"

#include <optional>
#include <utility>

#include "pkc/envelopes.hpp"
#include "constraints/variant_records.hpp"
#include "constraints/variant_state.hpp"
#include "schema.hpp"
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
        if (auto v = owner.next()) out.push_back(codec::encode(*v));
        else break;
    return out;
}

Value list_of(const std::vector<Value>& values) { return array(Array(values.begin(), values.end())); }

Model model_of(const Value& partial) {
    Object model = fields(partial);
    const auto ticks = static_cast<std::size_t>(std::get<std::int64_t>(at(model, "ticks").data));
    get_or_insert(model, "base", array(Array(ticks, real(0.))));
    get_or_insert(model, "threshold", real(0.));
    get_or_insert(model, "walls", array({}));
    get_or_insert(model, "contacts", array({}));
    for (const char* run : {"version", "yaw", "objective", "warmYaw", "startYaw", "seconds", "stopOnFeasible",
                            "objectiveMode", "maxIterations", "fallbackYaw", "source"})
        erase(model, run);
    return model_from_value(object(std::move(model)));
}

Envelopes envelopes(const Model& model, const Value& y) {
    Envelopes e = reachable_envelopes(model, is_null(y) ? std::nullopt : std::optional(nums(y)), std::nullopt);
    e.model = model;
    return e;
}

Envelopes envelopes(const Value& partial, const Value& y) { return envelopes(model_of(partial), y); }

std::unique_ptr<ConstraintVariants> option_source(int n, const Value& state, std::function<void()> check) {
    Model model;
    model.ticks = n;
    model.position = {-1., 0.};
    model.velocity = {0., 0.};
    model.magnitude.assign(n, 1.);
    model.friction.assign(n, .9);
    model.base.assign(n, 0.);
    const Value y = reals(std::vector<double>(n + 1, 1.));
    VariantInputs inputs;
    inputs.geometry = std::make_shared<const SceneGeometry>(
        codec::from_value<std::vector<Box>>(json("[[0.0, 0.0, -0.2, 1.0, 3.0, 0.2]]"), "solids"),
        std::vector<std::string>{"w0"});
    inputs.envelopes = envelopes(model, y);
    inputs.through = n;
    inputs.check = std::move(check);
    inputs.refine = true;  // the screens these sources' expectations were derived with
    // The player starts at x = -1 and runs into the wall's X- face.
    return std::make_unique<ConstraintVariants>(std::move(inputs), Obstacles{{0, "w0 X-"}},
                                                variant_state_from_value(state));
}

std::unique_ptr<ConstraintVariants> walls(int count, Obstacles obstacles, const Value& state, int ticks) {
    const std::unique_ptr<ConstraintVariants> base = option_source(ticks);
    VariantInputs inputs = base->inputs();
    inputs.refine = false;  // a node solve's generator
    std::vector<Box> solids;
    std::vector<std::string> ids;
    for (int k = 0; k < count; ++k) {
        solids.push_back({2. * k, 0., -.2, 2. * k + 1, 3., .2});
        ids.push_back("w" + std::to_string(k));
    }
    inputs.geometry = std::make_shared<const SceneGeometry>(solids, ids);
    inputs.through = ticks;
    return std::make_unique<ConstraintVariants>(std::move(inputs), std::move(obstacles), variant_state_from_value(state));
}

std::unique_ptr<ConstraintVariants> front_faces(int count, int ticks, const Value& state) {
    Obstacles hit;
    for (int k = 0; k < count; ++k) hit.push_back({0, "w" + std::to_string(k) + " X-"});
    return walls(count, std::move(hit), state, ticks);
}

}  // namespace pkc::test
