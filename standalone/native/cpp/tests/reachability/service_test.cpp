#include "pkc/reachability/service.hpp"

#include <memory>
#include <set>
#include <string>

#include <gtest/gtest.h>

#include "pkc/movement/generation.hpp"
#include "pkc/screen.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::golden;
using test::identical;
using test::key;

// The Python result of InteractionGate.analyze for a native analysis (NativeAnalysis.to_python): its envelopes alias
// the model.
Value analysis_value(const GateAnalysis& analysis) {
    const Object envelopes = with(fields(analysis.envelopes), "model", analysis.model);
    return object({{"key", text(analysis.key)}, {"model", analysis.model}, {"envelopes", object(envelopes)},
                   {"coefficient", analysis.coefficient}, {"y", analysis.y}});
}

// InteractionGate.prepare's dict: the key beside the build.
Value prepared_value(const GatePrepared& prepared) {
    Object out{{"key", text(prepared.key)}};
    for (const auto& [name, field] : fields(prepared.result)) out.emplace_back(name, field);
    return object(std::move(out));
}

// The native gate must screen like the Python gate: each choice's sequence proof, and per prefix its required proof,
// analysis and program check (a run-off's face selection lands on the program); its metrics count the same work.
TEST(GatePreparationTests, GateWithTheNativeCoreScreensLikeThePythonGate) {
    const Value g = golden("native_core/gate");
    int checked = 0;
    std::set<std::string> proofs;
    for (const Value& entry : items(key(g, "scenes"))) {
        InteractionGate gate(key(entry, "scene"));
        for (const Value& node : items(key(entry, "nodes"))) {
            const auto program = std::make_shared<const Program>(program_from_value(key(node, "program")));
            GenerationContext context;
            context.program = program;
            context.state = boundary_state(*program);
            const Array& sequences = items(key(node, "sequences"));
            std::size_t i = 0;
            for (const Value& choice : items(key(node, "choices"))) {
                ASSERT_LT(i, sequences.size());
                EXPECT_TRUE(identical(sequences[i++], gate.sequence(context, choice_from_value(choice))));
            }
            EXPECT_EQ(sequences.size(), i);
            if (!get(fields(node), "required")) continue;
            const Value required = gate.required(program);
            EXPECT_TRUE(identical(key(node, "required"), required));
            proofs.insert(is_null(required) ? "" : as_text(key(required, "reason")));
            const auto [prepared, analysis] = gate.analyzed(program);
            if (is_null(key(node, "analysis"))) {
                EXPECT_FALSE(analysis);
            } else {
                ASSERT_TRUE(analysis);
                EXPECT_TRUE(identical(key(node, "analysis"), analysis_value(*analysis)));
            }
            const auto [proof, selection] = gate.check_program(program, kNull);
            EXPECT_TRUE(identical(key(node, "check"), proof));
            Object checked_program = fields(key(node, "program"));
            if (!is_null(selection)) {
                Array walk_offs = get(checked_program, "walkOffs") ? items(at(checked_program, "walkOffs")) : Array{};
                walk_offs.push_back(selection);
                put(checked_program, "walkOffs", array(walk_offs));
            }
            EXPECT_TRUE(identical(key(node, "checkedProgram"), object(checked_program)));
            ++checked;
        }
        EXPECT_TRUE(identical(key(entry, "metrics"), object(gate.metrics())));
    }
    EXPECT_GT(checked, 0);
    EXPECT_TRUE(proofs.count(""));
}

TEST(GatePreparationTests, GateWithTheNativeCorePreparesLikeThePythonGate) {
    const Value g = golden("native_core/gate");
    int checked = 0;
    for (const Value& entry : items(key(g, "scenes"))) {
        InteractionGate gate(key(entry, "scene"));
        for (const Value& node : items(key(entry, "nodes"))) {
            const Value* prepared = get(fields(node), "prepared");
            if (!prepared) continue;
            const auto program = std::make_shared<const Program>(program_from_value(key(node, "program")));
            for (const Value& row : items(*prepared)) {
                const bool complete = std::get<bool>(key(row, "complete").data);
                if (const Value* error = get(fields(row), "error")) {
                    try {
                        gate.prepared(program, complete);
                        ADD_FAILURE() << "no error; Python raised " << as_text(*error);
                    } catch (const std::invalid_argument& raised) {
                        EXPECT_EQ(as_text(*error), raised.what());
                    }
                    continue;
                }
                const auto native = gate.prepared(program, complete);
                ASSERT_TRUE(native);
                EXPECT_TRUE(identical(key(row, "result"), prepared_value(*native)));
                ++checked;
            }
        }
    }
    EXPECT_GT(checked, 0);
}

}  // namespace
}  // namespace pkc
