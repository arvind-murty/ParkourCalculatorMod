#include "pkc/movement/airtimes.hpp"

#include <algorithm>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/program.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "schema.hpp"
#include "search/application_internal.hpp"
#include "support/values.hpp"
#include "value_ops.hpp"

namespace pkc {
namespace {

using test::json;

// From start (top 2): low is a run-off with roof over it, slab a step-up, lid a low ceiling, goal a jump; ledge, flush
// with start past slab's Z- edge, lets a corner jump cancel land (AnchorPolicyTests'
// FasterTakeoffEntriesMatchTheGeneratorsAirtimes course).
Scene course() {
    return prepare_scene(json(R"({"version": 1, "sceneModel": "collision_boxes", "geometryBounds": [-10, -8, -10, 20, 12, 10],
        "initial": {"position": [1, 2, 1], "velocity": [0, -0.0784000015258789, 0], "yaw": -90},
        "startBlock": "start", "goalBlock": "goal", "maxWallHits": 0, "maxContactCombinations": 0,
        "blocks": [{"id": "start", "boxes": [[0, 1, 0, 2, 2, 2]]}, {"id": "low", "boxes": [[2, 0, 0, 3, 1.5, 4]]},
                   {"id": "roof", "boxes": [[2, 3.5, 2, 3, 4.5, 4]]}, {"id": "slab", "boxes": [[-1, 1, 0, 0, 2.5, 2]]},
                   {"id": "lid", "boxes": [[0, 3.9, 0, 1, 4.9, 1]]}, {"id": "goal", "boxes": [[6, 2, 0, 7, 3, 2]]},
                   {"id": "ledge", "boxes": [[-2, 1, -2, 0, 2, 0]]}]})"));
}

TEST(AirtimeTableTests, EachJumpsAirtimeOntoAFaceIsTheGeneratorsFastestLandingThere) {
    const Scene s = course();
    const std::vector<MovementType> types{MovementType::normal, MovementType::ceiling, MovementType::stepping};
    const Program root = program_from_value(
        object(with(fields(to_value(empty_program(s.initial, 0.))), "terminalSupport", text("start"))));
    auto children = [&](const Program& p) {
        GenerationContext c;
        c.program = std::make_shared<const Program>(p);
        c.state = boundary_state(p);
        c.max_inputs = 40;
        c.threshold = 0.;
        c.scene = std::make_shared<const GenerationScene>(s);  // no gate
        std::vector<std::pair<MovementChoice, Program>> out;
        for (const MovementType kind : types)
            for (const MovementChoice& choice : generate_choices(kind, c))
                if (std::optional<Program> child = append_choice(p, choice)) out.emplace_back(choice, *child);
        return out;
    };
    auto landed = [](const Program& p) { return p.profile.grounded.back() && p.terminal_support.has_value(); };
    const AnchorScene anchors(s);
    // Each first move's landings (its own, or its children's when it ends in the air), by the key it reaches.
    std::map<std::pair<EntryKey, std::string>, std::int64_t> fastest;
    auto note = [&](const EntryKey& key, const Program& end) {
        const auto [it, inserted] = fastest.emplace(std::make_pair(key, *end.terminal_support), end.profile.duration);
        if (!inserted) it->second = std::min(it->second, end.profile.duration);
    };
    for (const auto& [choice, move] : children(root)) {
        if (!choice.profile.jump.at(0)) continue;
        std::vector<Program> ends;
        if (landed(move)) ends.push_back(move);
        else
            for (const auto& [_, end] : children(move))
                if (landed(end)) ends.push_back(end);
        const bool plain = choice.profile.case_events.empty() &&
                           std::none_of(choice.profile.contact_events.begin(), choice.profile.contact_events.end(),
                                        [](const ContactEvent& e) { return e.role == ContactRole::ceiling; });
        for (const Program& end : ends) {
            if (plain) note(EntryKey{EntryKind::anchor, std::nullopt}, end);
            for (const EntryKey& key : anchors.advantageous_targets(root, move, "goal")) note(key, end);
        }
    }
    auto key_of = [](const LaunchJump& jump) {
        switch (jump.kind) {
        case JumpKind::jump: return EntryKey{EntryKind::anchor, std::nullopt};
        case JumpKind::ceiling: return EntryKey{EntryKind::ceiling, jump.via};
        case JumpKind::grind: return EntryKey{EntryKind::grind, jump.via};
        case JumpKind::slab_boost: return EntryKey{EntryKind::slab_boost, jump.via};
        case JumpKind::corner_jump_cancel: return EntryKey{EntryKind::corner_jump_cancel, jump.via};
        }
        return EntryKey{};
    };
    InteractionGate gate(s);
    const std::vector<LaunchJump>& table = gate.airtimes(std::string("start"), 2.);
    std::set<JumpKind> compared;
    for (const LaunchJump& jump : table) {
        SCOPED_TRACE(std::to_string(static_cast<int>(jump.kind)) + " via " + jump.via.value_or("-") + " onto " +
                     jump.face);
        const auto built = fastest.find({key_of(jump), jump.face});
        if (built == fastest.end()) continue;  // no generated move of this kind lands there
        EXPECT_EQ(built->second - root.profile.duration, jump.airtime);
        compared.insert(jump.kind);
    }
    EXPECT_EQ((std::set<JumpKind>{JumpKind::jump, JumpKind::ceiling, JumpKind::grind, JumpKind::slab_boost,
                                  JumpKind::corner_jump_cancel}),
              compared);
    // The table is built once per launch and top.
    EXPECT_EQ(&table, &gate.airtimes(std::string("start"), 2.));
    EXPECT_TRUE(gate.airtimes(std::nullopt, 2.).empty());
}

}  // namespace
}  // namespace pkc
