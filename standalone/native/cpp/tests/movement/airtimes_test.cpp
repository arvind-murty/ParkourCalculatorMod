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
#include "pkc/search/node.hpp"
#include "schema.hpp"
#include "search/application_internal.hpp"
#include "support/movement.hpp"
#include "support/values.hpp"
#include "value_ops.hpp"

namespace pkc {
namespace {

using test::json;

// From start (top 2): low is a run-off with roof over it, slab a step-up, lid a low ceiling, goal a jump; ledge, flush
// with start past slab's Z- edge (or lower, with `ledge_top`), lets a corner jump cancel land (AnchorPolicyTests'
// FasterTakeoffEntriesMatchTheGeneratorsAirtimes course).
Scene course(const std::string& ledge_top = "2") {
    return prepare_scene(json(R"({"version": 1, "sceneModel": "collision_boxes", "geometryBounds": [-10, -8, -10, 20, 12, 10],
        "initial": {"position": [1, 2, 1], "velocity": [0, -0.0784000015258789, 0], "yaw": -90},
        "startBlock": "start", "goalBlock": "goal", "maxWallHits": 0, "maxContactCombinations": 0,
        "blocks": [{"id": "start", "boxes": [[0, 1, 0, 2, 2, 2]]}, {"id": "low", "boxes": [[2, 0, 0, 3, 1.5, 4]]},
                   {"id": "roof", "boxes": [[2, 3.5, 2, 3, 4.5, 4]]}, {"id": "slab", "boxes": [[-1, 1, 0, 0, 2.5, 2]]},
                   {"id": "lid", "boxes": [[0, 3.9, 0, 1, 4.9, 1]]}, {"id": "goal", "boxes": [[6, 2, 0, 7, 3, 2]]},
                   {"id": "ledge", "boxes": [[-2, 1, -2, 0, )" + ledge_top + R"(, 0]]}]})"));
}

TEST(AirtimeTableTests, EachJumpsAirtimeOntoAFaceIsTheGeneratorsFastestLandingThere) {
    const Scene s = course();
    const std::vector<MovementType> types{MovementType::normal, MovementType::ceiling, MovementType::stepping};
    const Program root = program_from_value(
        object(with(fields(to_value(empty_program(s.initial, kVerticalThreshold))), "terminalSupport", text("start"))));
    auto children = [&](const Program& p) {
        GenerationContext c;
        c.program = std::make_shared<const Program>(p);
        c.state = boundary_state(p);
        c.max_inputs = 40;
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
        if (!choice.profile.jump.at(0)) {  // a run-off: its walk-off input, then its fall
            if (landed(move) && move.terminal_support != "start")
                note(EntryKey{EntryKind::landing, move.terminal_support}, move);
            continue;
        }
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
        case JumpKind::walk_off: return EntryKey{EntryKind::landing, jump.face};
        }
        return EntryKey{};
    };
    InteractionGate gate(s);
    const std::vector<LaunchJump>& table = gate.airtimes(Launch{"start", 2., true});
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
                                  JumpKind::corner_jump_cancel, JumpKind::walk_off}),
              compared);
    // The table is built once per launch and top.
    EXPECT_EQ(&table, &gate.airtimes(Launch{"start", 2., true}));
    EXPECT_TRUE(gate.airtimes(std::nullopt).empty());
}

// Each kind's airtime onto each face, from start's top at 2.
std::map<std::pair<JumpKind, std::string>, std::int64_t> airtimes_from_start(const Scene& s) {
    InteractionGate gate(s);
    std::map<std::pair<JumpKind, std::string>, std::int64_t> out;
    for (const LaunchJump& jump : gate.airtimes(Launch{"start", 2., true})) out[{jump.kind, jump.face}] = jump.airtime;
    return out;
}

TEST(AirtimeTableTests, EachEntryIsWithinTheFaceTablesReachAtItsOwnAirtime) {
    // From start (top 2, lid's underside .2 above the feet): `flush` (top 2) .4 away in player space, `flush_far` 2.0,
    // `low` (top 1.875) .8, `low_far` 2.9. A jump lands on each at airtime 12 (radius 5.1). A grind lands on low at 3
    // (radius 1.5), so not on low_far, and in two inputs on the faces at the take-off height within 1.1: start and
    // flush (whether one lies under lid at the jump tick is generation's to decide), not flush_far. A walk-off (its walk-off input .5, then .4 per later input) lands on flush at 1 (radius .5) and on low at
    // 2 (radius .9: the walk-off input, then the air input landing).
    const Scene s = prepare_scene(json(R"({"version": 1, "sceneModel": "collision_boxes", "geometryBounds": [-10, -8, -10, 20, 12, 10],
        "initial": {"position": [0.5, 2, 0.5], "velocity": [0, -0.0784000015258789, 0], "yaw": -90},
        "startBlock": "start", "goalBlock": "low_far", "maxWallHits": 0, "maxContactCombinations": 0,
        "blocks": [{"id": "start", "boxes": [[0, 1, 0, 1, 2, 1]]}, {"id": "lid", "boxes": [[0, 4, 0, 1, 5, 1]]},
                   {"id": "flush", "boxes": [[2, 1, 0, 3, 2, 1]]}, {"id": "flush_far", "boxes": [[-3.6, 1, 0, -2.6, 2, 1]]},
                   {"id": "low", "boxes": [[0, 0.875, 2.4, 1, 1.875, 3.4]]},
                   {"id": "low_far", "boxes": [[0, 0.875, -4.5, 1, 1.875, -3.5]]}]})"));
    const auto table = airtimes_from_start(s);
    auto at = [&](JumpKind kind, const std::string& face) -> std::optional<std::int64_t> {
        const auto found = table.find({kind, face});
        if (found == table.end()) return std::nullopt;
        return found->second;
    };
    for (const char* face : {"flush", "flush_far"}) EXPECT_EQ(std::optional<std::int64_t>(12), at(JumpKind::jump, face));
    for (const char* face : {"low", "low_far"}) EXPECT_EQ(std::optional<std::int64_t>(12), at(JumpKind::jump, face));
    EXPECT_EQ(std::optional<std::int64_t>(2), at(JumpKind::grind, "start"));
    EXPECT_EQ(std::optional<std::int64_t>(2), at(JumpKind::grind, "flush"));
    EXPECT_EQ(std::nullopt, at(JumpKind::grind, "flush_far"));
    EXPECT_EQ(std::optional<std::int64_t>(3), at(JumpKind::grind, "low"));
    EXPECT_EQ(std::nullopt, at(JumpKind::grind, "low_far"));
    EXPECT_EQ(std::optional<std::int64_t>(1), at(JumpKind::walk_off, "flush"));
    EXPECT_EQ(std::optional<std::int64_t>(2), at(JumpKind::walk_off, "low"));
    for (const char* face : {"start", "flush_far", "low_far"}) EXPECT_EQ(std::nullopt, at(JumpKind::walk_off, face));
    // The take-off search's run-offs are those walk-offs: low; not low_far, a jump's landing beyond a walk-off's reach,
    // nor flush, at the take-off height and not the next owner.
    InteractionGate gate(s);
    std::set<std::string> run_offs;
    for (const TakeoffEntry& e : faster_takeoff_entries(gate, Launch{"start", 2., true}, "low_far", {MovementType::normal}))
        if (e.key.kind == EntryKind::landing) run_offs.insert(e.key.name.value());
    EXPECT_EQ(std::set<std::string>{"low"}, run_offs);
}

TEST(AirtimeTableTests, ACornerJumpCancelLandsBelowAsAGrindDoes) {
    // course() with the ledge lowered to 1.5: both end their jump tick at the take-off height, so each lower face gets
    // the same airtime from both. At the take-off height both list two inputs onto the faces the formula reaches,
    // start and the flush ledge: generation decides which lie under the jump tick (past slab's Z- edge: only ledge).
    const auto lowered = airtimes_from_start(course("1.5"));
    for (const char* face : {"low", "ledge"}) {
        SCOPED_TRACE(face);
        ASSERT_TRUE(lowered.count({JumpKind::grind, face}));
        EXPECT_EQ(lowered.at({JumpKind::grind, face}), lowered.at({JumpKind::corner_jump_cancel, face}));
    }
    const auto flush = airtimes_from_start(course());
    EXPECT_EQ(2, flush.at({JumpKind::corner_jump_cancel, "ledge"}));
    EXPECT_EQ(2, flush.at({JumpKind::corner_jump_cancel, "start"}));
    EXPECT_EQ(2, flush.at({JumpKind::grind, "start"}));
}

TEST(AirtimeTableTests, APretendFacesJumpsAndWalkOffsAreTheGeneratorsLandingsFromItsFeet) {
    // After a blip-up (over the higher top) or a corner case (a tick past its lower landing) the player is grounded at
    // the landing tick's start height with nothing under the feet. Its next input jumps or falls (a walk-off, onto the
    // pretend face's own face too); each landing's airtime is the generator's own from there.
    for (const std::string name : {"blip_up", "corner_blip", "corner_blip_up"}) {
        SCOPED_TRACE(name);
        Scene scene;
        const Program program = test::stepping_program(name, scene);
        const std::optional<Launch> launch = AnchorScene(scene).takeoff_launch(program);
        ASSERT_TRUE(launch && !launch->supported);
        InteractionGate gate(scene);
        std::map<std::pair<JumpKind, std::string>, std::int64_t> table;
        for (const LaunchJump& jump : gate.airtimes(launch))
            if (jump.kind == JumpKind::jump || jump.kind == JumpKind::walk_off) table[{jump.kind, jump.face}] = jump.airtime;
        GenerationContext c;
        c.program = std::make_shared<const Program>(program);
        c.state = boundary_state(program);
        c.max_inputs = 40;
        c.scene = std::make_shared<const GenerationScene>(scene);  // no gate
        std::set<JumpKind> compared;
        for (const MovementChoice& choice : generate_choices(MovementType::normal, c)) {
            if (!choice.terminal_support || !choice.profile.grounded.back()) continue;
            const JumpKind kind = choice.profile.jump.at(0) ? JumpKind::jump : JumpKind::walk_off;
            SCOPED_TRACE(std::to_string(static_cast<int>(kind)) + " onto " + *choice.terminal_support);
            const auto found = table.find({kind, *choice.terminal_support});
            ASSERT_NE(table.end(), found);
            EXPECT_EQ(choice.profile.duration, found->second);
            compared.insert(kind);
        }
        EXPECT_EQ((std::set<JumpKind>{JumpKind::jump, JumpKind::walk_off}), compared);
    }
}

}  // namespace
}  // namespace pkc
