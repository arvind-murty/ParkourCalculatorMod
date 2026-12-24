#include "pkc/movement/transfer_table.hpp"

#include <algorithm>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <tuple>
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

TEST(TransferTableTests, EachJumpsAirtimeOntoAFaceIsTheGeneratorsFastestLandingThere) {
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
    auto key_of = [](const AirborneStart& start, const FlightEnding& ending) {
        switch (start.kind) {
        case StartKind::jump: return EntryKey{EntryKind::anchor, std::nullopt};
        case StartKind::ceiling: return EntryKey{EntryKind::ceiling, start.via};
        case StartKind::grind: return EntryKey{EntryKind::grind, start.via};
        case StartKind::corner_jump_cancel: return EntryKey{EntryKind::corner_jump_cancel, start.via};
        case StartKind::walk_off: return EntryKey{EntryKind::landing, ending.target.face};
        }
        return EntryKey{};
    };
    InteractionGate gate(s);
    const TransferTable& table = gate.transfers(Launch{"start", 2., true});
    std::set<StartKind> compared;
    // Landings and slab boosts only: blip-family endings and normal steps have no key here (the gated tests compare
    // them).
    for (const AirborneStart& start : table.starts)
        for (const FlightEnding& ending : start.endings) {
            if (ending.kind != EndingKind::land) continue;
            SCOPED_TRACE(std::to_string(static_cast<int>(start.kind)) + " via " + start.via.value_or("-") + " onto " +
                         ending.target.face);
            const auto built = fastest.find({key_of(start, ending), ending.target.face});
            if (built == fastest.end()) continue;  // no generated move of this kind lands there
            EXPECT_EQ(built->second - root.profile.duration, ending.airtime);
            compared.insert(start.kind);
        }
    EXPECT_EQ((std::set<StartKind>{StartKind::jump, StartKind::ceiling, StartKind::grind, StartKind::corner_jump_cancel,
                                   StartKind::walk_off}),
              compared);
    std::set<std::string> boosted;
    for (const GroundMove& move : table.ground) {
        if (move.kind != GroundKind::slab_boost) continue;
        SCOPED_TRACE("slab boost onto " + move.target.face);
        const auto built = fastest.find({EntryKey{EntryKind::slab_boost, move.target.face}, move.target.face});
        if (built == fastest.end()) continue;
        EXPECT_EQ(built->second - root.profile.duration, move.airtime);
        boosted.insert(move.target.face);
    }
    EXPECT_EQ(std::set<std::string>{"slab"}, boosted);
    // The table is built once per launch and top.
    EXPECT_EQ(&table, &gate.transfers(Launch{"start", 2., true}));
    EXPECT_TRUE(gate.transfers(std::nullopt).starts.empty());
    EXPECT_TRUE(gate.transfers(std::nullopt).ground.empty());
}

TEST(TransferTableTests, EachStartIsListedOnceWithItsEndings) {
    const Scene s = course();
    InteractionGate gate(s);
    const SceneGeometry& geometry = gate.geometry();
    const Face& start_face = geometry.face("start");
    auto is_underside = [&](const std::string& name) {
        const std::vector<const Face*>& undersides = geometry.contact_faces(1, -1);
        return std::any_of(undersides.begin(), undersides.end(), [&](const Face* f) { return f->name == name; });
    };
    auto is_step_neighbour = [&](const std::string& name) {
        return std::any_of(start_face.step_neighbours.begin(), start_face.step_neighbours.end(),
                           [&](const Face* f) { return f->name == name; });
    };
    const TransferTable& table = gate.transfers(Launch{"start", 2., true});
    std::set<std::pair<StartKind, std::optional<std::string>>> starts;
    for (const AirborneStart& start : table.starts) {
        SCOPED_TRACE(std::to_string(static_cast<int>(start.kind)) + " via " + start.via.value_or("-"));
        EXPECT_TRUE(starts.insert({start.kind, start.via}).second);
        EXPECT_FALSE(start.endings.empty());
        switch (start.kind) {
        case StartKind::jump:
        case StartKind::walk_off: EXPECT_FALSE(start.via.has_value()); break;
        case StartKind::ceiling:
        case StartKind::grind: EXPECT_TRUE(start.via && is_underside(*start.via)); break;
        case StartKind::corner_jump_cancel: EXPECT_TRUE(start.via && is_step_neighbour(*start.via)); break;
        }
        std::set<std::tuple<EndingKind, std::optional<std::string>, std::optional<std::string>, Launch>> endings;
        std::map<std::string, std::int64_t> landed;  // each landing face's airtime
        for (const FlightEnding& e : start.endings)
            if (e.kind == EndingKind::land) landed.emplace(e.target.face, e.airtime);
        for (const FlightEnding& e : start.endings) {
            SCOPED_TRACE(std::to_string(static_cast<int>(e.kind)) + " from " + e.via.value_or("-") + " onto " +
                         e.target.face);
            EXPECT_TRUE(endings.insert({e.kind, e.via, e.higher, e.target}).second);
            if (e.kind == EndingKind::land) {
                EXPECT_FALSE(e.via || e.higher);
                EXPECT_EQ((Launch{e.target.face, geometry.face(e.target.face).plane, true}), e.target);
                continue;
            }
            // A blip-family ending comes from a landing on its lower face, with that landing's airtime, onto a step
            // neighbour of the lower face; a blip ends on the higher top, the others on their pretend face.
            ASSERT_TRUE(e.via && e.higher);
            ASSERT_TRUE(landed.count(*e.via));
            EXPECT_EQ(landed.at(*e.via), e.airtime);
            const Face& lower = geometry.face(*e.via);
            EXPECT_TRUE(std::any_of(lower.step_neighbours.begin(), lower.step_neighbours.end(),
                                    [&](const Face* f) { return f->name == *e.higher; }));
            if (e.kind == EndingKind::blip)
                EXPECT_EQ((Launch{*e.higher, geometry.face(*e.higher).plane, true}), e.target);
            else
                EXPECT_EQ((Launch{e.kind == EndingKind::blip_up ? *e.higher : *e.via, e.target.feet, false}), e.target);
        }
    }
    // Slab, 0.5 above start: a normal step (one input) and a slab boost (two).
    ASSERT_EQ(2u, table.ground.size());
    EXPECT_EQ(GroundKind::slab_boost, table.ground[0].kind);
    EXPECT_EQ((Launch{"slab", geometry.face("slab").plane, true}), table.ground[0].target);
    EXPECT_EQ(2, table.ground[0].airtime);
    EXPECT_EQ(GroundKind::step, table.ground[1].kind);
    EXPECT_EQ((Launch{"slab", geometry.face("slab").plane, true}), table.ground[1].target);
    EXPECT_EQ(1, table.ground[1].airtime);
}

// One transfer as the table names it: its start (an airborne start's kind, or a ground move's) and `via`, its ending
// (empty for a ground move) with a blip-family ending's lower and higher faces, and the launch it ends on.
struct Path {
    std::string start;
    std::optional<std::string> via;
    std::string ending;
    std::optional<std::string> lower, higher;
    Launch target;
    bool operator<(const Path& o) const {
        return std::tie(start, via, ending, lower, higher, target) <
               std::tie(o.start, o.via, o.ending, o.lower, o.higher, o.target);
    }
};

std::string ending_name(EndingKind kind) {
    switch (kind) {
    case EndingKind::land: return "land";
    case EndingKind::blip: return "blip";
    case EndingKind::blip_up: return "blip_up";
    case EndingKind::corner_blip: return "corner_blip";
    case EndingKind::corner_blip_up: return "corner_blip_up";
    }
    return "";
}

// A blip-family case's ending name; none for any other case.
std::optional<std::string> blip_name(MovementCase c) {
    switch (c) {
    case MovementCase::blip: return "blip";
    case MovementCase::blip_up: return "blip_up";
    case MovementCase::corner_blip: return "corner_blip";
    case MovementCase::corner_blip_up: return "corner_blip_up";
    default: return std::nullopt;
    }
}

std::string start_name(StartKind kind) {
    switch (kind) {
    case StartKind::jump: return "jump";
    case StartKind::ceiling: return "ceiling";
    case StartKind::grind: return "grind";
    case StartKind::corner_jump_cancel: return "corner_jump_cancel";
    case StartKind::walk_off: return "walk_off";
    }
    return "";
}

std::string trace_of(const Path& p) {
    return p.start + " via " + p.via.value_or("-") + ", " + (p.ending.empty() ? "ground" : p.ending) + " from " +
           p.lower.value_or("-") + " by " + p.higher.value_or("-") + " onto " + p.target.face + " at " +
           std::to_string(p.target.feet) + (p.target.supported ? "" : " (pretend)");
}

// Every path of the table from `launch`, with its airtime.
std::map<Path, std::int64_t> table_paths(const TransferTable& table) {
    std::map<Path, std::int64_t> out;
    for (const AirborneStart& start : table.starts)
        for (const FlightEnding& e : start.endings)
            out[Path{start_name(start.kind), start.via, ending_name(e.kind), e.via, e.higher, e.target}] = e.airtime;
    for (const GroundMove& move : table.ground)
        out[Path{move.kind == GroundKind::step ? "step" : "slab_boost", std::nullopt, "", std::nullopt, std::nullopt,
                 move.target}] = move.airtime;
    return out;
}

// The path and airtime of each move generation builds with the gate, as production runs it (the gate, each program's
// launch), from `root` and after each of up to `runs` plain runs, as the take-off search builds its levels: the move's
// own ending, or, when it ends in the air, its children's. A plain run (one input, no meaningful choice, ending on the
// face it started on: node.cpp's plain_run) is not a transfer; it is the next level's base. Each with the program it
// ends.
struct Generated {
    Path path;
    std::int64_t airtime;
    Program end;
};
std::vector<Generated> generated_ends(const Scene& scene, const Program& root, int runs) {
    InteractionGate gate(scene);
    const AnchorScene anchors(scene);
    auto children = [&](const Program& p) {
        std::vector<std::pair<MovementChoice, Program>> out;
        for (const MovementType kind : {MovementType::normal, MovementType::ceiling, MovementType::stepping}) {
            GenerationContext c = test::context(p, gate);
            c.launch = anchors.launch_of(p);
            for (const MovementChoice& choice : generate_choices(kind, c))
                if (std::optional<Program> child = append_choice(p, choice)) out.emplace_back(choice, *child);
        }
        return out;
    };
    auto ended = [&](const Program& p) { return p.profile.grounded.back() && anchors.takeoff_launch(p).has_value(); };
    // The start of a move from its first choice: its take-off case, its ceiling contact, or its jump input.
    auto start_of = [](const MovementChoice& choice) {
        std::optional<MovementCase> taking_off;
        std::optional<std::string> case_face, ceiling;
        for (const CaseEvent& e : choice.profile.case_events)
            if (e.movement_case == MovementCase::normal_step || e.movement_case == MovementCase::slab_boost ||
                e.movement_case == MovementCase::grind || e.movement_case == MovementCase::corner_jump_cancel) {
                taking_off = e.movement_case;
                case_face = e.face;
            }
        for (const ContactEvent& e : choice.profile.contact_events)
            if (e.role == ContactRole::ceiling) ceiling = e.face;
        Path path;
        if (!choice.profile.jump.at(0)) {
            path.start = taking_off == MovementCase::normal_step ? "step" : "walk_off";
        } else if (taking_off == MovementCase::slab_boost) {
            path.start = "slab_boost";
        } else if (taking_off) {
            path.start = *taking_off == MovementCase::grind ? "grind" : "corner_jump_cancel";
            path.via = case_face;
        } else if (ceiling) {
            path.start = "ceiling";
            path.via = ceiling;
        } else {
            path.start = "jump";
        }
        path.ending = path.start == "step" || path.start == "slab_boost" ? "" : "land";
        return path;
    };
    std::vector<Generated> out;
    std::vector<Program> bases{root};
    for (int level = 0; level <= runs; ++level) {
        std::vector<Program> next;
        for (const Program& base : bases)
            for (const auto& [choice, move] : children(base)) {
                if (choice.profile.duration == 1 && !meaningful_choice(choice) && base.terminal_support &&
                    move.terminal_support == base.terminal_support) {
                    next.push_back(move);
                    continue;
                }
                std::vector<Program> ends;
                if (ended(move)) ends.push_back(move);
                else
                    for (const auto& [_, end] : children(move))
                        if (ended(end)) ends.push_back(end);
                for (const Program& end : ends) {
                    Path path = start_of(choice);
                    path.target = *anchors.takeoff_launch(end);
                    for (std::size_t i = base.profile.case_events.size(); i < end.profile.case_events.size(); ++i) {
                        const CaseEvent& e = end.profile.case_events[i];
                        if (const std::optional<std::string> blip = blip_name(e.movement_case)) {
                            path.ending = *blip;
                            path.lower = e.lower_face;
                            path.higher = e.face;
                        }
                    }
                    out.push_back({path, end.profile.duration - base.profile.duration, end});
                }
            }
        bases = std::move(next);
    }
    return out;
}

// generated_ends' paths and airtimes.
std::set<std::pair<Path, std::int64_t>> generated_paths(const Scene& scene, const Program& root, int runs) {
    std::set<std::pair<Path, std::int64_t>> out;
    for (const Generated& g : generated_ends(scene, root, runs)) out.emplace(g.path, g.airtime);
    return out;
}

// Expects every path generated from `root` (after up to `runs` plain runs) in the table from its launch, with the
// generator's airtime; returns the starts, endings and start/ending pairs compared. A miss is an entry the table lost
// or a reach radius tighter than generation's.
std::set<std::string> expect_generated_in_table(const Scene& scene, const Program& root, int runs) {
    InteractionGate gate(scene);
    const std::map<Path, std::int64_t> table = table_paths(gate.transfers(AnchorScene(scene).launch_of(root)));
    std::set<std::string> compared;
    for (const auto& [path, airtime] : generated_paths(scene, root, runs)) {
        SCOPED_TRACE(trace_of(path));
        const auto entry = table.find(path);
        EXPECT_NE(table.end(), entry);
        if (entry == table.end()) continue;
        EXPECT_EQ(entry->second, airtime);
        compared.insert(path.start);
        if (!path.ending.empty()) compared.insert({path.ending, path.start + "/" + path.ending});
    }
    return compared;
}

TEST(TransferTableTests, EveryMoveGeneratedWithTheGateHasItsEntry) {
    // The reverse of the comparison above: every transfer generation builds from start, with the gate, is in the table
    // with the generator's airtime. From the centre of start the player reaches its edges, the step and the low
    // ceiling's edge only after runs; a corner jump cancel needs a stand by slab's corner (the fixture test below).
    const Scene s = course();
    const Program root = program_from_value(
        object(with(fields(to_value(empty_program(s.initial, kVerticalThreshold))), "terminalSupport", text("start"))));
    const std::set<std::string> compared = expect_generated_in_table(s, root, 8);
    for (const char* kind : {"ceiling", "grind", "jump", "slab_boost", "step", "walk_off", "land"})
        EXPECT_TRUE(compared.count(kind)) << kind;
}

TEST(TransferTableTests, EachSteppingFixturesMovesAreInTheTable) {
    // Each stepping fixture stands where its case is built with the gate
    // (EachSteppingCaseEndsOnItsFacesReachableRegion): every move generated from its start is in the table, its own case
    // among them (a ground move or start, or a blip-family ending). The normal step's start is "step".
    for (const std::string name : {"normal_step", "slab_boost", "blip", "blip_up", "corner_blip", "corner_blip_up",
                                   "corner_jump_cancel", "grind"}) {
        SCOPED_TRACE(name);
        Scene scene;
        test::stepping_program(name, scene, true);  // reads the fixture's scene
        Program root = empty_program(scene.initial, kVerticalThreshold);
        root.terminal_support = InteractionGate(scene).geometry().start_face(scene).name;
        EXPECT_TRUE(expect_generated_in_table(scene, root, 0).count(name == "normal_step" ? "step" : name));
    }
}

// Start (top 2, x 0..1) by low (top 1.6, x 1..`low_end`) and, past low, high (top `high_top`, a step neighbour of
// low), all z 0..1, plus `extra` blocks (a low ceiling over start's edge, or a step beside it).
Scene blip_course(double high_top, double low_end, const std::string& extra) {
    const std::string h = std::to_string(high_top - 1), x = std::to_string(low_end),
                      x1 = std::to_string(low_end + 1);
    return prepare_scene(json(R"({"version": 1, "sceneModel": "collision_boxes",
        "geometryBounds": [-10, -8, -10, 20, 12, 10],
        "initial": {"position": [0.9, 2, 0.5], "velocity": [0, -0.0784000015258789, 0], "yaw": -90},
        "startBlock": "start", "goalBlock": "high", "maxWallHits": 0, "maxContactCombinations": 0,
        "blocks": [{"id": "start", "boxes": [[0, 1, 0, 1, 2, 1]]},
                   {"id": "low", "boxes": [[1, 0.6, 0, )" + x + R"(, 1.6, 1]]},
                   {"id": "high", "boxes": [[)" + x + ", " + h + ", 0, " + x1 + ", " + std::to_string(high_top) +
                              R"(, 1]]})" + extra + "]}"));
}

// The corner jump cancel fixture's start (top 1, moving +x +z) and thin step (top 1.5), with low (top 0.6) past the
// step's corner instead of its goal and, past low, high (top `high_top`, a step neighbour of low).
Scene cancel_course(double high_top, double low_end) {
    const std::string h = std::to_string(high_top - 1), x = std::to_string(low_end),
                      x1 = std::to_string(low_end + 1);
    return prepare_scene(json(R"({"version": 1, "sceneModel": "collision_boxes",
        "geometryBounds": [-10, -8, -10, 20, 12, 10],
        "initial": {"position": [0.5, 1, 0.5], "velocity": [0.25, -0.0784000015258789, 0.1], "yaw": -90},
        "startBlock": "start", "goalBlock": "high", "maxWallHits": 0, "maxContactCombinations": 0,
        "blocks": [{"id": "start", "boxes": [[-4, 0, -3, 0.3, 1, 3]]},
                   {"id": "obstacle", "boxes": [[0.85, 1, 0, 1.15, 1.5, 0.55]]},
                   {"id": "low", "boxes": [[1, -0.4, 1, )" + x + R"(, 0.6, 3]]},
                   {"id": "high", "boxes": [[)" + x + ", " + h + ", 1, " + x1 + ", " + std::to_string(high_top) +
                              R"(, 3]]}]})"));
}

// The scene's start program, standing on start.
Program on_start(const Scene& s) {
    return program_from_value(
        object(with(fields(to_value(empty_program(s.initial, kVerticalThreshold))), "terminalSupport", text("start"))));
}

// A low ceiling over start's +x edge and low (underside 2.2, 0.2 above start's top): a jump under it is a grind or a
// ceiling hit.
const char* const kLowLid = R"(, {"id": "lid", "boxes": [[1, 4, 0, 2, 5, 1]]})";

TEST(TransferTableTests, EveryAirborneStartTakesEveryBlipFamilyEnding) {
    // Each airborne start followed by each blip-family case, built by the generator with the gate and found in the
    // table with its airtime. A higher top below the landing tick gives a blip-up and corner blip-up, one above it a blip and
    // corner blip (blip_course after a walk-off, a grind or a ceiling hit; cancel_course after a corner jump cancel);
    // course() and the blip-up fixture give the jump's.
    struct Case {
        Scene scene;
        Program root;
        int runs;
    };
    std::vector<Case> cases;
    for (Scene s : {course(), blip_course(1.7, 2, ""), blip_course(1.9, 2, ""), blip_course(1.7, 2, kLowLid),
                    blip_course(1.9, 2, kLowLid)})
        cases.push_back({s, on_start(s), 8});
    for (Scene s : {cancel_course(0.7, 2), cancel_course(0.85, 2)}) cases.push_back({s, on_start(s), 0});
    Scene fixture;
    test::stepping_program("blip_up", fixture, true);  // reads the fixture's scene
    Program fixture_root = empty_program(fixture.initial, kVerticalThreshold);
    fixture_root.terminal_support = InteractionGate(fixture).geometry().start_face(fixture).name;
    cases.push_back({fixture, fixture_root, 0});
    std::set<std::string> compared;
    for (const Case& c : cases)
        for (const std::string& pair : expect_generated_in_table(c.scene, c.root, c.runs)) compared.insert(pair);
    for (const char* start : {"jump", "ceiling", "grind", "corner_jump_cancel", "walk_off"})
        for (const char* ending : {"blip", "blip_up", "corner_blip", "corner_blip_up"})
            EXPECT_TRUE(compared.count(std::string(start) + "/" + ending)) << start << " then " << ending;
}

TEST(TransferTableTests, APretendFacesBlipFamilyEndingsAreTheGeneratorsToo) {
    // From each pretend face a blip-up or corner case ends on (over a top with nothing under the feet), every move the
    // generator builds is in that pretend launch's own table, blip-family endings included.
    std::set<std::string> compared;
    for (const Scene& s : {blip_course(1.7, 2, ""), blip_course(1.7, 2, kLowLid), cancel_course(0.7, 2)}) {
        std::set<Launch> seen;
        for (const Generated& g : generated_ends(s, on_start(s), 8)) {
            if (g.path.target.supported || !seen.insert(g.path.target).second) continue;
            SCOPED_TRACE("from " + trace_of(g.path));
            for (const std::string& pair : expect_generated_in_table(s, g.end, 0)) compared.insert(pair);
        }
    }
    EXPECT_TRUE(std::any_of(compared.begin(), compared.end(), [](const std::string& pair) {
        return pair.find("/blip") != std::string::npos || pair.find("/corner_blip") != std::string::npos;
    }));
}

TEST(TransferTableTests, AWalkOffThenBlipUpIsAnEntry) {
    // Start (top 2) walks off +x over low (top 1.6) beside high (top 1.7, low's step neighbour). The walk-off's fall is
    // still above high's top on its landing tick over low, so the grounded tick moves over high at that height: a
    // blip-up onto high's pretend face, an ending of the walk-off start.
    const Scene s = blip_course(1.7, 2, "");
    const Program root = on_start(s);
    std::optional<Path> blip_up;
    for (const auto& [path, airtime] : generated_paths(s, root, 8))
        if (path.start == "walk_off" && path.ending == "blip_up") blip_up = path;
    ASSERT_TRUE(blip_up);  // the generator builds it
    EXPECT_EQ(std::optional<std::string>("low"), blip_up->lower);
    EXPECT_EQ(std::optional<std::string>("high"), blip_up->higher);
    EXPECT_EQ("high", blip_up->target.face);
    EXPECT_FALSE(blip_up->target.supported);
    EXPECT_TRUE(expect_generated_in_table(s, root, 8).count("blip_up"));  // in the table with the generator's airtime
    // Above high's top on the landing tick, the walk-off has no blip or corner blip by high (they need the landing at
    // most 0.6 below it): the case's own rule, not just the faces, decides the endings.
    InteractionGate gate(s);
    for (const AirborneStart& start : gate.transfers(AnchorScene(s).launch_of(root)).starts)
        if (start.kind == StartKind::walk_off)
            for (const FlightEnding& e : start.endings)
                if (e.via == "low" && e.higher == "high")
                    EXPECT_TRUE(e.kind == EndingKind::blip_up || e.kind == EndingKind::corner_blip_up)
                        << static_cast<int>(e.kind);
}

// Each start kind's landing airtime onto each face, from start's top at 2.
std::map<std::pair<StartKind, std::string>, std::int64_t> airtimes_from_start(const Scene& s) {
    InteractionGate gate(s);
    std::map<std::pair<StartKind, std::string>, std::int64_t> out;
    for (const AirborneStart& start : gate.transfers(Launch{"start", 2., true}).starts)
        for (const FlightEnding& ending : start.endings)
            if (ending.kind == EndingKind::land) out[{start.kind, ending.target.face}] = ending.airtime;
    return out;
}

TEST(TransferTableTests, EachEntryIsWithinTheFaceTablesReachAtItsOwnAirtime) {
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
    auto at = [&](StartKind kind, const std::string& face) -> std::optional<std::int64_t> {
        const auto found = table.find({kind, face});
        if (found == table.end()) return std::nullopt;
        return found->second;
    };
    for (const char* face : {"flush", "flush_far", "low", "low_far"})
        EXPECT_EQ(std::optional<std::int64_t>(12), at(StartKind::jump, face));
    EXPECT_EQ(std::optional<std::int64_t>(2), at(StartKind::grind, "start"));
    EXPECT_EQ(std::optional<std::int64_t>(2), at(StartKind::grind, "flush"));
    EXPECT_EQ(std::nullopt, at(StartKind::grind, "flush_far"));
    EXPECT_EQ(std::optional<std::int64_t>(3), at(StartKind::grind, "low"));
    EXPECT_EQ(std::nullopt, at(StartKind::grind, "low_far"));
    EXPECT_EQ(std::optional<std::int64_t>(1), at(StartKind::walk_off, "flush"));
    EXPECT_EQ(std::optional<std::int64_t>(2), at(StartKind::walk_off, "low"));
    for (const char* face : {"start", "flush_far", "low_far"}) EXPECT_EQ(std::nullopt, at(StartKind::walk_off, face));
    // The take-off search's run-offs are those walk-offs: low; not low_far, a jump's landing beyond a walk-off's reach,
    // nor flush, at the take-off height and not the next owner.
    InteractionGate gate(s);
    std::set<std::string> run_offs;
    for (const TakeoffEntry& e : faster_takeoff_entries(gate, Launch{"start", 2., true}, "low_far", {MovementType::normal}))
        if (e.key.kind == EntryKind::landing) run_offs.insert(e.key.name.value());
    EXPECT_EQ(std::set<std::string>{"low"}, run_offs);
}

TEST(TransferTableTests, ACornerJumpCancelLandsBelowAsAGrindDoes) {
    // course() with the ledge lowered to 1.5: both end their jump tick at the take-off height, so each lower face gets
    // the same airtime from both. At the take-off height both list two inputs onto the faces the formula reaches,
    // start and the flush ledge: generation decides which lie under the jump tick (past slab's Z- edge: only ledge).
    const auto lowered = airtimes_from_start(course("1.5"));
    for (const char* face : {"low", "ledge"}) {
        SCOPED_TRACE(face);
        ASSERT_TRUE(lowered.count({StartKind::grind, face}));
        EXPECT_EQ(lowered.at({StartKind::grind, face}), lowered.at({StartKind::corner_jump_cancel, face}));
    }
    const auto flush = airtimes_from_start(course());
    EXPECT_EQ(2, flush.at({StartKind::corner_jump_cancel, "ledge"}));
    EXPECT_EQ(2, flush.at({StartKind::corner_jump_cancel, "start"}));
    EXPECT_EQ(2, flush.at({StartKind::grind, "start"}));
}

TEST(TransferTableTests, APretendFacesJumpsAndWalkOffsAreTheGeneratorsLandingsFromItsFeet) {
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
        std::map<std::pair<StartKind, std::string>, std::int64_t> table;
        for (const AirborneStart& start : gate.transfers(launch).starts)
            if (start.kind == StartKind::jump || start.kind == StartKind::walk_off)
                for (const FlightEnding& ending : start.endings)
                    if (ending.kind == EndingKind::land) table[{start.kind, ending.target.face}] = ending.airtime;
        GenerationContext c;
        c.program = std::make_shared<const Program>(program);
        c.state = boundary_state(program);
        c.max_inputs = 40;
        c.scene = std::make_shared<const GenerationScene>(scene);  // no gate
        std::set<StartKind> compared;
        for (const MovementChoice& choice : generate_choices(MovementType::normal, c)) {
            if (!choice.terminal_support || !choice.profile.grounded.back()) continue;
            const StartKind kind = choice.profile.jump.at(0) ? StartKind::jump : StartKind::walk_off;
            SCOPED_TRACE(std::to_string(static_cast<int>(kind)) + " onto " + *choice.terminal_support);
            const auto found = table.find({kind, *choice.terminal_support});
            ASSERT_NE(table.end(), found);
            EXPECT_EQ(choice.profile.duration, found->second);
            compared.insert(kind);
        }
        EXPECT_EQ((std::set<StartKind>{StartKind::jump, StartKind::walk_off}), compared);
    }
}

}  // namespace
}  // namespace pkc
