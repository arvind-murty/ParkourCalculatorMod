#include "pkc/movement/transfer_table.hpp"

#include <algorithm>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/constraints/contacts.hpp"
#include "pkc/heuristics/backward.hpp"
#include "pkc/heuristics/sides.hpp"
#include "pkc/heuristics/stepping.hpp"
#include "pkc/movement/cases.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/movement/normal.hpp"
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

using test::case_contact;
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

// Each of a node's variants' rows, in order.
std::vector<std::vector<ConstraintRow>> rows_of(const std::vector<TransferVariant>& variants) {
    std::vector<std::vector<ConstraintRow>> out;
    for (const TransferVariant& v : variants) out.push_back(v.rows);
    return out;
}

TEST(TransferTableTests, ATableWithinReachIsThePlainOneLessWhatIsOut) {
    // Every pair of a start's and an ending's variant, then every ground move's variants, in order. Those that go onto a top or
    // off the launch by an edge apart: within a reach they are one per edge.
    struct Move {
        bool jumping;
        std::string text;
        HeldRegions start, ending;     // the start's with its launch rectangle
        std::string edges;             // the lines it goes onto a top over; empty: none
        std::vector<std::string> off;  // the lines its way off the launch is held by: by edge, the edge's own first
        bool by_edge() const { return !edges.empty() || !off.empty(); }
    };
    const auto text_of_row = [](const ConstraintRow& r) {
        return std::string(r.mode == ConstraintMode::x ? "x" : "z") + (r.cmp == Comparison::less_equal ? "<=" : ">=") + std::to_string(r.rhs) + ";";
    };
    const auto line_of = [&](const TransferVariant& v) { return text_of_row(v.rows.at(v.crossing_begin)); };
    const auto lines_off = [&](const TransferVariant& v) {
        std::vector<std::string> out;
        for (const ConstraintRow& r : v.rows)
            if (r.name && r.name->rfind("walk_off:", 0) == 0) out.push_back(text_of_row(r));
        return out;
    };
    const auto held_of = [](const TransferVariant& v) {
        HeldRegions out = held_regions(v.rows);
        if (v.launch) out.push_back({kBeforeStart, *v.launch});
        return out;
    };
    const auto text_of = [](int kind, const std::string& via, const Launch& target, std::int64_t airtime, const Trace& trace) {
        return std::to_string(kind) + " " + via + " > " + target.face + " " + std::to_string(target.feet) + " in " +
               std::to_string(airtime) + "/" + std::to_string(trace.ticks);
    };
    const auto add_start = [&](std::vector<Move>& out, const AirborneStart& s) {
        for (const FlightEnding& e : s.endings)
            for (const EndingVariant& v : e.variants)
                for (const auto& [group, list] : {std::pair{"f", &v.forward}, {"s", &v.side}, {"b", &v.backward}})
                    for (const std::size_t i : *list) {
                        const std::vector<std::string> off = lines_off(s.variants.at(i));
                        // A way off that crosses several edges may be in another group than one of them.
                        out.push_back({s.kind != StartKind::walk_off,
                                       text_of(static_cast<int>(s.kind), s.via.value_or("-") + (off.empty() ? group : ""), e.target, e.airtime, *e.trace),
                                       held_of(s.variants.at(i)), held_of(v),
                                       (s.kind == StartKind::slab_boost ? line_of(s.variants.at(i)) : "") +
                                           (e.kind == EndingKind::blip || e.kind == EndingKind::blip_up ? line_of(v) : ""),
                                       off});
                    }
    };
    const auto add_ground = [&](std::vector<Move>& out, const TransferTable& table) {
        std::vector<GroundMove> ground = table.ground;
        if (table.run_step) ground.push_back(*table.run_step);  // over a notch of the launch: by rectangles
        for (const GroundMove& g : ground)
            for (const TransferVariant& v : g.variants)
                out.push_back({g.kind == GroundKind::slab_boost,
                               "ground " + text_of(static_cast<int>(g.kind), "", g.target, g.airtime, *g.trace), held_of(v), {},
                               table.run_step && g.target == table.run_step->target ? "" : line_of(v), lines_off(v)});
    };
    const Scene s = course();
    const SceneGeometry& geometry = scene_geometry(s);
    std::size_t kept = 0, left_out = 0, over_edges = 0, off_edges = 0;
    for (const Launch& launch : {geometry.launch_on("start"), geometry.launch_on("ledge"), Launch{"start", 2.2, false}})
        for (const double furthest : {100., 5., 2.}) {
            // Nothing past an x, and no two states farther apart than so much a tick, less when walking.
            const TransferReach reach{
                [&](bool jumping, const HeldRegions& held) {
                    return std::all_of(held.begin(), held.end(), [&](const auto& h) { return h.second[0] < furthest - !jumping; });
                },
                [&](bool jumping, const HeldRegions& held) {
                    for (const auto& [i, a] : held)
                        for (const auto& [j, b] : held)
                            if (i < j && apart(a, b) > (jumping ? .05 : .02) * furthest * static_cast<double>(j - i)) return false;
                    return true;
                }};
            std::vector<Move> all, within;
            const TransferTable plain = transfer_table(s, geometry, launch);
            for (const AirborneStart& start : plain.starts) add_start(all, start);
            add_ground(all, plain);
            const TransferTable table =
                transfer_table(s, geometry, launch, reach, [&](const AirborneStart& start) { add_start(within, start); });
            EXPECT_TRUE(table.starts.empty());
            EXPECT_EQ(!plain.run_tick, !table.run_tick);
            add_ground(within, table);
            std::vector<Move> expected;
            std::set<std::pair<std::string, std::string>> over;  // what goes over which edges
            for (const Move& m : all) {
                if (!m.edges.empty() && m.off.empty()) over.insert({m.text, m.edges});
                for (const std::string& line : m.off) over.insert({m.text, line + m.edges});
            }
            for (const Move& m : within)
                if (m.by_edge()) {
                    const std::string edges = (m.off.empty() ? "" : m.off.front()) + m.edges;
                    ++over_edges, off_edges += !m.off.empty();
                    EXPECT_TRUE(over.count({m.text, edges})) << m.text << " over " << edges;
                }
            for (const Move& m : all) {
                if (!reach.from_launch(m.jumping, m.start) || !reach.from_launch(m.jumping, m.ending) ||
                    !reach.all_along(m.jumping, held_by_both(m.start, m.ending)))
                    continue;
                if (!m.by_edge()) expected.push_back(m);
            }
            within.erase(std::remove_if(within.begin(), within.end(), [](const Move& m) { return m.by_edge(); }), within.end());
            all.erase(std::remove_if(all.begin(), all.end(), [](const Move& m) { return m.by_edge(); }), all.end());
            ASSERT_EQ(expected.size(), within.size());
            for (std::size_t i = 0; i < within.size(); ++i) {
                EXPECT_EQ(expected[i].text, within[i].text);
                EXPECT_TRUE(expected[i].start == within[i].start && expected[i].ending == within[i].ending) << within[i].text;
            }
            kept += within.size(), left_out += all.size() - within.size();
        }
    EXPECT_GT(kept, 50u);
    EXPECT_GT(left_out, 50u);
    EXPECT_GT(over_edges, 10u);
    EXPECT_GT(off_edges, 10u);
}

TEST(TransferTableTests, AnEndingNoCeilingSpotGetsToIsNotWorkedOut) {
    // A long floor with a low ceiling over its X- end only; past its X+ end a lower top with higher ones behind it. A jump
    // from the floor's X+ end blips there, one that hits the ceiling can't.
    const Scene s = prepare_scene(json(R"({"version": 1, "sceneModel": "collision_boxes", "geometryBounds": [-10, -8, -10, 40, 12, 10],
        "initial": {"position": [1, 2, 1], "velocity": [0, -0.0784000015258789, 0], "yaw": -90},
        "startBlock": "floor", "goalBlock": "low", "maxWallHits": 0, "maxContactCombinations": 0,
        "blocks": [{"id": "floor", "boxes": [[0, 1, 0, 20, 2, 2]]}, {"id": "lid", "boxes": [[0, 4.5, 0, 1, 5.5, 2]]},
                   {"id": "low", "boxes": [[20, 0, 0, 22, 1.5, 2]]}, {"id": "a", "boxes": [[22, 0, 0, 23, 1.7, 0.6]]},
                   {"id": "b", "boxes": [[22, 0, 0.6, 23, 1.85, 1.3]]}, {"id": "c", "boxes": [[22, 0, 1.3, 23, 2, 2]]}]})"));
    const SceneGeometry& geometry = scene_geometry(s);
    std::map<StartKind, std::size_t> pairs, blips;  // blips past the X+ end looked at and given, by start
    std::size_t looked_at = 0;
    const TransferReach reach{[](bool, const HeldRegions&) { return true; },
                              [&](bool, const HeldRegions& held) {
                                  looked_at += std::count_if(held.begin(), held.end(), [](const auto& h) { return h.second[0] > 19; }) > 1;
                                  for (const auto& [i, a] : held)
                                      for (const auto& [j, b] : held)
                                          if (i < j && apart(a, b) > .7 * static_cast<double>(j - i)) return false;
                                  return true;
                              }};
    transfer_table(s, geometry, geometry.launch_on("floor"), reach, [&](const AirborneStart& start) {
        pairs[start.kind] += std::exchange(looked_at, 0);
        for (const FlightEnding& e : start.endings) blips[start.kind] += e.kind == EndingKind::blip && e.via == "low";
    });
    EXPECT_GT(blips[StartKind::jump], 0u);
    EXPECT_GT(pairs[StartKind::jump], 0u);
    ASSERT_TRUE(blips.count(StartKind::ceiling));
    EXPECT_EQ(blips[StartKind::ceiling], 0u);
    EXPECT_EQ(pairs[StartKind::ceiling], 0u);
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
        c.scene = std::make_shared<const GenerationScene>(s);  // no gate
        c.any_start = true;
        c.launch = AnchorScene(s).launch_of(p);
        std::vector<std::pair<MovementChoice, Program>> out;
        for (const MovementType kind : types)
            for (const MovementChoice& choice : generate_choices(kind, c))
                if (std::optional<Program> child = append_choice(p, choice)) out.emplace_back(choice, *child);
        return out;
    };
    auto landed = [](const Program& p) { return p.profile.grounded.back() && p.terminal_support.has_value(); };
    // Each first move's landings by how it starts (a slab boost as -1), the face it starts by (a ceiling hit's ceiling,
    // a grind's or corner jump cancel's case face) and the face it lands on.
    using Kind = std::tuple<int, std::optional<std::string>, std::string>;
    std::map<Kind, std::int64_t> fastest;
    auto note = [&](int start, const std::optional<std::string>& via, const Program& end) {
        const auto [it, inserted] = fastest.emplace(Kind{start, via, *end.terminal_support}, end.profile.duration);
        if (!inserted) it->second = std::min(it->second, end.profile.duration);
    };
    for (const auto& [choice, move] : children(root)) {
        if (!landed(move)) continue;  // every move from the ground lands whole
        if (!choice.profile.jump.at(0)) {  // a run-off: its walk-off input, then its fall
            if (move.terminal_support != "start") note(static_cast<int>(StartKind::walk_off), std::nullopt, move);
            continue;
        }
        bool plain = true;
        for (const ContactEvent& e : choice.profile.contact_events)
            if (e.role == ContactRole::ceiling) {
                note(static_cast<int>(StartKind::ceiling), e.face, move);
                plain = false;
            }
        for (const CaseEvent& e : choice.profile.case_events) {
            plain = false;
            if (e.movement_case == MovementCase::grind) note(static_cast<int>(StartKind::grind), e.face, move);
            if (e.movement_case == MovementCase::slab_boost) note(-1, e.face, move);
            if (e.movement_case == MovementCase::corner_jump_cancel)
                note(static_cast<int>(StartKind::corner_jump_cancel), e.face, move);
        }
        if (plain) note(static_cast<int>(StartKind::jump), std::nullopt, move);
    }
    auto key_of = [](const AirborneStart& start, const FlightEnding& ending) {
        const bool named = start.kind != StartKind::jump && start.kind != StartKind::walk_off;
        return Kind{static_cast<int>(start.kind), named ? start.via : std::nullopt, ending.target.face};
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
            const auto built = fastest.find(key_of(start, ending));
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
        const auto built = fastest.find(Kind{-1, move.target.face, move.target.face});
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

void expect_well_formed(const TransferTable& table);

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
        case StartKind::corner_jump_cancel:
        case StartKind::slab_boost: EXPECT_TRUE(start.via && is_step_neighbour(*start.via)); break;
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
    // Slab, 0.5 above start: a normal step (one input) and a slab boost (two). Ledge, as high as start: a level step.
    ASSERT_EQ(3u, table.ground.size());
    EXPECT_EQ(GroundKind::level_step, table.ground[2].kind);
    EXPECT_EQ((Launch{"ledge", start_face.plane, true}), table.ground[2].target);
    EXPECT_EQ(1, table.ground[2].airtime);
    EXPECT_EQ(GroundKind::slab_boost, table.ground[0].kind);
    EXPECT_EQ((Launch{"slab", geometry.face("slab").plane, true}), table.ground[0].target);
    EXPECT_EQ(2, table.ground[0].airtime);
    EXPECT_EQ(GroundKind::step, table.ground[1].kind);
    EXPECT_EQ((Launch{"slab", geometry.face("slab").plane, true}), table.ground[1].target);
    EXPECT_EQ(1, table.ground[1].airtime);
    // Both enter slab's top by the same ways, and the walk-off leaves start by each of its ways, from each rectangle of
    // start bordering it.
    EXPECT_EQ(rows_of(table.ground[0].variants), rows_of(table.ground[1].variants));
    for (const AirborneStart& start : table.starts) {
        if (start.kind != StartKind::walk_off) continue;
        std::set<std::pair<Region, std::vector<ConstraintRow>>> expected, listed;
        for (const Region& r : start_face.regions)
            for (const FaceSide& way : ways_off(start_face)) {
                const std::vector<const Edge*> touched = touched_edges(start_face, way.region);
                if (std::any_of(touched.begin(), touched.end(),
                                [&](const Edge* e) { return borders(*e, r, way.region); }))
                    expected.insert({r, with_part(way_rows(way, 0, "walk_off:start"), RowPart::variant)});
            }
        for (const TransferVariant& v : start.variants) listed.insert({v.launch.value(), v.rows});
        EXPECT_GT(start_face.regions.size(), 1u);  // so the rectangles matter
        EXPECT_EQ(expected, listed);
    }
    expect_well_formed(table);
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
    case StartKind::slab_boost: return "slab_boost";
    }
    return "";
}

std::string ground_name(GroundKind kind) {
    switch (kind) {
    case GroundKind::slab_boost: return "slab_boost";
    case GroundKind::step: return "step";
    case GroundKind::level_step: return "level_step";
    case GroundKind::step_over: return "step_over";
    }
    return "";
}

std::string trace_of(const Path& p) {
    return p.start + " via " + p.via.value_or("-") + ", " + (p.ending.empty() ? "ground" : p.ending) + " from " +
           p.lower.value_or("-") + " by " + p.higher.value_or("-") + " onto " + p.target.face + " at " +
           std::to_string(p.target.feet) + (p.target.supported ? "" : " (pretend)");
}

using Rows = std::vector<ConstraintRow>;

Rows joined(Rows a, const Rows& b) {
    a.insert(a.end(), b.begin(), b.end());
    return a;
}

// Every path of the table with the rows of each start variant and ending variant it pairs, the start's first (a whole
// transfer's rows); with `endings_only`, each ending variant's rows alone.
std::map<Path, std::set<Rows>> table_rows(const TransferTable& table, bool endings_only = false) {
    std::map<Path, std::set<Rows>> out;
    for (const AirborneStart& start : table.starts)
        for (const FlightEnding& e : start.endings) {
            std::set<Rows>& rows =
                out[Path{start_name(start.kind), start.via, ending_name(e.kind), e.via, e.higher, e.target}];
            for (const EndingVariant& variant : e.variants)
                for (const std::vector<std::size_t>* list : {&variant.forward, &variant.side, &variant.backward})
                    for (std::size_t i : *list)
                        rows.insert(endings_only ? variant.rows : joined(start.variants.at(i).rows, variant.rows));
        }
    for (const GroundMove& move : table.ground) {
        std::set<Rows>& rows =
            out[Path{ground_name(move.kind), std::nullopt, "", std::nullopt, std::nullopt, move.target}];
        for (const TransferVariant& v : move.variants) rows.insert(v.rows);
    }
    return out;
}

// The variant layout every table holds: each node has a variant, every row is a variant row, a jump has one empty
// variant, each ending variant pairs with exactly the variants of its start whose rows hold together with its own,
// each in one landing group, ascending (a start with no crossing: all side), and every start variant pairs with some
// ending variant.
void expect_well_formed(const TransferTable& table) {
    auto variant_rows = [](const Rows& rows) {
        return std::all_of(rows.begin(), rows.end(), [](const ConstraintRow& r) { return r.part == RowPart::variant; });
    };
    for (const AirborneStart& start : table.starts) {
        SCOPED_TRACE(start_name(start.kind) + " via " + start.via.value_or("-"));
        EXPECT_FALSE(start.variants.empty());
        EXPECT_FALSE(start.endings.empty());
        if (start.kind == StartKind::jump) EXPECT_EQ(std::vector<Rows>{Rows{}}, rows_of(start.variants));
        for (const TransferVariant& v : start.variants) EXPECT_TRUE(variant_rows(v.rows));
        std::set<std::size_t> paired;
        for (const FlightEnding& e : start.endings) {
            SCOPED_TRACE(ending_name(e.kind) + " onto " + e.target.face);
            EXPECT_FALSE(e.variants.empty());
            for (const EndingVariant& variant : e.variants) {
                EXPECT_FALSE(variant.rows.empty());
                EXPECT_TRUE(variant_rows(variant.rows));
                std::vector<std::size_t> holding;
                for (std::size_t i = 0; i < start.variants.size(); ++i)
                    if (rows_bound_regions(joined(start.variants[i].rows, variant.rows))) holding.push_back(i);
                EXPECT_FALSE(holding.empty());
                std::vector<std::size_t> listed;
                for (const std::vector<std::size_t>* list : {&variant.forward, &variant.side, &variant.backward}) {
                    EXPECT_TRUE(std::is_sorted(list->begin(), list->end()));
                    listed.insert(listed.end(), list->begin(), list->end());
                }
                std::sort(listed.begin(), listed.end());
                EXPECT_EQ(holding, listed);  // each once, in one group
                // A walk-off from a pretend launch has one empty variant and no crossing.
                const bool crossing =
                    start.kind == StartKind::walk_off
                        ? rows_of(start.variants) != std::vector<Rows>{Rows{}}
                        : start.kind == StartKind::grind || start.kind == StartKind::corner_jump_cancel ||
                              start.kind == StartKind::slab_boost;
                if (!crossing) EXPECT_EQ(holding, variant.side);
                paired.insert(holding.begin(), holding.end());
            }
        }
        EXPECT_EQ(start.variants.size(), paired.size());  // no start variant pairs with nothing
    }
    for (const GroundMove& move : table.ground) {
        SCOPED_TRACE("ground onto " + move.target.face);
        EXPECT_FALSE(move.variants.empty());
        for (const TransferVariant& v : move.variants) EXPECT_TRUE(!v.rows.empty() && variant_rows(v.rows));
    }
}

// Every path of the table from `launch`, with its airtime.
std::map<Path, std::int64_t> table_paths(const TransferTable& table) {
    std::map<Path, std::int64_t> out;
    for (const AirborneStart& start : table.starts)
        for (const FlightEnding& e : start.endings)
            out[Path{start_name(start.kind), start.via, ending_name(e.kind), e.via, e.higher, e.target}] = e.airtime;
    for (const GroundMove& move : table.ground)
        out[Path{ground_name(move.kind), std::nullopt, "", std::nullopt, std::nullopt, move.target}] = move.airtime;
    return out;
}

// The path and airtime of each move generation builds with the gate, as production runs it (the gate, each program's
// launch), from `root` and after each of up to `runs` plain runs, as the take-off search builds its levels: the move's
// own ending, or, when it ends in the air, its children's. A plain run (one input, no jump, ending on the face it
// started on: node.cpp's plain_run) is not a transfer; it is the next level's base. Each with the program it
// ends, the rows the move added past its base (ticks from the move's state 0) and its base's sibling key. With `gated`
// false, generation runs with no gate (no reach check: every face, rectangle, way and corner).
struct Generated {
    Path path;
    std::int64_t airtime;
    Program end;
    Rows rows;
    std::string base;
};
std::vector<Generated> generated_ends(const Scene& scene, const Program& root, int runs, bool gated = true) {
    InteractionGate gate(scene);
    const AnchorScene anchors(scene);
    const auto generation_scene = std::make_shared<const GenerationScene>(scene);
    auto children = [&](const Program& p) {
        std::vector<std::pair<MovementChoice, Program>> out;
        for (const MovementType kind : {MovementType::normal, MovementType::ceiling, MovementType::stepping}) {
            GenerationContext c = test::context(p, gate);
            if (!gated) {
                c.gate = nullptr;
                c.scene = generation_scene;
                c.any_start = true;
            }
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
        bool rises = false;  // the case's top is above the feet
        std::optional<std::string> case_face, ceiling;
        for (const CaseEvent& e : choice.profile.case_events)
            if (e.movement_case == MovementCase::normal_step || e.movement_case == MovementCase::step_over ||
                e.movement_case == MovementCase::slab_boost || e.movement_case == MovementCase::grind ||
                e.movement_case == MovementCase::corner_jump_cancel) {
                taking_off = e.movement_case;
                case_face = e.face;
                rises = e.plane > choice.profile.position.at(0);
            }
        for (const ContactEvent& e : choice.profile.contact_events)
            if (e.role == ContactRole::ceiling) ceiling = e.face;
        Path path;
        if (!choice.profile.jump.at(0)) {
            path.start = taking_off == MovementCase::step_over     ? "step_over"
                         : taking_off != MovementCase::normal_step ? "walk_off"
                         : rises                                   ? "step"
                                                                   : "level_step";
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
        const std::set<std::string> ground{"step", "level_step", "step_over", "slab_boost"};
        path.ending = ground.count(path.start) ? "" : "land";
        return path;
    };
    std::vector<Generated> out;
    std::vector<Program> bases{root};
    for (int level = 0; level <= runs; ++level) {
        std::vector<Program> next;
        for (const Program& base : bases)
            for (const auto& [choice, move] : children(base)) {
                if (choice.profile.duration == 1 && !choice.profile.jump.at(0) && base.terminal_support &&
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
                            if (path.start == "slab_boost") path.via = e.lower_face;  // a start, not the ground move
                        }
                    }
                    Rows rows(end.profile.position_constraints.begin() +
                                  static_cast<std::ptrdiff_t>(base.profile.position_constraints.size()),
                              end.profile.position_constraints.end());
                    for (ConstraintRow& row : rows)
                        if (row.t1) *row.t1 -= base.profile.duration;
                    out.push_back({path, end.profile.duration - base.profile.duration, end, rows, sibling_key(anchors, base)});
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

// Expects every move generated from `root` (after up to `runs` plain runs) in the table from its launch, with the
// generator's airtime and, row for row, one of the path's start/ending variant pairs (every generated row a variant
// row); returns the starts, endings and start/ending pairs compared. A miss is an entry the table lost, a reach radius
// tighter than generation's, or a variant the table writes differently.
std::set<std::string> expect_generated_in_table(const Scene& scene, const Program& root, int runs) {
    InteractionGate gate(scene);
    const TransferTable& transfers = gate.transfers(AnchorScene(scene).launch_of(root));
    expect_well_formed(transfers);
    const std::map<Path, std::int64_t> table = table_paths(transfers);
    const std::map<Path, std::set<Rows>> rows = table_rows(transfers);
    std::set<std::string> compared;
    // Each generated walk-off's landing group (0: forward or side, 1: backward), by path and ending variant:
    // generation's drop rule takes the ways of one group per landing rectangle.
    std::map<std::pair<Path, Rows>, std::set<int>> groups;
    for (const Generated& g : generated_ends(scene, root, runs)) {
        SCOPED_TRACE(trace_of(g.path));
        if (g.path.start == "walk_off")
            for (const AirborneStart& start : transfers.starts)
                for (const FlightEnding& e : start.endings) {
                    const Path p{start_name(start.kind), start.via, ending_name(e.kind), e.via, e.higher, e.target};
                    if (p < g.path || g.path < p) continue;
                    for (const EndingVariant& v : e.variants)
                        for (const auto& [list, group] : {std::pair{&v.forward, 0}, {&v.side, 0}, {&v.backward, 1}})
                            for (std::size_t i : *list)
                                if (joined(start.variants[i].rows, v.rows) == g.rows)
                                    groups[{p, v.rows}].insert(group);
                }
        const auto entry = table.find(g.path);
        EXPECT_NE(table.end(), entry);
        if (entry == table.end()) continue;
        EXPECT_EQ(entry->second, g.airtime);
        EXPECT_TRUE(rows.at(g.path).count(g.rows)) << g.rows.size() << " rows, none the table's";
        EXPECT_TRUE(std::all_of(g.rows.begin(), g.rows.end(),
                                [](const ConstraintRow& r) { return r.part == RowPart::variant; }));
        compared.insert(g.path.start);
        if (!g.path.ending.empty()) compared.insert({g.path.ending, g.path.start + "/" + g.path.ending});
    }
    for (const auto& [key, in] : groups) {
        SCOPED_TRACE(trace_of(key.first));
        EXPECT_EQ(1u, in.size()) << "generated walk-off ways from both landing groups";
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
    for (const char* kind : {"ceiling", "grind", "jump", "slab_boost", "step", "level_step", "walk_off", "land"})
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

// A stair of half blocks along +x: start (top 2), slab (2.5, z 0..`slab_z`) and high (3, z 0..1), 0.5 deep each.
Scene stair_course(double slab_z) {
    return prepare_scene(json(R"({"version": 1, "sceneModel": "collision_boxes",
        "geometryBounds": [-10, -8, -10, 20, 12, 10],
        "initial": {"position": [0.4, 2, 0.5], "velocity": [0, -0.0784000015258789, 0], "yaw": -90},
        "startBlock": "start", "goalBlock": "high", "maxWallHits": 0, "maxContactCombinations": 0,
        "blocks": [{"id": "start", "boxes": [[0, 1, 0, 1, 2, 3]]},
                   {"id": "slab", "boxes": [[1, 1, 0, 1.5, 2.5, )" + std::to_string(slab_z) + R"(]]},
                   {"id": "high", "boxes": [[1.5, 1, 0, 2, 3, 1]]}]})"));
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
    // table with its airtime. A higher top below the landing tick gives a blip-up and corner blip-up, one above it a
    // blip and corner blip (blip_course after a walk-off, a grind or a ceiling hit; cancel_course after a corner jump
    // cancel); course() and the blip-up fixture give the jump's.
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
    for (Scene s : {stair_course(1), stair_course(3)}) cases.push_back({s, on_start(s), 4});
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
    // A slab boost stands at its top's height on its landing tick, so every higher top is above it: no blip-up.
    for (const char* ending : {"blip", "corner_blip"})
        EXPECT_TRUE(compared.count(std::string("slab_boost/") + ending)) << "slab_boost then " << ending;
    for (const char* ending : {"blip_up", "corner_blip_up"})
        EXPECT_FALSE(compared.count(std::string("slab_boost/") + ending)) << "slab_boost then " << ending;
}

TEST(TransferTableTests, ASlabBoostStepsUpAgainOnItsLandingTick) {
    // Up a stair of half blocks: the boost onto slab goes on to high in the same two ticks. Its plain landing on slab
    // is the ground move, not an ending, and with nothing higher beside slab the start is left out.
    const Scene s = stair_course(1);
    InteractionGate gate(s);
    const TransferTable& table = gate.transfers(Launch{"start", 2., true});
    const auto boost = std::find_if(table.starts.begin(), table.starts.end(),
                                    [](const AirborneStart& start) { return start.kind == StartKind::slab_boost; });
    ASSERT_NE(table.starts.end(), boost);
    EXPECT_EQ(std::optional<std::string>("slab"), boost->via);
    const FlightEnding* blip = nullptr;
    for (const FlightEnding& e : boost->endings) {
        EXPECT_NE(EndingKind::land, e.kind);
        if (e.kind == EndingKind::blip) blip = &e;
    }
    ASSERT_NE(nullptr, blip);
    EXPECT_EQ(2, blip->airtime);
    EXPECT_EQ((Launch{"high", 3., true}), blip->target);
    EXPECT_EQ((std::vector<double>{2., 2.5, 3.}), blip->trace->position);
    const auto plain = [](const TransferTable& t) {
        return std::count_if(t.ground.begin(), t.ground.end(), [](const GroundMove& m) {
            return m.kind == GroundKind::slab_boost && m.target.face == "slab" && m.airtime == 2;
        });
    };
    EXPECT_EQ(1, plain(table));
    const Scene flat = course();
    InteractionGate flat_gate(flat);
    const TransferTable& alone = flat_gate.transfers(Launch{"start", 2., true});
    EXPECT_EQ(1, plain(alone));
    for (const AirborneStart& start : alone.starts) EXPECT_NE(StartKind::slab_boost, start.kind);
}

TEST(TransferTableTests, EachVariantKeepsItsJudgedRectangleAndItsCrossing) {
    // Beside its rows, each variant keeps the rectangle generation judges and the span of its rows that is its way in
    // or corner, checked against the helpers that write them: a judged rectangle is one of its face's, an entry's span
    // an `entries` result for it, a corner's `corner_rows` of one of the face's convex corners, and the rows outside
    // the span the judged (and a blip family's lower) rectangle's rows. A blip family's entry or corner depends on its
    // trace's height, which the table does not keep, so there the rows around the span are checked.
    std::set<std::string> seen;
    for (const Scene& s : {course(), blip_course(1.7, 2, ""), blip_course(1.9, 2, ""), blip_course(1.7, 2, kLowLid),
                           blip_course(1.9, 2, kLowLid), cancel_course(0.7, 2), cancel_course(0.85, 2),
                           stair_course(3)}) {
        InteractionGate gate(s);
        const SceneGeometry& geometry = gate.geometry();
        const Launch launch = geometry.launch_on("start");
        auto part = [](Rows rows) { return with_part(std::move(rows), RowPart::variant); };
        auto span = [](const TransferVariant& v) {
            return Rows(v.rows.begin() + static_cast<std::ptrdiff_t>(v.crossing_begin),
                        v.rows.begin() + static_cast<std::ptrdiff_t>(v.crossing_end));
        };
        auto after_span = [](const TransferVariant& v) {
            return Rows(v.rows.begin() + static_cast<std::ptrdiff_t>(v.crossing_end), v.rows.end());
        };
        auto no_span = [](const TransferVariant& v) { return v.crossing_begin == 0 && v.crossing_end == 0; };
        auto face_rectangle = [](const Face& f, const std::optional<Region>& r) {
            return r && std::find(f.regions.begin(), f.regions.end(), *r) != f.regions.end();
        };
        auto an_entry = [&](const Face& f, const TransferVariant& v, double y, std::int64_t state,
                            const std::string& name) {
            const std::vector<EdgeEntry> all = entries(f, *v.judged, y, state, name);
            return v.crossing_begin < v.crossing_end && std::any_of(all.begin(), all.end(), [&](const EdgeEntry& e) {
                       return part(e.rows) == span(v);
                   });
        };
        auto a_corner = [&](const Face& f, const Rows& rows, double y, std::int64_t first) {
            for (std::int64_t xdir : {-1, 1})
                for (std::int64_t zdir : {-1, 1})
                    for (const Corner& c : convex_corners(f, xdir, zdir, y))
                        if (part(corner_rows(c, first, first + 1, xdir)) == rows) return true;
            return false;
        };
        for (const AirborneStart& start : gate.transfers(launch).starts) {
            SCOPED_TRACE(start_name(start.kind) + " via " + start.via.value_or("-"));
            for (const TransferVariant& v : start.variants) {
                seen.insert(start_name(start.kind));
                switch (start.kind) {
                case StartKind::jump:
                case StartKind::walk_off:
                    EXPECT_FALSE(v.judged);
                    EXPECT_TRUE(no_span(v));
                    break;
                case StartKind::ceiling: {
                    const Face& underside = geometry.face(*start.via);
                    ASSERT_TRUE(face_rectangle(underside, v.judged));
                    EXPECT_TRUE(no_span(v));
                    EXPECT_EQ(part(finite_rows(1, *v.judged, *v.rows.at(0).t1)), v.rows);
                    break;
                }
                case StartKind::grind: {
                    const Face& underside = geometry.face(*start.via);
                    ASSERT_TRUE(face_rectangle(underside, v.judged));
                    EXPECT_EQ(0u, v.crossing_begin);
                    EXPECT_TRUE(an_entry(underside, v, underside.plane, 0, "grind:outside"));
                    EXPECT_EQ(part(rectangle_rows(*v.judged, 1, region_rows(After::underside))), after_span(v));
                    break;
                }
                case StartKind::slab_boost: {
                    const Face& onto = geometry.face(*start.via);
                    ASSERT_TRUE(face_rectangle(onto, v.judged));
                    EXPECT_EQ(0u, v.crossing_begin);
                    EXPECT_TRUE(an_entry(onto, v, launch.feet, 0, "case:outside"));
                    EXPECT_EQ(part(rectangle_rows(*v.judged, 1, region_rows(After::top))), after_span(v));
                    seen.insert("slab_boost start");
                    break;
                }
                case StartKind::corner_jump_cancel:
                    EXPECT_FALSE(v.judged);
                    EXPECT_EQ(0u, v.crossing_begin);
                    EXPECT_EQ(v.rows.size(), v.crossing_end);
                    EXPECT_TRUE(a_corner(geometry.face(*start.via), v.rows, launch.feet, 0));
                    break;
                }
            }
            for (const FlightEnding& e : start.endings) {
                SCOPED_TRACE(ending_name(e.kind) + " onto " + e.target.face);
                const std::int64_t landing = e.airtime - 1;
                for (const EndingVariant& v : e.variants) {
                    seen.insert(ending_name(e.kind));
                    if (e.kind == EndingKind::land) {
                        ASSERT_TRUE(face_rectangle(geometry.face(e.target.face), v.judged));
                        EXPECT_TRUE(no_span(v));
                        EXPECT_EQ(part(finite_rows(1, *v.judged, landing)), v.rows);
                        continue;
                    }
                    // The lower rectangle's rows, then the span.
                    const Face& lower = geometry.face(*e.via);
                    EXPECT_TRUE(std::any_of(lower.regions.begin(), lower.regions.end(), [&](const Region& a) {
                        return Rows(v.rows.begin(), v.rows.begin() + static_cast<std::ptrdiff_t>(v.crossing_begin)) ==
                               part(rectangle_rows(a, landing, kLandingRows));
                    }));
                    EXPECT_LT(v.crossing_begin, v.crossing_end);
                    if (e.kind == EndingKind::corner_blip || e.kind == EndingKind::corner_blip_up) {
                        EXPECT_FALSE(v.judged);
                        EXPECT_EQ(v.rows.size(), v.crossing_end);
                        continue;
                    }
                    // A blip or blip-up: the entry's rows, then the judged top rectangle's on the grounded tick.
                    ASSERT_TRUE(face_rectangle(geometry.face(*e.higher), v.judged));
                    const std::string entry = e.kind == EndingKind::blip ? "blip:wall_avoid" : "blip_up:outside";
                    for (const ConstraintRow& row : span(v)) {
                        EXPECT_EQ(entry, row.name.value_or(""));
                        EXPECT_EQ(landing, row.t1.value_or(-1));
                    }
                    EXPECT_EQ(part(rectangle_rows(*v.judged, landing + 1, region_rows(After::top))), after_span(v));
                }
            }
        }
        for (const GroundMove& move : gate.transfers(launch).ground) {
            SCOPED_TRACE("ground onto " + move.target.face);
            const Face& higher = geometry.face(move.target.face);
            for (const TransferVariant& v : move.variants) {
                seen.insert(ground_name(move.kind));
                ASSERT_TRUE(face_rectangle(higher, v.judged));
                EXPECT_EQ(0u, v.crossing_begin);
                EXPECT_TRUE(an_entry(higher, v, launch.feet, 0, "case:outside"));
                const Rows top = part(rectangle_rows(*v.judged, 1, region_rows(After::top)));
                if (move.kind != GroundKind::level_step) {
                    EXPECT_EQ(top, after_span(v));
                    continue;
                }
                // Then a way off start on the entry's own state.
                const std::vector<FaceSide> ways = ways_off(geometry.face("start"));
                EXPECT_TRUE(std::any_of(ways.begin(), ways.end(), [&](const FaceSide& way) {
                    return joined(top, part(way_rows(way, 0, "walk_off:start"))) == after_span(v);
                }));
            }
        }
    }
    for (const char* kind : {"jump", "walk_off", "ceiling", "grind", "corner_jump_cancel", "land", "blip", "blip_up",
                             "corner_blip", "corner_blip_up", "step", "slab_boost", "level_step", "slab_boost start"})
        EXPECT_TRUE(seen.count(kind)) << kind;
}

TEST(TransferTableTests, EachStoredTickIsTheApproachsOwn) {
    // The ticks generation builds its events from, against the approach replay from the grounded state
    // (approach_replays): a ceiling start's hit input is its first rise through the underside; an ending's landing
    // tick (airtime - 1) is its first descent through the face it lands on (a blip family's lower face), and its
    // height the feet's there.
    // A ceiling hit's, grind's and corner jump cancel's ending against its start's own trace: the approach replay with
    // the start's vertical contact (its whole move's schedule).
    std::map<StartKind, std::size_t> endings;
    std::size_t hits = 0, flights = 0, landings = 0;
    for (const Scene& s : {course(), blip_course(1.7, 2, ""), blip_course(1.9, 2, ""), cancel_course(0.7, 2),
                           stair_course(1)}) {
        InteractionGate gate(s);
        const GenerationContext c = test::context(on_start(s), gate);
        std::map<bool, Trace> approach;
        for (const test::Replay& a : test::approach_replays(c)) approach.emplace(a.jumping, a.trace);
        for (const AirborneStart& start : gate.transfers(c.launch).starts) {
            std::optional<Trace> own;  // the start's own trace, for a start with a contact of its own
            const double feet = c.state.position;
            if (start.kind == StartKind::ceiling) {
                EXPECT_EQ(first_rise(approach.at(true), gate.geometry().face(start.via.value()).plane), start.hit);
                ++hits;
                const double plane = gate.geometry().face(*start.via).plane;
                own = replay(c.state, 200, true, {VerticalContact{*start.hit + 1, 1, plane}}, {}, c.threshold);
            } else if (start.kind == StartKind::grind || start.kind == StartKind::corner_jump_cancel) {
                const Face& via = gate.geometry().face(start.via.value());
                CaseEvent event;
                event.movement_case =
                    start.kind == StartKind::grind ? MovementCase::grind : MovementCase::corner_jump_cancel;
                event.input = 0;
                event.plane = feet;
                if (start.kind == StartKind::grind) event.clearance = via.plane - feet;
                else event.higher_height = via.plane;
                own = replay(c.state, 200, true, {case_contact(event)}, {}, c.threshold);
            } else if (start.kind == StartKind::slab_boost) {
                CaseEvent event;
                event.movement_case = MovementCase::slab_boost;
                event.input = 0;
                event.plane = gate.geometry().face(start.via.value()).plane;
                own = replay(c.state, 200, true, {case_contact(event)}, {}, c.threshold);
            }
            const Trace& trace = own ? *own : approach.at(start.kind != StartKind::walk_off);
            for (const FlightEnding& ending : start.endings) {
                if (own) ++endings[start.kind];
                const Face& face = gate.geometry().face(ending.kind == EndingKind::land ? ending.target.face
                                                                                        : ending.via.value());
                const std::optional<std::int64_t> landing = first_descent(trace, face.plane);
                ASSERT_TRUE(landing.has_value());
                EXPECT_EQ(*landing, ending.airtime - 1);
                EXPECT_EQ(trace.position.at(static_cast<std::size_t>(*landing)), ending.height);
                ++(ending.kind == EndingKind::land ? landings : flights);
            }
        }
    }
    EXPECT_GT(hits, 0u);
    EXPECT_GT(flights, 0u);
    EXPECT_GT(landings, 0u);
    EXPECT_GT(endings[StartKind::ceiling], 0u);
    EXPECT_GT(endings[StartKind::corner_jump_cancel], 0u);
    EXPECT_GT(endings[StartKind::slab_boost], 0u);
}

Scene scene_of(const std::string& position, const std::string& goal, const std::string& blocks);  // below

TEST(TransferTableTests, EveryStartsLandEndingIsBuiltWhole) {
    // A jump, and a ceiling hit, grind and corner jump cancel, whose start comes first in the same move: some land
    // ending of each is built by its start's generator (start_generator) and lasts the table's airtime.
    std::map<StartKind, std::size_t> landings;
    // A grind into lid (underside 2.3 in player space over x -0.3..1.3) from beside it on start (x up to 2.3), its
    // +x side, landing back on start.
    const Scene grind = scene_of("[1.5, 2, 0.5]", "east", R"({"id": "start", "boxes": [[0, 1, 0, 2, 2, 1]]},
        {"id": "east", "boxes": [[3, 0, -1, 4, 1.5, 2]]}, {"id": "lid", "boxes": [[0, 4.1, 0, 1, 5, 1]]})");
    for (const Scene& s : {course(), cancel_course(0.7, 2), grind}) {
        InteractionGate gate(s);
        const GenerationContext c = test::context(on_start(s), gate);
        auto built = [&](MovementType type, const std::function<bool(const MovementChoice&)>& is) {
            const std::vector<MovementChoice> all = generate_choices(type, c);
            return std::any_of(all.begin(), all.end(), is);
        };
        for (const AirborneStart& start : gate.transfers(c.launch).starts) {
            if (start.kind == StartKind::walk_off) continue;
            const MovementType type = start.kind == StartKind::jump                 ? MovementType::normal
                                      : start.kind == StartKind::corner_jump_cancel ? MovementType::stepping
                                                                                     : MovementType::ceiling;
            // Whether `choice` starts as `start` does: its first case (a grind or cancel) or its ceiling contact on
            // `via`, or a plain jump.
            auto starts_so = [&](const MovementChoice& choice) {
                const Profile& p = choice.profile;
                const bool ceiling = std::any_of(p.contact_events.begin(), p.contact_events.end(), [&](const auto& e) {
                    return e.role == ContactRole::ceiling && e.face == start.via;
                });
                switch (start.kind) {
                case StartKind::jump: return p.jump.at(0) && p.case_events.empty() && p.contact_events.size() == 1;
                case StartKind::ceiling: return ceiling;
                case StartKind::grind:
                case StartKind::corner_jump_cancel:
                    return !p.case_events.empty() && p.case_events.front().face == start.via &&
                           p.case_events.front().movement_case == (start.kind == StartKind::grind
                                                                       ? MovementCase::grind
                                                                       : MovementCase::corner_jump_cancel);
                case StartKind::walk_off:
                case StartKind::slab_boost: return false;  // its plain landing is a ground move
                }
                return false;
            };
            for (const FlightEnding& ending : start.endings) {
                if (ending.kind != EndingKind::land) continue;
                auto lands = [&](const MovementChoice& choice) {
                    return starts_so(choice) && choice.terminal_support == ending.target.face &&
                           choice.profile.duration == ending.airtime && choice.profile.grounded.back();
                };
                landings[start.kind] += built(type, lands);
            }
        }
    }
    for (const StartKind kind :
         {StartKind::jump, StartKind::ceiling, StartKind::grind, StartKind::corner_jump_cancel})
        EXPECT_GT(landings[kind], 0u) << start_name(kind);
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
    // (radius 1.5), so not on low_far, and in two inputs on start, not on flush: within 1.1 but wholly past lid's
    // underside rectangle (x 1.7 on, lid's ends at 1.3), where the grind holds the player on its second state, so the
    // combination contradicts; not on flush_far either. A walk-off (its walk-off input .5, then .4 per later input)
    // lands on flush at 1 (radius .5) and on low at 2 (radius .9: the walk-off input, then the air input landing).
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
    EXPECT_EQ(std::nullopt, at(StartKind::grind, "flush"));
    EXPECT_EQ(std::nullopt, at(StartKind::grind, "flush_far"));
    EXPECT_EQ(std::optional<std::int64_t>(3), at(StartKind::grind, "low"));
    EXPECT_EQ(std::nullopt, at(StartKind::grind, "low_far"));
    EXPECT_EQ(std::optional<std::int64_t>(1), at(StartKind::walk_off, "flush"));
    EXPECT_EQ(std::optional<std::int64_t>(2), at(StartKind::walk_off, "low"));
    for (const char* face : {"start", "flush_far", "low_far"}) EXPECT_EQ(std::nullopt, at(StartKind::walk_off, face));
    // The take-off search's walk-off entries are those walk-offs, at the take-off height too, each at its airtime: not
    // low_far, a jump's landing beyond a walk-off's reach.
    InteractionGate gate(s);
    std::map<std::string, std::int64_t> walk_offs;
    for (const TakeoffEntry& e : faster_takeoff_entries(gate, Launch{"start", 2., true}, {MovementType::normal}))
        if (e.start == StartClass::walk_off) walk_offs[e.key.name.value()] = e.airtime;
    EXPECT_EQ((std::map<std::string, std::int64_t>{{"flush", 1}, {"low", 2}}), walk_offs);
}

TEST(TransferTableTests, ACornerJumpCancelLandsBelowAsAGrindDoes) {
    // course() with the ledge lowered to 1.5: both end their jump tick at the take-off height, so each lower face gets
    // the same airtime from both. At the take-off height the grind lists two inputs onto start and the cancel onto the
    // flush ledge only: on its second state the cancel holds the player past slab's Z- edge, which ledge reaches and
    // start does not, so the cancel onto start contradicts.
    const auto lowered = airtimes_from_start(course("1.5"));
    for (const char* face : {"low", "ledge"}) {
        SCOPED_TRACE(face);
        ASSERT_TRUE(lowered.count({StartKind::grind, face}));
        EXPECT_EQ(lowered.at({StartKind::grind, face}), lowered.at({StartKind::corner_jump_cancel, face}));
    }
    const auto flush = airtimes_from_start(course());
    EXPECT_EQ(2, flush.at({StartKind::corner_jump_cancel, "ledge"}));
    EXPECT_FALSE(flush.count({StartKind::corner_jump_cancel, "start"}));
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
            if (start.kind == StartKind::walk_off)  // a pretend face has no support to leave: no way off it
                EXPECT_EQ(std::vector<Rows>{Rows{}}, rows_of(start.variants));
        for (const AirborneStart& start : gate.transfers(launch).starts)
            if (start.kind == StartKind::jump || start.kind == StartKind::walk_off)
                for (const FlightEnding& ending : start.endings)
                    if (ending.kind == EndingKind::land) table[{start.kind, ending.target.face}] = ending.airtime;
        GenerationContext c;
        c.program = std::make_shared<const Program>(program);
        c.state = boundary_state(program);
        c.scene = std::make_shared<const GenerationScene>(scene);  // no gate
        c.any_start = true;
        c.launch = AnchorScene(scene).launch_of(program);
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

// Start (top 2, x 0..1) and seam (top 2, x 1.65..2.65), 0.65 apart: two faces at one height 0.05 apart in player space,
// so one input from start's +x edge crosses onto seam.
Scene flush_course() {
    return prepare_scene(json(R"({"version": 1, "sceneModel": "collision_boxes",
        "geometryBounds": [-10, -8, -10, 20, 12, 10],
        "initial": {"position": [0.5, 2, 0.5], "velocity": [0, -0.0784000015258789, 0], "yaw": -90},
        "startBlock": "start", "goalBlock": "seam", "maxWallHits": 0, "maxContactCombinations": 0,
        "blocks": [{"id": "start", "boxes": [[0, 1, 0, 1, 2, 1]]},
                   {"id": "seam", "boxes": [[1.65, 1, 0, 2.65, 2, 1]]}]})"));
}

// Start (top 2) and ell and arm (top 2.5, past start's +x edge), flush in an L: one face, "arm+ell", a step neighbour
// of start, of two maximal rectangles overlapping at the corner.
Scene ell_course() {
    return prepare_scene(json(R"({"version": 1, "sceneModel": "collision_boxes",
        "geometryBounds": [-10, -8, -10, 20, 12, 10],
        "initial": {"position": [0.5, 2, 0.5], "velocity": [0, -0.0784000015258789, 0], "yaw": -90},
        "startBlock": "start", "goalBlock": "ell", "maxWallHits": 0, "maxContactCombinations": 0,
        "blocks": [{"id": "start", "boxes": [[0, 1, 0, 1, 2, 1]]}, {"id": "ell", "boxes": [[1.6, 1.5, 0, 2.6, 2.5, 1]]},
                   {"id": "arm", "boxes": [[1.6, 1.5, 1, 3.6, 2.5, 2]]}]})"));
}
const char* const kEll = "arm+ell";

Program on_start_face(const Scene& s);

// The rectangle a one-input case holds the player in at its end.
std::optional<Region> rectangle_after(const Rows& rows) { return named_rectangle(rows, 1, region_rows(After::top)); }

// Whether `rows` hold every row of `part`.
bool holds(const Rows& rows, const Rows& part) {
    return std::all_of(part.begin(), part.end(),
                       [&](const ConstraintRow& r) { return std::find(rows.begin(), rows.end(), r) != rows.end(); });
}

TEST(TransferTableTests, AFlushCrossingIsAWalkOffWithItsWays) {
    // One input from start's edge onto seam, at start's height: an airtime 1 walk-off, leaving start by a way off it
    // like any walk-off. It lands on the way's own state, so only the way across start's +x edge, which seam's
    // rectangle (x 1.35 on) lies past, holds with it: gated generation writes that way alone, and the table lists only
    // it (seam is start's only landing). A run on start itself has no way rows.
    const Scene s = flush_course();
    const Program root = on_start(s);
    std::size_t crossings = 0;
    for (const Generated& g : generated_ends(s, root, 8)) {
        if (g.path.start != "walk_off" || g.path.target.face != "seam") continue;
        EXPECT_EQ(1, g.airtime);
        EXPECT_TRUE(std::any_of(g.rows.begin(), g.rows.end(),
                                [](const ConstraintRow& r) { return r.name == "walk_off:start"; }));
        EXPECT_TRUE(rows_bound_regions(g.rows));
        ++crossings;
    }
    EXPECT_GT(crossings, 0u);  // the generator builds it
    EXPECT_TRUE(expect_generated_in_table(s, root, 8).count("walk_off"));  // with the table's rows
    InteractionGate gate(s);
    const TransferTable& table = gate.transfers(Launch{"start", 2., true});
    bool listed = false;
    for (const AirborneStart& start : table.starts)
        if (start.kind == StartKind::walk_off) {
            std::vector<Rows> plus_x;  // the ways off start bounded only by its +x edge's line
            for (const FaceSide& way : ways_off(gate.geometry().face("start")))
                if (std::all_of(way.bounds.begin(), way.bounds.end(),
                                [](const SideBound& b) { return b.axis == Axis::x && b.direction > 0; }))
                    plus_x.push_back(with_part(way_rows(way, 0, "walk_off:start"), RowPart::variant));
            EXPECT_EQ(1u, plus_x.size());
            EXPECT_EQ(plus_x, rows_of(start.variants));
            for (const FlightEnding& e : start.endings)
                if (e.kind == EndingKind::land && e.target.face == "seam") listed = e.airtime == 1;
        }
    EXPECT_TRUE(listed);
    GenerationContext c = test::context(root, gate);
    c.launch = AnchorScene(s).launch_of(root);
    std::size_t runs = 0;
    for (const MovementChoice& choice : generate_choices(MovementType::normal, c)) {
        if (choice.profile.jump.at(0) || choice.terminal_support != "start") continue;
        ++runs;
        for (const ConstraintRow& r : choice.profile.position_constraints)
            EXPECT_FALSE(r.name && r.name->rfind("walk_off:", 0) == 0) << *r.name;
    }
    EXPECT_GT(runs, 0u);
}

TEST(TransferTableTests, ALevelStepStartsOverNeitherFace) {
    // Start and far, tops at 2 with 0.4 between them in player space: one ground move, far's level step of airtime 1,
    // its variants each a way off start with a way into far on the same state. Generation builds it with those rows.
    const std::string start = R"({"id": "start", "boxes": [[0, 1, 0, 1, 2, 1]]}, )";
    const Scene s = scene_of("[0.5, 2, 0.5]", "far", start + R"({"id": "far", "boxes": [[2, 1, 0, 3, 2, 1]]})");
    InteractionGate gate(s);
    const TransferTable& table = gate.transfers(Launch{"start", 2., true});
    ASSERT_EQ(1u, table.ground.size());
    const GroundMove& step = table.ground[0];
    EXPECT_EQ(GroundKind::level_step, step.kind);
    EXPECT_EQ((Launch{"far", 2., true}), step.target);
    EXPECT_EQ(1, step.airtime);
    EXPECT_FALSE(step.variants.empty());
    const std::vector<Rows> rows = rows_of(step.variants);
    EXPECT_EQ(rows.size(), std::set<Rows>(rows.begin(), rows.end()).size());
    expect_well_formed(table);
    EXPECT_TRUE(expect_generated_in_table(s, on_start(s), 8).count("level_step"));
    // A pretend face over start, left on the next input, has none, even at far's height.
    for (const double feet : {2., 2.05})
        for (const GroundMove& move : gate.transfers(Launch{"start", feet, false}).ground)
            EXPECT_NE(GroundKind::level_step, move.kind) << feet;
    // Nor has a start with no other top near it.
    const Scene alone = scene_of("[0.5, 2, 0.5]", "goal", start + R"({"id": "goal", "boxes": [[6, 1, 0, 7, 2, 1]]})");
    InteractionGate alone_gate(alone);
    EXPECT_TRUE(alone_gate.transfers(Launch{"start", 2., true}).ground.empty());
}

TEST(TransferTableTests, AStepOntoASlightlyLowerFaceEndsAtTheOldHeight) {
    // Far, 0.4 from start in player space, is 0.0625 lower: less than the 0.0784 the tick off start drops, so its side
    // is met and the step ends over it at start's height, a pretend face. Lower than that drop, there is no step.
    const auto scene = [](const std::string& top) {
        return scene_of("[0.5, 2, 0.5]", "far", R"({"id": "start", "boxes": [[0, 1, 0, 1, 2, 1]]},
            {"id": "far", "boxes": [[2, 1, 0, 3, )" + top + ", 1]]}");
    };
    const Scene s = scene("1.9375");
    InteractionGate gate(s);
    const TransferTable& table = gate.transfers(Launch{"start", 2., true});
    ASSERT_EQ(1u, table.ground.size());
    EXPECT_EQ(GroundKind::step_over, table.ground[0].kind);
    EXPECT_EQ((Launch{"far", 2., false}), table.ground[0].target);
    EXPECT_EQ(1, table.ground[0].airtime);
    EXPECT_EQ((std::vector<double>{2., 2.}), table.ground[0].trace->position);
    EXPECT_TRUE(table.ground[0].trace->on_ground.back());
    expect_well_formed(table);
    EXPECT_TRUE(expect_generated_in_table(s, on_start(s), 8).count("step_over"));
    // From there a jump leaves from the old height, and the walk-off lands on far with no air tick (owner, 2026-12-26:
    // "we can jump off, or we can walk off, which will always be a 1t air time").
    bool jumps = false, walks = false;
    for (const AirborneStart& start : gate.transfers(table.ground[0].target).starts)
        for (const FlightEnding& e : start.endings) {
            if (e.kind != EndingKind::land || e.target.face != "far") continue;
            EXPECT_EQ(2., e.trace->position.front());
            jumps = jumps || start.kind == StartKind::jump;
            if (start.kind == StartKind::walk_off) {
                walks = true;
                EXPECT_EQ(1, e.airtime);
            }
        }
    EXPECT_TRUE(jumps);
    EXPECT_TRUE(walks);
    for (const char* top : {"1.9215", "1.875"}) {
        const Scene lower = scene(top);
        InteractionGate lower_gate(lower);
        EXPECT_TRUE(lower_gate.transfers(Launch{"start", 2., true}).ground.empty()) << top;
    }
}

TEST(TransferTableTests, ALevelStepCrossesANotchOfOneFaceAsARunTick) {
    // A U-shaped face: arms along z at x -0.3..1.3 and 1.7..3.3 (player space), joined past z 2.7, so 0.4 of notch
    // between them. After runs on the first arm the player steps onto the second from over the notch: a run tick, no
    // transfer, and from there none leads back.
    const Scene s = scene_of("[0.5, 2, 0.5]", "goal", R"({"id": "start", "boxes": [[0, 1, 0, 1, 2, 4]]},
        {"id": "bar", "boxes": [[1, 1, 3, 2, 2, 4]]}, {"id": "arm", "boxes": [[2, 1, 0, 3, 2, 4]]},
        {"id": "goal", "boxes": [[7, 1, 0, 8, 2, 1]]})");
    InteractionGate gate(s);
    const Program root = on_start_face(s);
    const Face& face = gate.geometry().face(*root.terminal_support);
    ASSERT_EQ(3u, face.regions.size());
    const TransferTable& table = gate.transfers(Launch{face.name, 2., true});
    ASSERT_TRUE(table.run_step);
    EXPECT_EQ((Launch{face.name, 2., true}), table.run_step->target);
    for (const GroundMove& move : table.ground) EXPECT_NE(face.name, move.target.face);
    const auto after = [](const MovementChoice& choice) {  // the rectangle a level step ends in
        return rectangle_after(choice.profile.position_constraints);
    };
    std::vector<Program> bases{root};
    std::size_t crossed = 0, offered_after = 0;
    for (int run = 0; run < 6; ++run) {
        std::vector<Program> next;
        for (const Program& base : bases) {
            GenerationContext c = test::context(base, gate);
            const std::optional<Region> from = last_held_rectangle(c, face);
            ASSERT_TRUE(from);
            for (const MovementChoice& choice : generate_choices(MovementType::normal, c)) {
                if (choice.profile.duration != 1 || choice.profile.jump.at(0) || choice.terminal_support != face.name)
                    continue;
                const std::optional<Program> child = append_choice(base, choice);
                ASSERT_TRUE(child);
                if (!choice.profile.case_events.empty()) {
                    ++crossed;
                    EXPECT_NE(*from, after(choice));  // never back onto the rectangle left
                    EXPECT_EQ(after(choice), last_held_rectangle(test::context(*child, gate), face));
                    const bool stepped = !base.profile.case_events.empty();
                    offered_after += stepped && (*after(choice))[2] < 1.5;  // the first arm again
                }
                next.push_back(*child);
            }
        }
        bases = std::move(next);
    }
    EXPECT_GT(crossed, 0u);
    EXPECT_EQ(0u, offered_after);
    // Every one is over the notch or just past its mouth (z -0.3), never out and back over an edge the arms share with
    // the bar: the outer sides and the far end, whose open space runs on past z 2.7.
    for (const TransferVariant& v : table.run_step->variants) {
        EXPECT_NE(v.launch, v.judged);
        EXPECT_LT(v.way->region[3], 2.8);
    }
    // A face of one rectangle has no such run tick, nor has a pretend face.
    InteractionGate flush(flush_course());
    EXPECT_FALSE(flush.transfers(Launch{"start", 2., true}).run_step);
    EXPECT_FALSE(gate.transfers(Launch{face.name, 2.05, false}).run_step);
}

TEST(TransferTableTests, ALevelStepAndAFlushWalkOffShareNoMove) {
    // From start onto seam, 0.05 apart: the walk-off is over seam on the state the level step is still outside it.
    const Scene s = flush_course();
    InteractionGate gate(s);
    const std::map<Path, std::set<Rows>> rows = table_rows(gate.transfers(Launch{"start", 2., true}));
    const Launch seam{"seam", 2., true};
    const auto walk_offs = rows.find(Path{"walk_off", std::nullopt, "land", std::nullopt, std::nullopt, seam});
    const auto steps = rows.find(Path{"level_step", std::nullopt, "", std::nullopt, std::nullopt, seam});
    ASSERT_NE(rows.end(), walk_offs);
    ASSERT_NE(rows.end(), steps);
    for (const Rows& walk_off : walk_offs->second)
        for (const Rows& step : steps->second) EXPECT_FALSE(rows_bound_regions(joined(walk_off, step)));
}

TEST(TransferTableTests, AnLShapedFaceListsBothArms) {
    // Ell's two maximal rectangles: the jump's landing on it and the step onto it list each (the step's per arm and way
    // in). Generation with the gate builds a landing on both with the table's rows, and a step onto the first alone: by
    // a step's end the player reaches no place on the second that is off the first (duplicate_moves).
    const Scene s = ell_course();
    const Program root = on_start(s);
    InteractionGate gate(s);
    const Face& ell = gate.geometry().face(kEll);
    ASSERT_EQ(2u, ell.regions.size());
    const TransferTable& table = gate.transfers(Launch{"start", 2., true});
    std::optional<std::int64_t> landing;  // the jump's landing tick on ell
    for (const AirborneStart& start : table.starts)
        if (start.kind == StartKind::jump)
            for (const FlightEnding& e : start.endings)
                if (e.kind == EndingKind::land && e.target.face == kEll) {
                    EXPECT_EQ(2u, e.variants.size());
                    landing = e.airtime - 1;
                }
    ASSERT_TRUE(landing);
    const GroundMove* step = nullptr;
    for (const GroundMove& move : table.ground)
        if (move.kind == GroundKind::step && move.target.face == kEll) step = &move;
    ASSERT_NE(nullptr, step);
    for (const Region& r : ell.regions)
        EXPECT_TRUE(std::any_of(step->variants.begin(), step->variants.end(), [&](const TransferVariant& v) {
            return holds(v.rows, rectangle_rows(r, 1, "case:region"));
        }));
    std::set<std::size_t> stepped, landed;  // the arms the generator builds a step onto and a jump landing on
    for (const Generated& g : generated_ends(s, root, 8))
        for (std::size_t k = 0; k < ell.regions.size(); ++k) {
            if (g.path.start == "step" && g.path.target.face == kEll &&
                holds(g.rows, rectangle_rows(ell.regions[k], 1, "case:region")))
                stepped.insert(k);
            if (g.path.start == "jump" && g.path.ending == "land" && g.path.target.face == kEll &&
                holds(g.rows, finite_rows(1, ell.regions[k], *landing)))
                landed.insert(k);
        }
    EXPECT_EQ((std::set<std::size_t>{0}), stepped);
    EXPECT_EQ((std::set<std::size_t>{0, 1}), landed);
    EXPECT_TRUE(expect_generated_in_table(s, root, 8).count("step"));
}

TEST(TransferTableTests, OnePathsVariantsAreOneSiblingGroup) {
    // The moves generation builds along one path from one base (up to its variant rows) differ only in their variant
    // rows: one sibling key per path and base and a program key per distinct set of rows. Two paths or bases share a
    // sibling key exactly when they have the same inputs, landing face and end height.
    std::size_t groups_of_two = 0;
    for (const Scene& s : {ell_course(), blip_course(1.7, 2, "")}) {
        std::map<std::pair<std::string, Path>, std::vector<const Generated*>> groups;
        const std::vector<Generated> ends = generated_ends(s, on_start(s), 8);
        for (const Generated& g : ends) groups[{g.base, g.path}].push_back(&g);
        const AnchorScene anchors(s);
        using Shared = std::tuple<std::vector<bool>, std::vector<bool>, std::vector<bool>, std::string, double>;
        std::map<std::string, Shared> shared;     // sibling key -> what its groups share
        std::map<Shared, std::string> sibling_of;  // and back
        for (const auto& [key, members] : groups) {
            SCOPED_TRACE(trace_of(key.second));
            const std::string sibling = sibling_key(anchors, members.front()->end);
            const Profile& p = members.front()->end.profile;
            const Shared same{p.jump, p.sneak, p.grounded, key.second.target.face, p.position.back()};
            EXPECT_EQ(same, shared.emplace(sibling, same).first->second);
            EXPECT_EQ(sibling, sibling_of.emplace(same, sibling).first->second);
            std::map<std::multiset<ConstraintRow>, std::string> keyed;  // each distinct row set's program key
            for (const Generated* g : members) {
                EXPECT_EQ(sibling, sibling_key(anchors, g->end));
                const std::multiset<ConstraintRow> rows(g->end.profile.position_constraints.begin(),
                                                        g->end.profile.position_constraints.end());
                keyed.emplace(rows, program_key(g->end));
            }
            std::set<std::string> keys;
            for (const auto& [rows, k] : keyed) keys.insert(k);
            EXPECT_EQ(keyed.size(), keys.size());
            if (keyed.size() >= 2) ++groups_of_two;
        }
    }
    EXPECT_GT(groups_of_two, 0u);
}

// A scene of `blocks` (JSON block objects) with the player at `position` on start, its goal `goal`.
Scene scene_of(const std::string& position, const std::string& goal, const std::string& blocks) {
    return prepare_scene(json(R"({"version": 1, "sceneModel": "collision_boxes",
        "geometryBounds": [-10, -8, -10, 20, 12, 10],
        "initial": {"position": )" + position + R"(, "velocity": [0, -0.0784000015258789, 0], "yaw": -90},
        "startBlock": "start", "goalBlock": ")" + goal + R"(", "maxWallHits": 0, "maxContactCombinations": 0,
        "blocks": [)" + blocks + "]}"));
}

// The underside face at `plane`.
const Face& underside_at(const SceneGeometry& geometry, double plane) {
    std::string planes;
    for (const Face* f : geometry.contact_faces(1, -1)) {
        if (std::fabs(f->plane - plane) < 1e-6) return *f;
        planes += " " + f->name + "@" + std::to_string(f->plane);
    }
    throw std::logic_error("no underside at " + std::to_string(plane) + ":" + planes);
}

TEST(TransferTableTests, AMoveGenerationCannotBuildIsNotListed) {
    // Each move below is in the face table's sets and passes the table's formula, but has no variant: no way off the
    // launch face, or no way into the face it rises onto or grinds under. Generation builds none of them, so the table
    // lists none.
    {
        // Start walled on every side by taller tops (3): no way off it, so no walk-off onto low beyond the east wall.
        const Scene s = scene_of("[1.5, 2, 1.5]", "low", R"({"id": "start", "boxes": [[0, 1, 0, 3, 2, 3]]},
            {"id": "west", "boxes": [[-1, 1, -1, 0, 3, 4]]}, {"id": "east", "boxes": [[3, 1, -1, 4, 3, 4]]},
            {"id": "north", "boxes": [[0, 1, 3, 3, 3, 4]]}, {"id": "south", "boxes": [[0, 1, -1, 3, 3, 0]]},
            {"id": "low", "boxes": [[4, 0, 0, 5, 1.5, 3]]})");
        InteractionGate gate(s);
        const Launch launch = AnchorScene(s).launch_of(on_start(s)).value();
        ASSERT_TRUE(ways_off(gate.geometry().face(launch.face)).empty());
        ASSERT_TRUE(gate.geometry().reachable(launch).walk_off.count("low"));  // the face table lists the walk-off
        for (const AirborneStart& start : gate.transfers(launch).starts) EXPECT_NE(StartKind::walk_off, start.kind);
        EXPECT_FALSE(expect_generated_in_table(s, on_start(s), 8).count("walk_off"));  // nor does generation
    }
    {
        // Pad (top 2.5) sits on collar (top 2.2), wider on every side: pad's sides start above the feet (2), so no
        // way into pad's top; collar's sides are open. A step and slab boost onto collar, none onto pad.
        const Scene s = scene_of("[0.5, 2, 1]", "pad", R"({"id": "start", "boxes": [[0, 1, 0, 2, 2, 2]]},
            {"id": "collar", "boxes": [[2, 1, -1, 5, 2.2, 3]]}, {"id": "pad", "boxes": [[3, 2.2, 0, 4, 2.5, 2]]})");
        InteractionGate gate(s);
        const Launch launch = AnchorScene(s).launch_of(on_start(s)).value();
        const Face& from = gate.geometry().face(launch.face);
        ASSERT_TRUE(std::any_of(from.step_neighbours.begin(), from.step_neighbours.end(),
                                [](const Face* f) { return f->name == "pad"; }));
        std::set<std::pair<GroundKind, std::string>> ground;
        for (const GroundMove& move : gate.transfers(launch).ground) ground.insert({move.kind, move.target.face});
        EXPECT_FALSE(ground.count({GroundKind::slab_boost, "pad"}));
        EXPECT_FALSE(ground.count({GroundKind::step, "pad"}));
        EXPECT_TRUE(ground.count({GroundKind::step, "collar"}));
        EXPECT_TRUE(expect_generated_in_table(s, on_start(s), 8).count("step"));
    }
    {
        // Lid (player-space underside 2.3, its box's 4.1 less the player's height) is ringed by blocks whose underside
        // is 2.25: lid's sides are covered just above its underside, so no way under it from outside; the ring's
        // outer sides are open. A grind under the ring only.
        const Scene s = scene_of("[2, 2, 2]", "ring_e", R"({"id": "start", "boxes": [[0, 1, 0, 4, 2, 4]]},
            {"id": "lid", "boxes": [[1, 4.1, 1, 3, 5, 3]]}, {"id": "ring_s", "boxes": [[0, 4.05, 0, 4, 5, 1]]},
            {"id": "ring_n", "boxes": [[0, 4.05, 3, 4, 5, 4]]}, {"id": "ring_w", "boxes": [[0, 4.05, 1, 1, 5, 3]]},
            {"id": "ring_e", "boxes": [[3, 4.05, 1, 4, 5, 3]]})");
        InteractionGate gate(s);
        const Launch launch = AnchorScene(s).launch_of(on_start(s)).value();
        const Face& lid = underside_at(gate.geometry(), 2.3);
        const Face& ring = underside_at(gate.geometry(), 2.25);
        ASSERT_TRUE(gate.geometry().reachable(launch).ceiling.count(lid.name));
        std::set<std::pair<StartKind, std::optional<std::string>>> starts;
        for (const AirborneStart& start : gate.transfers(launch).starts) starts.insert({start.kind, start.via});
        EXPECT_FALSE(starts.count({StartKind::grind, lid.name}));
        EXPECT_TRUE(starts.count({StartKind::grind, ring.name}));
        EXPECT_TRUE(starts.count({StartKind::ceiling, lid.name}));  // its rectangles are hit like any underside's
    }
}

TEST(TransferTableTests, EveryWayOffTheTableListsIsOneGenerationWrites) {
    // Start with a lower face past each side: each landing has its ways forward and to the side, so generation's
    // walk-offs, over every landing and run, leave by every way off start. Their ways are exactly the table's
    // walk-off variants (the gated tests check the reverse, each generated way in the table).
    const Scene s = scene_of("[0.5, 2, 0.5]", "low_e", R"({"id": "start", "boxes": [[0, 1, 0, 1, 2, 1]]},
        {"id": "low_e", "boxes": [[1.6, 0.5, 0, 2.6, 1.5, 1]]},
        {"id": "low_w", "boxes": [[-1.6, 0.5, 0, -0.6, 1.5, 1]]},
        {"id": "low_n", "boxes": [[0, 0.5, 1.6, 1, 1.5, 2.6]]},
        {"id": "low_s", "boxes": [[0, 0.5, -1.6, 1, 1.5, -0.6]]})");
    std::set<Rows> generated;
    for (const Generated& g : generated_ends(s, on_start(s), 8)) {
        if (g.path.start != "walk_off") continue;
        Rows way;  // the transfer's start block: its way off start
        for (const ConstraintRow& r : g.rows) {
            if (r.name != "walk_off:start") break;
            way.push_back(r);
        }
        EXPECT_FALSE(way.empty());
        generated.insert(way);
    }
    InteractionGate gate(s);
    std::set<Rows> listed;
    for (const AirborneStart& start : gate.transfers(Launch{"start", 2., true}).starts)
        if (start.kind == StartKind::walk_off)
            for (const TransferVariant& v : start.variants) listed.insert(v.rows);
    EXPECT_EQ(4u, listed.size());
    EXPECT_TRUE(generated == listed) << generated.size() << " generated ways, " << listed.size() << " listed";
}

TEST(TransferTableTests, AContradictoryCombinationIsNoEntry) {
    // A start variant and an ending variant whose rows bound a shared state to areas that do not meet are no
    // combination; what pairs with nothing is left out. Generation builds every choice from the ground from the table,
    // so with or without a gate it offers no start the table leaves out (the cancels past slab's corners). A start
    // that ends in the air (a grind) gets its endings from the mid-air generator, which with no gate checks nothing
    // and so still builds the combinations that contradict; gated generation builds none of them (every move it builds
    // is in the table). The flush walk-off's case is AFlushCrossingIsAWalkOffWithItsWays.
    auto no_gate_built = [](const Scene& s, const std::string& start, const std::string& face) {
        std::size_t built = 0;
        for (const Generated& g : generated_ends(s, on_start(s), 0, false))
            if (g.path.start == start && g.path.ending == "land" && g.path.target.face == face) {
                EXPECT_FALSE(rows_bound_regions(g.rows));
                ++built;
            }
        return built;
    };
    auto lands = [](const AirborneStart& start, const std::string& face) {
        return std::any_of(start.endings.begin(), start.endings.end(), [&](const FlightEnding& e) {
            return e.kind == EndingKind::land && e.target.face == face && e.airtime == 2;
        });
    };
    const std::string slab = R"({"id": "slab", "boxes": [[1, 0, -2, 2, 1.5, 2]]},
        {"id": "goal", "boxes": [[4, 1, -1, 5, 2, 1]]})";
    {
        // stepup2: start (top 1) x -2.3..0.7, z -2.3..2.3 in player space, slab (top 1.5) x 0.7..2.3, same z. A cancel
        // past any of slab's corners holds the player past it on its second state, off start: no landing on start.
        SCOPED_TRACE("stepup2");
        const Scene s =
            scene_of("[-0.5, 1, 0.5]", "goal", R"({"id": "start", "boxes": [[-2, 0, -2, 1, 1, 2]]}, )" + slab);
        InteractionGate gate(s);
        for (const AirborneStart& start : gate.transfers(Launch{"start", 1., true}).starts)
            if (start.kind == StartKind::corner_jump_cancel) EXPECT_FALSE(lands(start, "start"));
        EXPECT_EQ(0u, no_gate_built(s, "corner_jump_cancel", "start"));
        expect_generated_in_table(s, on_start(s), 8);
    }
    {
        // Start widened past slab's +z side (to z 3.3): its face also holds x -2.3..1.3, z 2.3..3.3. The cancel lands
        // on start through slab's +z corners only, on the rectangles reaching past them; its -z corners pair with
        // nothing.
        SCOPED_TRACE("widened");
        const Scene s =
            scene_of("[-0.5, 1, 0.5]", "goal", R"({"id": "start", "boxes": [[-2, 0, -2, 1, 1, 3]]}, )" + slab);
        InteractionGate gate(s);
        const Face& slab_face = gate.geometry().face("slab");
        ASSERT_FALSE(convex_corners(slab_face, 1, -1, 1.).empty());  // -z corners exist
        const auto& starts = gate.transfers(Launch{"start", 1., true}).starts;
        const auto cancel = std::find_if(starts.begin(), starts.end(), [](const AirborneStart& start) {
            return start.kind == StartKind::corner_jump_cancel && start.via == "slab";
        });
        ASSERT_NE(starts.end(), cancel);
        ASSERT_TRUE(lands(*cancel, "start"));
        for (const TransferVariant& corner : cancel->variants)  // outside slab's +z edge on the second state
            EXPECT_TRUE(std::any_of(corner.rows.begin(), corner.rows.end(), [](const ConstraintRow& r) {
                return r.mode == ConstraintMode::z && r.cmp == Comparison::greater_equal && r.rhs > 2.3 && r.t1 == 1;
            }));
        for (const FlightEnding& e : cancel->endings)
            if (e.kind == EndingKind::land && e.target.face == "start")
                for (const EndingVariant& variant : e.variants) {
                    const Region r = rows_region(variant.rows);
                    EXPECT_GT(r[3], 2.3);  // reaches past slab's +z edge
                    EXPECT_GT(r[2], .7);   // and past its -x edge
                }
        EXPECT_TRUE(expect_generated_in_table(s, on_start(s), 8).count("corner_jump_cancel/land"));
    }
    {
        // A grind under lid (underside 2.3 in player space, x -0.3..1.3) holds the player under it on its second state,
        // where a landing on seam (x 1.35 on) cannot: the grind lands on start only. Its whole move is built from the
        // table even without a gate, so the combination is never built.
        SCOPED_TRACE("grind");
        const Scene s = scene_of("[0.5, 2, 0.5]", "seam", R"({"id": "start", "boxes": [[0, 1, 0, 1, 2, 1]]},
            {"id": "seam", "boxes": [[1.65, 1, 0, 2.65, 2, 1]]}, {"id": "lid", "boxes": [[0, 4.1, 0, 1, 5, 1]]})");
        InteractionGate gate(s);
        bool grinds = false;
        for (const AirborneStart& start : gate.transfers(Launch{"start", 2., true}).starts)
            if (start.kind == StartKind::grind) {
                grinds = true;
                EXPECT_TRUE(lands(start, "start"));
                EXPECT_FALSE(lands(start, "seam"));
            }
        EXPECT_TRUE(grinds);
        EXPECT_EQ(0u, no_gate_built(s, "grind", "seam"));
        expect_generated_in_table(s, on_start(s), 8);
    }
}

// The L-shaped launch: start (x -0.3..1.3, z -0.3..4.3 in player space, top 2) and arm (x up to 4.3, z 2.7..4.3), one
// face "arm+start" whose extent reaches x 4.3; below it (top 1) east (x 1.7..3.3, z -0.3..1.3, under the notch) and
// back (x -3.3..-1.2), and `extra` blocks.
Scene ell_launch(const std::string& extra = "") {
    return scene_of("[0.5, 2, 0.5]", "east", R"({"id": "start", "boxes": [[0, 1, 0, 1, 2, 4]]},
        {"id": "arm", "boxes": [[1, 1, 3, 4, 2, 4]]}, {"id": "east", "boxes": [[2, 0, 0, 3, 1, 1]]},
        {"id": "back", "boxes": [[-3, 0, 0, -1.5, 1, 4]]})" + extra);
}

// At rest on the scene's start face, by its merged name (an L's "arm+start").
Program on_start_face(const Scene& s) {
    Program root = empty_program(s.initial, kVerticalThreshold);
    root.terminal_support = InteractionGate(s).geometry().start_face(s).name;
    return root;
}

TEST(TransferTableTests, TheWalkOffsGroupsAreTheLeaveSets) {
    // A walk-off's landing groups are its leave classes: each way off the launch face classed by leave_class over the
    // face edges it touches on its launch rectangle's side (the edges the player crosses from that rectangle) against
    // the ending variant's first rectangle, the landing rectangle or a blip family's lower one. On a face of one
    // rectangle every touched edge is on it, so the class is way_class's (which leave_sets orders, pinned by
    // WalkOffFaceTests). This checks the table's wiring: the face, the rectangles and the indices.
    std::vector<std::pair<Scene, Program>> cases;
    for (const Scene& s : {course(), ell_course(), flush_course(), ell_launch()})
        cases.emplace_back(s, on_start_face(s));
    for (const std::string name : {"normal_step", "slab_boost", "blip", "blip_up", "corner_blip", "corner_blip_up",
                                   "corner_jump_cancel", "grind"}) {
        Scene scene;
        test::stepping_program(name, scene, true);
        cases.emplace_back(scene, on_start_face(scene));
    }
    std::size_t compared = 0, backward = 0, convex = 0, concave = 0;
    for (const auto& [s, root] : cases) {
        InteractionGate gate(s);
        const Launch launch = AnchorScene(s).launch_of(root).value();
        SCOPED_TRACE(launch.face);
        const Face& from = gate.geometry().face(launch.face);
        const std::vector<FaceSide> ways = ways_off(from);
        for (const AirborneStart& start : gate.transfers(launch).starts) {
            if (start.kind != StartKind::walk_off) continue;
            std::vector<std::size_t> way_of;  // each listed variant's way
            for (const TransferVariant& v : start.variants)
                for (std::size_t w = 0; w < ways.size(); ++w)
                    if (with_part(way_rows(ways[w], 0, "walk_off:" + from.name), RowPart::variant) == v.rows)
                        way_of.push_back(w);
            ASSERT_EQ(start.variants.size(), way_of.size());
            for (const FlightEnding& e : start.endings)
                for (const EndingVariant& v : e.variants) {
                    Rows first;  // the first rectangle's rows: a blip family's lower landing rows, else all
                    for (const ConstraintRow& r : v.rows)
                        if (e.kind == EndingKind::land || r.name == kLandingRows) first.push_back(r);
                    for (const auto& [list, expected] : {std::pair{&v.forward, LeaveClass::forward},
                                                         {&v.side, LeaveClass::side},
                                                         {&v.backward, LeaveClass::backward}})
                        for (std::size_t i : *list) {
                            const FaceSide& way = ways[way_of[i]];
                            const Region& launch_rectangle = start.variants[i].launch.value();
                            std::vector<SideBound> crossed;
                            for (const Edge* edge : touched_edges(from, way.region))
                                if (borders(*edge, launch_rectangle, way.region))
                                    crossed.push_back({edge->axis == 0 ? Axis::x : Axis::z, edge->sign,
                                                       edge->coordinate});
                            EXPECT_EQ(expected, leave_class(from, crossed, crossed, rows_region(first)));
                            if (from.regions.size() == 1) {
                                EXPECT_EQ(expected, way_class(from, way, rows_region(first)));
                                ++convex;
                            } else {
                                ++concave;
                            }
                            ++compared;
                            backward += expected == LeaveClass::backward;
                        }
                }
        }
    }
    EXPECT_GT(compared, 0u);
    EXPECT_GT(backward, 0u);
    EXPECT_GT(convex, 0u);
    EXPECT_GT(concave, 0u);
}

// A start variant's crossing in words: its first row's side ("+x": the row bounds x from below), or with `all`, every
// row's (a walk-off's way).
std::string crossing_of(const Rows& rows, bool all) {
    std::string out;
    for (const ConstraintRow& r : rows) {
        out += std::string(r.cmp == Comparison::greater_equal ? "+" : "-") + (r.mode == ConstraintMode::x ? "x" : "z");
        if (!all) break;
    }
    return out;
}

TEST(TransferTableTests, LandingGroupsPutBackwardCrossingsLast) {
    // Each start variant's landing group against a landing: forward when the landing lies entirely past the line it
    // crosses, in its direction; backward when it lies entirely past the launch face's far side against that direction
    // (the whole face: on an L, its arm too); else side. A walk-off crosses the edges of its way off the launch face, a
    // grind the underside edge it enters by (moving inward), a corner jump cancel the corner's X edge. Each landing is
    // one generation builds (no gate), so a mis-tuned scene fails loudly.
    auto classes = [](const Scene& s, StartKind kind, const std::string& face) {
        InteractionGate gate(s);
        const Launch launch = AnchorScene(s).launch_of(on_start_face(s)).value();
        std::map<std::string, std::set<std::string>> out;  // crossing -> its groups
        for (const AirborneStart& start : gate.transfers(launch).starts)
            if (start.kind == kind)
                for (const FlightEnding& e : start.endings)
                    if (e.kind == EndingKind::land && e.target.face == face)
                        for (const EndingVariant& v : e.variants)
                            for (const auto& [list, group] : {std::pair{&v.forward, "forward"}, {&v.side, "side"},
                                                              {&v.backward, "backward"}})
                                for (std::size_t i : *list)
                                    out[crossing_of(start.variants[i].rows, kind == StartKind::walk_off)]
                                        .insert(group);
        return out;
    };
    auto generated = [](const Scene& s, const std::string& start, const std::string& face) {
        for (const Generated& g : generated_ends(s, on_start_face(s), 8, false))
            if (g.path.start == start && g.path.ending == "land" && g.path.target.face == face) return true;
        return false;
    };
    using Groups = std::map<std::string, std::set<std::string>>;
    auto expect_groups = [](const Groups& expected, const Groups& got) { EXPECT_EQ(expected, got); };
    {
        // Walk-off from start (x -0.3..1.3, z -0.3..1.3) onto east (x 1.7..3.3, same z): +x forward, the z ways side,
        // -x backward.
        SCOPED_TRACE("walk-off, convex");
        const Scene s = scene_of("[0.5, 2, 0.5]", "east", R"({"id": "start", "boxes": [[0, 1, 0, 1, 2, 1]]},
            {"id": "east", "boxes": [[2, 0, 0, 3, 1, 1]]})");
        EXPECT_TRUE(generated(s, "walk_off", "east"));
        expect_groups({{"+x", {"forward"}}, {"+z", {"side"}}, {"-z", {"side"}}, {"-x", {"backward"}}},
                      classes(s, StartKind::walk_off, "east"));
    }
    {
        // From the L, east lies under the notch: the notch way (past start's +x edge and below arm's -z edge) is
        // forward, and -x is side, not backward: the L reaches x 4.3, past east. The other ways (-z, +z, and +x past
        // arm's end) are side: east lies past none of their lines nor past the L's far side against them.
        SCOPED_TRACE("walk-off, L");
        const Scene s = ell_launch();
        EXPECT_TRUE(generated(s, "walk_off", "east"));
        expect_groups({{"+x-z", {"forward"}}, {"-x", {"side"}}, {"-z", {"side"}}, {"+z", {"side"}}, {"+x", {"side"}}},
                      classes(s, StartKind::walk_off, "east"));
    }
    const std::string lid = R"(, {"id": "lid", "boxes": [[0, 4.1, 0, 1, 5, 1]]})";
    {
        // A grind under lid (x -0.3..1.3, z -0.3..1.3) from start onto east (x 1.7..3.3, z -1.3..2.3, top 1.5): the
        // entry from +x moves -x, away from east (behind start's +x side): backward; from -x forward; from z, side.
        SCOPED_TRACE("grind, convex");
        const Scene s = scene_of("[0.5, 2, 0.5]", "east", R"({"id": "start", "boxes": [[0, 1, 0, 1, 2, 1]]},
            {"id": "east", "boxes": [[2, 0, -1, 3, 1.5, 2]]})" + lid);
        EXPECT_TRUE(generated(s, "grind", "east"));
        expect_groups({{"+x", {"backward"}}, {"-x", {"forward"}}, {"+z", {"side"}}, {"-z", {"side"}}},
                      classes(s, StartKind::grind, "east"));
    }
    {
        // The same from the L: east is not past its far side (x 4.3), so the entry from +x is side; the others as from
        // start alone (the L reaches z 4.3, so neither z entry is backward either).
        SCOPED_TRACE("grind, L");
        const Scene s = scene_of("[0.5, 2, 0.5]", "east", R"({"id": "start", "boxes": [[0, 1, 0, 1, 2, 4]]},
            {"id": "arm", "boxes": [[1, 1, 3, 4, 2, 4]]}, {"id": "east", "boxes": [[2, 0, -1, 3, 1.5, 2]]})" + lid);
        EXPECT_TRUE(generated(s, "grind", "east"));
        expect_groups({{"+x", {"side"}}, {"-x", {"forward"}}, {"+z", {"side"}}, {"-z", {"side"}}},
                      classes(s, StartKind::grind, "east"));
    }
    const std::string corner_blocks = R"({"id": "slab", "boxes": [[1, 0, -2, 2, 1.5, 2]]},
        {"id": "back", "boxes": [[-5, -1, -2, -3, 0.5, 2]]}, {"id": "far", "boxes": [[2.5, -1, -2, 5, 0.5, 2]]})";
    {
        // A corner jump cancel from start (x -2.3..0.7, top 1) past slab (x 0.7..2.3, top 1.5): a corner on slab's -x
        // edge moves +x ("-x": outside that edge first), one on its +x edge moves -x. Onto back (x up to -2.7, past
        // start's far side) the +x movers are backward, the -x movers forward; onto far (x 2.3 on) the reverse.
        SCOPED_TRACE("corner, convex");
        const Scene s = scene_of("[-0.5, 1, 0.5]", "back",
                                 R"({"id": "start", "boxes": [[-2, 0, -2, 1, 1, 2]]}, )" + corner_blocks);
        EXPECT_TRUE(generated(s, "corner_jump_cancel", "back"));
        EXPECT_TRUE(generated(s, "corner_jump_cancel", "far"));
        expect_groups({{"-x", {"backward"}}, {"+x", {"forward"}}}, classes(s, StartKind::corner_jump_cancel, "back"));
        expect_groups({{"-x", {"forward"}}, {"+x", {"backward"}}}, classes(s, StartKind::corner_jump_cancel, "far"));
    }
    {
        // An arm on start's +z side reaching x -5.3 makes start an L past back: back is no longer behind it for the +x
        // movers (side); the -x movers still cross toward it (forward).
        SCOPED_TRACE("corner, L");
        const Scene s = scene_of("[-0.5, 1, 0.5]", "back",
                                 R"({"id": "start", "boxes": [[-2, 0, -2, 1, 1, 2]]},
            {"id": "arm", "boxes": [[-5, 0, 2, 1, 1, 3]]}, )" + corner_blocks);
        EXPECT_TRUE(generated(s, "corner_jump_cancel", "back"));
        expect_groups({{"-x", {"side"}}, {"+x", {"forward"}}}, classes(s, StartKind::corner_jump_cancel, "back"));
    }
    {
        // A jump and a ceiling hit cross nothing: every variant side.
        SCOPED_TRACE("no crossing");
        const Scene s = scene_of("[0.5, 2, 0.5]", "east", R"({"id": "start", "boxes": [[0, 1, 0, 1, 2, 1]]},
            {"id": "east", "boxes": [[2, 0, 0, 3, 1, 1]]}, {"id": "lid", "boxes": [[0, 4.5, 0, 1, 5, 1]]})");
        InteractionGate gate(s);
        std::set<StartKind> seen;
        for (const AirborneStart& start : gate.transfers(Launch{"start", 2., true}).starts)
            if (start.kind == StartKind::jump || start.kind == StartKind::ceiling)
                for (const FlightEnding& e : start.endings)
                    for (const EndingVariant& v : e.variants) {
                        seen.insert(start.kind);
                        EXPECT_TRUE(v.forward.empty() && v.backward.empty());
                    }
        EXPECT_EQ((std::set<StartKind>{StartKind::jump, StartKind::ceiling}), seen);
    }
}

TEST(TransferTableTests, EachPathsVariantsAreTheGeneratorsWithNoGate) {
    // With no gate generation checks no reach, so it builds every variant of every move it lists: on every path both
    // list, its moves' rows are exactly the table's combinations. A walk-off, grind or corner jump cancel takes only
    // its landing groups' first group of start variants (the drop rule), so its path's moves are each one of the
    // table's combinations and are compared on their ending variants; the gated tests compare the start variants. From
    // the supported launches of the scenes above, the stepping fixtures, and the pretend faces gated generation ends
    // on (entries and corners there are at the pretend feet, not the face's plane).
    struct Case {
        Scene scene;
        Program root;
        bool pretend;
    };
    std::vector<Case> cases;
    for (Scene s : {course(), blip_course(1.7, 2, ""), blip_course(1.9, 2, ""), blip_course(1.7, 2, kLowLid),
                    blip_course(1.9, 2, kLowLid), cancel_course(0.7, 2), cancel_course(0.85, 2), ell_course(),
                    flush_course()})
        cases.push_back({s, on_start(s), false});
    for (const std::string name : {"normal_step", "slab_boost", "blip", "blip_up", "corner_blip", "corner_blip_up",
                                   "corner_jump_cancel", "grind"}) {
        Scene scene;
        test::stepping_program(name, scene, true);  // reads the fixture's scene
        Program root = empty_program(scene.initial, kVerticalThreshold);
        root.terminal_support = InteractionGate(scene).geometry().start_face(scene).name;
        cases.push_back({scene, root, false});
    }
    for (const Scene& s : {blip_course(1.7, 2, ""), blip_course(1.7, 2, kLowLid), cancel_course(0.7, 2)}) {
        std::set<Launch> seen;
        for (const Generated& g : generated_ends(s, on_start(s), 8))
            if (!g.path.target.supported && seen.insert(g.path.target).second) cases.push_back({s, g.end, true});
    }
    std::set<std::string> compared, from_pretend;
    std::size_t contradicting = 0;  // generated paths the table leaves out because their rows contradict
    for (const Case& c : cases) {
        InteractionGate gate(c.scene);
        const std::optional<Launch> launch = AnchorScene(c.scene).launch_of(c.root);
        SCOPED_TRACE(launch ? launch->face + " at " + std::to_string(launch->feet) : "no launch");
        const TransferTable& table = gate.transfers(launch);
        const std::map<Path, std::set<Rows>> whole = table_rows(table), endings = table_rows(table, true);
        std::map<Path, std::set<Rows>> generated;
        std::map<Path, std::int64_t> airtime;  // the generator's fastest on each path
        // The table's start of a path whose start variants the drop rule picks (a walk-off's ways, a grind's entries,
        // a corner jump cancel's corners), if listed.
        auto grouped = [&](const Path& path) -> const AirborneStart* {
            if (path.start != "walk_off" && path.start != "grind" && path.start != "corner_jump_cancel") return nullptr;
            for (const AirborneStart& start : table.starts)
                if (start_name(start.kind) == path.start && start.via == path.via) return &start;
            return nullptr;
        };
        for (const Generated& g : generated_ends(c.scene, c.root, 0, false)) {
            // Its rows are a table start variant's, then its ending's: one of the table's combinations, compared on its
            // ending's rows below (the drop rule takes only the first landing group with a variant).
            Rows rows = g.rows;
            if (const AirborneStart* start = grouped(g.path)) {
                const auto listed = whole.find(g.path);
                EXPECT_TRUE(listed != whole.end() && listed->second.count(g.rows)) << trace_of(g.path);
                for (const TransferVariant& way : start->variants)
                    if (!way.rows.empty() && way.rows.size() <= rows.size() &&
                        std::equal(way.rows.begin(), way.rows.end(), rows.begin())) {
                        rows.erase(rows.begin(), rows.begin() + static_cast<std::ptrdiff_t>(way.rows.size()));
                        break;
                    }
            }
            generated[g.path].insert(rows);
            const auto [it, inserted] = airtime.emplace(g.path, g.airtime);
            if (!inserted) it->second = std::min(it->second, g.airtime);
        }
        const Face& from = gate.geometry().face(launch.value().face);
        for (const auto& [path, rows] : generated) {
            SCOPED_TRACE(trace_of(path));
            const auto listed = whole.find(path);
            if (listed == whole.end()) {
                // Left out: every generated combination contradicts (a walk-off's with each way off a supported
                // launch), or the table's formula leaves its landing out: not in the face table's set, or past its
                // reach at the airtime. Checked for a land ending of a start the table lists.
                const bool holding = std::any_of(rows.begin(), rows.end(), [&](const Rows& r) {
                    if (path.start != "walk_off" || !launch->supported) return rows_bound_regions(r);
                    const std::vector<FaceSide> ways = ways_off(from);
                    return std::any_of(ways.begin(), ways.end(), [&](const FaceSide& w) {
                        return rows_bound_regions(joined(way_rows(w, 0, "walk_off:" + from.name), r));
                    });
                });
                if (!holding) {
                    ++contradicting;
                    continue;
                }
                const bool start_listed = std::any_of(table.starts.begin(), table.starts.end(), [&](const auto& s) {
                    return start_name(s.kind) == path.start && s.via == path.via;
                });
                if (path.ending != "land" || !start_listed) continue;
                const FaceTable& kinds = gate.geometry().reachable(*launch);
                const bool walk_off = path.start == "walk_off";
                EXPECT_FALSE((walk_off ? kinds.walk_off : kinds.landing).count(path.target.face) &&
                             within_reach(from, gate.geometry().face(path.target.face),
                                          walk_off ? Takeoff::walk_off : Takeoff::jump, airtime.at(path)))
                    << "a landing the formula lists, with rows that hold, is not in the table";
                continue;
            }
            const AirborneStart* start = grouped(path);
            const std::set<Rows>& expected = start ? endings.at(path) : listed->second;
            // With no gate generation also builds combinations whose rows contradict, which the table leaves out; a
            // grouped start's generated rows are its ending's alone, which hold when one of the table's start variants
            // holds with them.
            std::set<Rows> holding;
            for (const Rows& r : rows) {
                bool holds = rows_bound_regions(r);
                if (start)
                    holds = std::any_of(start->variants.begin(), start->variants.end(), [&](const TransferVariant& v) {
                        return rows_bound_regions(joined(v.rows, r));
                    });
                if (holds) holding.insert(r);
            }
            std::size_t missing = 0, extra = 0;  // table combinations not generated, generated moves not listed
            for (const Rows& r : expected) missing += !holding.count(r);
            for (const Rows& r : holding) extra += !expected.count(r);
            EXPECT_EQ(0u, missing);
            EXPECT_EQ(0u, extra);
            for (std::set<std::string>* into : {&compared, &from_pretend}) {
                if (into == &from_pretend && !c.pretend) continue;
                into->insert(path.start);
                if (!path.ending.empty()) into->insert(path.ending);
            }
        }
    }
    for (const char* kind : {"jump", "ceiling", "grind", "corner_jump_cancel", "walk_off", "step", "slab_boost", "land",
                             "blip", "blip_up", "corner_blip", "corner_blip_up"})
        EXPECT_TRUE(compared.count(kind)) << kind;
    // Every move, a grind's and corner jump cancel's whole moves included, is built from the table, which lists no
    // combination whose rows contradict: none is generated (course()'s corner jump cancel back onto start among them).
    EXPECT_EQ(0u, contradicting);
    EXPECT_TRUE(from_pretend.count("walk_off"));
    EXPECT_TRUE(from_pretend.count("step") || from_pretend.count("slab_boost") ||
                from_pretend.count("corner_jump_cancel"));
}

TEST(TransferTableTests, EveryMovesJudgementsAreItsHelpersCombined) {
    // Every move generated from a grounded start at sampled decision points and headings, against the helpers alone.
    // Kind 1 (by the landing): a start variant from the backward group is built only when no forward or side variant
    // of its ending variant reaches (the reach: rows_reachable, after_rectangle for a grind, the corner crossing for a
    // cancel). Kind 2 (by the arrival): each judged crossing (a grind's entry or cancel's corner, then a blip family's
    // entry or corner; never a walk-off way) gets side_role against its own face's edges; move_role combines them; a
    // backward move holds a backward verdict, and a tagged move's tag lists exactly those crossings, forward when every
    // one is. Counts each cell, so a scene that stops reaching one fails.
    std::map<std::string, int> cells;
    const std::string corner_blocks = R"({"id": "slab", "boxes": [[1, 0, -2, 2, 1.5, 2]]},
        {"id": "back", "boxes": [[-5, -1, -2, -3, 0.5, 2]]}, {"id": "far", "boxes": [[2.5, -1, -2, 5, 0.5, 2]]})";
    std::vector<Scene> scenes{
        scene_of("[1.5, 2, 0.5]", "east", R"({"id": "start", "boxes": [[0, 1, 0, 2, 2, 1]]},
            {"id": "east", "boxes": [[3, 0, -1, 4, 1.5, 2]]}, {"id": "lid", "boxes": [[0, 4.1, 0, 1, 5, 1]]})"),
        scene_of("[-0.5, 1, 0.5]", "back", R"({"id": "start", "boxes": [[-2, 0, -2, 1, 1, 2]]}, )" + corner_blocks),
        cancel_course(0.7, 2), cancel_course(0.85, 2), blip_course(1.7, 2, kLowLid),
        // A grind built backward: the player starts at x 1.25 on start (x -0.3..1.3, z -0.3..1.3, top 2), just past
        // lid's +x edge (lid: x -5.3..1.2, z -5.3..6.3, underside 4.1), so its only reachable entry is over that
        // edge, moving -x. east (x 1.4..3.3, top -2) lies past start's +x side: that entry is backward onto east; the
        // others (forward onto it) start outside lid's far edges, off start.
        scene_of("[1.25, 2, 0.5]", "east", R"({"id": "start", "boxes": [[0, 1, 0, 1, 2, 1]]},
            {"id": "lid", "boxes": [[-5, 4.1, -5, 0.9, 5, 6]]}, {"id": "east", "boxes": [[1.7, -3, -1, 3, -2, 2]]})"),
        // A corner jump cancel built backward: the player starts at (0.65, 2.25) on start (x 0.2..1.3, z
        // -2.3..2.3, top 1), in front of slab's -x face (slab: x 0.7..6.3, same z, top 1.5) by its +z edge. The
        // cancel past that corner moves +x, away from back (x up to 0.15, top -2, past start's -x side): backward.
        // The forward ones, past slab's +x corners at x 6.3, are out of reach.
        scene_of("[0.65, 1, 2.25]", "back", R"({"id": "start", "boxes": [[0.5, 0, -2, 1, 1, 2]]},
            {"id": "slab", "boxes": [[1, 0, -2, 6, 1.5, 2]]}, {"id": "back", "boxes": [[-3, -3, -2, -0.15, -2, 2]]})")};
    for (const std::string name : {"corner_jump_cancel", "grind"})
        scenes.push_back(prepare_scene(test::key(test::stepping_fixture(name), "request")));
    const std::vector<std::array<double, 2>> headings{{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}};
    for (std::size_t n = 0; n < scenes.size(); ++n) {
        SCOPED_TRACE(n);
        const Scene& s = scenes[n];
        InteractionGate gate(s);
        const SceneGeometry& geometry = gate.geometry();
        const Program root = on_start_face(s);
        const Region bounds = bounding_region(geometry.face(*root.terminal_support).regions);
        for (const double fx : {0., .5, 1.})
            for (const double fz : {0., .5, 1.})
                for (const auto& heading : headings) {
                    const std::array<double, 2> point{bounds[0] + fx * (bounds[2] - bounds[0]),
                                                      bounds[1] + fz * (bounds[3] - bounds[1])};
                    GenerationContext c = test::context(root, gate);
                    c.decision_point = std::vector<double>{point[0], point[1]};
                    c.forward = Forward{point, leg_class(heading[0], heading[1]).allowed};
                    const TransferTable& table = gate.transfers(c.launch);
                    for (const MovementType type :
                         {MovementType::normal, MovementType::stepping, MovementType::ceiling})
                        for (const MovementChoice& choice : generate_choices(type, c))
                            for (const AirborneStart& start : table.starts)
                                for (const FlightEnding& ending : start.endings)
                                    for (const EndingVariant& v : ending.variants)
                                        for (std::size_t i = 0; i < start.variants.size(); ++i) {
                                            const TransferVariant& from = start.variants[i];
                                            if (joined(from.rows, v.rows) != choice.profile.position_constraints)
                                                continue;
                                            const bool grouped =
                                                start.kind == StartKind::grind ||
                                                start.kind == StartKind::corner_jump_cancel ||
                                                start.kind == StartKind::slab_boost ||
                                                (start.kind == StartKind::walk_off && c.launch->supported);
                                            // Kind 1.
                                            auto open = [&](std::size_t j) {
                                                const TransferVariant& w = start.variants[j];
                                                const bool jumping = start.kind != StartKind::walk_off;
                                                const GateLabel l{"test", "kind1"};
                                                if (!rows_reachable(c, w.rows, jumping, l)) return false;
                                                if (start.kind == StartKind::grind ||
                                                    start.kind == StartKind::slab_boost)  // the start's case is first
                                                    return after_rectangle(c, choice.profile.case_events.front(),
                                                                           w.judged.value(), true)
                                                        .has_value();
                                                if (start.kind == StartKind::corner_jump_cancel)
                                                    return corner_crossing_reachable(c, w.rows, 0, true, l);
                                                return true;
                                            };
                                            if (grouped) {
                                                const bool backward =
                                                    std::count(v.backward.begin(), v.backward.end(), i) > 0;
                                                ++cells["kind1 " + start_name(start.kind) +
                                                        (backward ? " backward" : " forward or side")];
                                                if (backward) {
                                                    if (!v.forward.empty() || !v.side.empty())
                                                        ++cells["kind1 " + start_name(start.kind) +
                                                                " backward past listed ones"];
                                                    for (const auto* g : {&v.forward, &v.side})
                                                        for (std::size_t j : *g)
                                                            EXPECT_FALSE(open(j)) << "backward built with " << j;
                                                }
                                            }
                                            // Kind 2: the judged crossings, in the move's order.
                                            std::vector<std::pair<ConstraintRow, const Face*>> crossings;
                                            if (start.kind == StartKind::grind ||
                                                start.kind == StartKind::corner_jump_cancel ||
                                                start.kind == StartKind::slab_boost)
                                                crossings.push_back({from.rows.at(from.crossing_begin),
                                                                     &geometry.face(*start.via)});
                                            if (ending.kind != EndingKind::land)
                                                crossings.push_back({v.rows.at(v.crossing_begin),
                                                                     &geometry.face(*ending.higher)});
                                            if (crossings.empty()) continue;
                                            std::vector<SideRole> roles;
                                            for (const auto& [row, face] : crossings) {
                                                std::vector<ConstraintRow> edges;
                                                for (const Edge& e : face->edges)
                                                    if (e.axis != 1) edges.push_back(outside_row(e, 0));
                                                roles.push_back(
                                                    side_role(row, edges, *c.decision_point, &c.forward->allowed));
                                            }
                                            const MoveRole role = move_role(roles);
                                            ++cells["kind2 crossings " + std::to_string(crossings.size()) + " " +
                                                    std::to_string(static_cast<int>(role.role))];
                                            if (role.role == SideRole::behind || role.role == SideRole::against_guide) {
                                                EXPECT_TRUE(choice.backward_verdict);
                                                EXPECT_FALSE(choice.side_variant);
                                                continue;
                                            }
                                            if (!choice.side_variant) continue;
                                            ++cells["kind2 tagged " + std::to_string(crossings.size())];
                                            const SideVariant& tag = *choice.side_variant;
                                            ASSERT_EQ(crossings.size(), tag.crossings.size());
                                            for (std::size_t k = 0; k < crossings.size(); ++k) {
                                                EXPECT_TRUE(crossings[k].first == tag.crossings[k].row);
                                                EXPECT_EQ(crossings[k].second->name, tag.crossings[k].face);
                                            }
                                            EXPECT_EQ(role.role == SideRole::forward, tag.forward);
                                        }
                }
    }
    for (const char* cell : {"kind1 grind forward or side", "kind1 corner_jump_cancel forward or side",
                             "kind1 grind backward past listed ones",
                             "kind1 corner_jump_cancel backward past listed ones", "kind2 tagged 1"})
        EXPECT_GT(cells[cell], 0) << cell;
    int two = 0;  // two judged crossings (a cancel then a blip family), any role
    for (const auto& [cell, count] : cells)
        if (cell.rfind("kind2 crossings 2", 0) == 0) two += count;
    EXPECT_GT(two, 0);
}

}  // namespace
}  // namespace pkc
