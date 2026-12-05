// Facts about frames read off saved solves, for the learned-search prototype.
//
// frame_facts tight REPORT OUT: one JSON line per feasible record with a witness: its problem rebuilt from the
// witness as the independent replay rebuilds it, whether replaying the witness facings on it reproduces the witness
// positions exactly, its guide points before solving and the tight ones (pkc/frame/guide_points.hpp).
//
// frame_facts moves and natural: the moves offered at each decision state along each arrival, with what the search did
// with them (moves) or their natural jumps (natural); see each below.
//
// frame_facts loop: the route's decision states solved one jump at a time (see loop below).
//
// frame_facts sequence: one named move sequence built and solved once (see sequence below).
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <fstream>
#include <functional>
#include <iostream>
#include <string>
#include <tuple>

#include "pkc/canonical.hpp"
#include "pkc/frame/guide_points.hpp"
#include "pkc/frame/moves.hpp"
#include "pkc/frame/natural_jump.hpp"
#include "pkc/frame/sweep.hpp"
#include "pkc/io/store.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/movement/settings.hpp"
#include "pkc/program.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/application.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/validation/numerical.hpp"
#include "envelopes_internal.hpp"
#include "schema.hpp"
#include "search/anchors/policy_internal.hpp"
#include "search/application_internal.hpp"
#include "value_ops.hpp"

using namespace pkc;

namespace {

// The facts of one witness: whether its rebuilt problem reproduces it, its guide points and ground contacts.
Object witness_facts(const Value& scene, const Object& witness) {
    Object out;
    const Value rebuilt_value = witness_problem(scene, object(witness));
    const Object& rebuilt = fields(rebuilt_value);
    if (is_null(at(rebuilt, "problem"))) {
        out.emplace_back("reproduced", boolean(false));
        out.emplace_back("reason", text("vertical_replay"));
        return out;
    }
    const Value& problem = at(rebuilt, "problem");
    const Object& candidate = fields(at(witness, "candidate"));
    // A relaxed witness replays its own acceleration vectors, as the independent replay does.
    const Value& model = get_or_null(candidate, "model");
    const bool relaxed = !is_null(model) && as_text(model) == "relaxed_disk";
    const Value replay = relaxed ? validate_controls(problem, at(candidate, "controls")) : validate(problem, at(candidate, "yaw"));
    const Value& positions = at(fields(replay), "positions");
    out.emplace_back("relaxed", boolean(relaxed));
    out.emplace_back("reproduced", boolean(json_equal(positions, at(candidate, "positions"))));
    out.emplace_back("guidePoints", frame::guide_points(scene, at(rebuilt, "route"), at(rebuilt, "plan"), problem));
    out.emplace_back("tightPoints",
                     frame::tight_guide_points(scene, at(rebuilt, "route"), at(rebuilt, "plan"), problem, replay,
                                                at(candidate, "y")));
    out.emplace_back("ground", frame::ground_contacts(scene, at(rebuilt, "route"), at(rebuilt, "plan")));
    out.emplace_back("positions", positions);
    Array blocks;
    for (const Value& b : items(at(fields(at(rebuilt, "route")), "blocks"))) blocks.push_back(at(fields(b), "id"));
    out.emplace_back("blocks", array(std::move(blocks)));
    return out;
}

Value tight_record(const Value& scene, const Value& frame, const Object& record) {
    Object out{{"frame", frame}, {"record", at(record, "id")}, {"arrival", at(record, "arrival")},
               {"ticks", at(record, "ticks")}, {"node", at(fields(at(record, "program")), "decisionNode")}};
    for (auto& field : witness_facts(scene, fields(at(record, "witness")))) out.push_back(std::move(field));
    return object(std::move(out));
}

int tight(const std::string& report_path, const std::string& out_path) {
    const Value report = read_report(report_path);
    const Object& result = fields(at(fields(report), "result"));
    const Value scene = prepare_scene(at(result, "effectiveRequest"));
    std::ofstream out(out_path);
    int written = 0, failed = 0;
    for (const Value& frame_value : items(at(fields(at(fields(at(result, "searchState")), "dfs")), "frames"))) {
        const Object& frame = fields(frame_value);
        for (const Value& record_value : items(at(frame, "records"))) {
            const Object& record = fields(record_value);
            if (as_text(at(record, "status")) != "feasible" || is_null(get_or_null(record, "witness"))) continue;
            try {
                out << dumps(tight_record(scene, at(frame, "id"), record), false, true) << '\n';
                ++written;
            } catch (const std::exception& error) {
                std::cerr << dumps(at(record, "id"), false, true) << ": " << error.what() << '\n';
                ++failed;
            }
        }
    }
    std::cerr << written << " records, " << failed << " failed\n";
    return failed == 0 ? 0 : 1;
}

// The moves a program schedules up to `ticks`, as far as the generators decide them: its jump inputs, which ticks it
// is grounded, its case events and its contact events (axis, direction, role and surface). Variants of one move that
// agree on this (a step entering a face from its x- or its z+ side, a blip avoiding a wall on one side or the other)
// differ in their rows, which row_text compares.
std::string row_text(const PositionConstraint& row) {
    return row.mode + row.cmp + float_text(row.rhs.value) + "@" + std::to_string(row.t1) + ":" +
           (row.t2 ? std::to_string(*row.t2) : "");
}

std::string move_signature(const Program& program, std::int64_t ticks) {
    const Program cut = ticks == program.profile.duration ? program : truncate_program(program, ticks);
    std::string out;
    for (bool j : cut.profile.jump) out += j ? 'J' : '-';
    out += '|';
    for (bool g : cut.profile.grounded) out += g ? 'G' : '-';
    for (const CaseEvent& e : cut.profile.case_events) out += "|case:" + e.movement_case + "@" + std::to_string(e.input);
    for (const ContactEvent& e : cut.profile.contact_events) {
        const std::string surface = e.surface && e.surface->value ? *e.surface->value : "";
        out += "|contact:" + e.axis + std::to_string(e.direction) + ":" + e.role.value_or("") + ":" + surface;
    }
    return out;
}

// frame_facts moves REPORT OUT [RECORDS]: the per-move dataset. For every feasible anchor arrival (record) of the run,
// walks its program from the frame's start: at each decision state the generators build every move from there (all
// of them, unscreened), and the move whose program agrees with the arrival's (move_signature) and whose rows are all
// among the arrival's is the one taken. One JSON line per (frame, state): the state's tick, every move offered
// (described, with its generator; the reason the search's screen rules it out, or null; whether a program the search
// solved feasibly in the frame, a node or an arrival, contains it; the reason of the search's saved exclusion with
// the same physics key, or null; with RECORDS, what the search records say happened to it) and, per move taken, the
// records that took it. States shared by several records are written once.
// What the search records say happened to the candidates of a run (docs/design/SEARCH_RECORDS.md), by frame and the
// move key the dataset matches moves by.
struct RecordedFates {
    struct Candidate {
        std::int64_t parent_ticks = 0;
        std::string fate;    // the final fate: the last event's
        Value proof;         // the generation-time proof, null when none
        Value solve;         // the node solve's verdict (`query`) or the arrival's (`scored`), null when never solved
        bool expanded = false;
    };
    std::map<std::string, Candidate> candidates;                                       // by candidate id
    std::map<std::pair<std::int64_t, std::string>, std::vector<std::string>> by_move;  // (frame, move key) -> ids

    explicit RecordedFates(const std::string& path) {
        std::ifstream in(path);
        for (std::string line; std::getline(in, line);) {
            const Object event = fields(loads(line));
            const std::string kind = as_text(at(event, "event"));
            const Value& id_value = get_or_null(event, "candidate");
            if (kind == "header" || kind == "resume" || is_null(id_value)) continue;
            const std::string id = as_text(id_value);
            Candidate& c = candidates[id];
            if (kind == "candidate") {
                c.parent_ticks = as_int(at(event, "parentTicks"));
                c.proof = get_or_null(event, "proof");
                for (const char* key : {"moveKey", "fullMoveKey"})
                    if (const Value* move = get(event, key); move && !is_null(*move))
                        by_move[{as_int(at(event, "frame")), as_text(*move)}].push_back(id);
            }
            if (const Value* fate = get(event, "fate"); fate && !is_null(*fate)) c.fate = as_text(*fate);
            // A node solve's verdict, or an arrival's anchor solve (`scored`).
            if (c.fate == "node_solved") c.solve = get_or_null(event, "query");
            if (c.fate == "scored" && is_null(c.solve)) c.solve = object({{"status", get_or_null(event, "status")}});
            if (c.fate == "expanded") c.expanded = true;
        }
    }

    // A move's record: the candidate of its frame with its move key composed onto a program of its parent's
    // duration, with the class its events give the move: `solved_feasible`, `solved_infeasible` or `solved_unknown`
    // (a node solve or an arrival's anchor solve), `physics_impossible` (invalid, or screened by reachability or a
    // relaxed solve), or `policy` (never solved: the search's own pruning, holds, reserves, limits, or run-tick bases
    // and moves whose own solve was never needed). Null when the search never checked it.
    Value record(std::int64_t frame, std::int64_t parent_ticks, const std::string& move) const {
        const auto found = by_move.find({frame, move});
        if (found == by_move.end()) return kNull;
        for (const std::string& id : found->second) {
            const Candidate& c = candidates.at(id);
            if (c.parent_ticks != parent_ticks) continue;
            const std::string reason = is_null(c.proof) ? "" : as_text(get_or_null(fields(c.proof), "reason"));
            std::string kind = "policy";
            if (!is_null(c.solve)) {
                const std::string status = as_text(get_or_null(fields(c.solve), "status"));
                kind = status == "feasible" ? "solved_feasible" : status == "infeasible" ? "solved_infeasible"
                                                                                        : "solved_unknown";
            } else if (c.fate == "invalid" || (c.fate == "screened" && (reason == "required_interaction_unreachable" ||
                                                                         reason == "disk_control_relaxation_infeasible"))) {
                kind = "physics_impossible";
            }
            return object({{"candidate", text(id)}, {"fate", text(c.fate)}, {"class", text(kind)},
                           {"reason", reason.empty() ? kNull : text(reason)}, {"solve", c.solve},
                           {"expanded", boolean(c.expanded)}});
        }
        return kNull;
    }
};

// A move the generators build from a decision state, with its program.
struct Offered {
    MovementChoice choice;
    std::string generator;
    Program child;
};

// Every move the core's generators build from `program` (all of them, unscreened), in generator order.
std::vector<Offered> offered_moves(const GenerationContext& base, const Program& program) {
    GenerationContext context = base;
    context.program = std::make_shared<const Program>(program);
    context.state = boundary_state(program);
    context.max_inputs = base.max_inputs - program.profile.duration;
    std::vector<Offered> out;
    for (const char* kind : {"normal", "stepping", "ceiling"})
        for (const MovementChoice& choice : generate_choices(kind, context))
            if (std::optional<Program> child = append_choice(program, choice)) out.push_back({choice, kind, std::move(*child)});
    return out;
}

// Whether `child`, a move from `parent`, is the one `arrival` took: the same moves so far, and every row the move adds
// is one of the arrival's (`arrival_rows`, row_text).
bool takes(const Program& parent, const Program& child, const Program& arrival, const std::set<std::string>& arrival_rows) {
    bool same = child.profile.duration <= arrival.profile.duration &&
                move_signature(child, child.profile.duration) == move_signature(arrival, child.profile.duration);
    for (std::size_t r = parent.profile.position_constraints.size(); same && r < child.profile.position_constraints.size(); ++r)
        same = arrival_rows.count(row_text(child.profile.position_constraints[r])) > 0;
    return same;
}

// The program a frame starts from: its parent candidate's recorded program, `initial` for the first frame; null when
// the parent's program was not recorded.
const Program* frame_start(const Object& frame, const std::map<std::string, Program>& programs, const Program& initial) {
    const Value& parent = get_or_null(frame, "parent");
    const Value candidate = is_null(parent) ? kNull : get_or_null(fields(parent), "candidate");
    if (is_null(candidate)) return &initial;
    const auto found = programs.find(as_text(candidate));
    return found == programs.end() ? nullptr : &found->second;
}

std::set<std::string> rows_of(const Program& program) {
    std::set<std::string> out;
    for (const PositionConstraint& row : program.profile.position_constraints) out.insert(row_text(row));
    return out;
}

// A saved search read from its report: its scene, the generation context at its initial state, its gate, its DFS
// frames and records by id, and each record's recorded program. Holds references into `report`, so it never moves.
struct SavedSearch {
    const Value report;
    const Value scene;
    GenerationContext base;
    InteractionGate gate;
    const Array& frames;
    const Program initial;
    std::map<std::string, Program> programs;
    std::map<std::int64_t, const Object*> frame_by_id;
    std::map<std::string, std::pair<const Object*, const Object*>> record_by_id;  // id -> (frame, record)

    explicit SavedSearch(const std::string& report_path)
        : report(read_report(report_path)),
          scene(prepare_scene(at(result(), "effectiveRequest"))),
          gate(scene),
          frames(items(at(fields(at(fields(at(result(), "searchState")), "dfs")), "frames"))),
          initial(program_from_value(empty_program(at(fields(scene), "initial"), 0.))) {
        base.scene = std::make_shared<const GenerationScene>(scene);
        base.threshold = Num{0., false};
        base.max_inputs = as_int(at(fields(movement_settings(scene)), "maxInputs"));
        for (const Value& frame : frames) {
            frame_by_id.emplace(as_int(at(fields(frame), "id")), &fields(frame));
            for (const Value& record : items(at(fields(frame), "records"))) {
                const std::string& id = as_text(at(fields(record), "id"));
                record_by_id.emplace(id, std::make_pair(&fields(frame), &fields(record)));
                if (const Value* program = get(fields(record), "program"); program && !is_null(*program))
                    programs.emplace(id, program_from_value(*program));
            }
        }
    }
    SavedSearch(const SavedSearch&) = delete;
    SavedSearch& operator=(const SavedSearch&) = delete;

    const Object& result() const { return fields(at(fields(report), "result")); }

    // A frame's anchor guide point [x, z], null when it has none.
    static Value anchor_point(const Object& frame) {
        const Value& guide = get_or_null(frame, "guide");
        if (is_null(guide) || is_null(get_or_null(fields(guide), "target"))) return kNull;
        const Array& anchor = items(at(fields(guide), "target"));
        return array({anchor[0], anchor[2]});
    }

    // A record's contact guide points: those of its witness's block sequence, past the last one `beyond`; null when
    // the witness's vertical schedule does not rebuild.
    Value contact_guides_of(const Object& record, const Value& beyond) const {
        const Value rebuilt_value = witness_problem(scene, at(record, "witness"));
        const Object& rebuilt = fields(rebuilt_value);
        return is_null(at(rebuilt, "problem")) ? kNull
                                               : frame::contact_guides(scene, at(rebuilt, "route"), at(rebuilt, "plan"), beyond);
    }

    // The route chain of each final record: its records from the first frame's to the final, following each frame's
    // parent {frame, candidate}.
    std::vector<std::vector<std::string>> chains(const std::vector<std::string>& finals) const {
        std::vector<std::vector<std::string>> out;
        for (const std::string& final_id : finals) {
            std::vector<std::string> chain;
            const Object* frame = record_by_id.at(final_id).first;
            for (std::string id = final_id;;) {
                chain.push_back(id);
                const Value& parent = get_or_null(*frame, "parent");
                if (is_null(parent)) break;
                id = as_text(at(fields(parent), "candidate"));
                frame = frame_by_id.at(as_int(at(fields(parent), "frame")));
            }
            std::reverse(chain.begin(), chain.end());
            out.push_back(std::move(chain));
        }
        return out;
    }
};

// Walks `arrival` from `start` as the search built it: at each decision state, visit(program, offers, taken) with
// every move offered there and the indices of those the arrival takes; the walk follows the first taken one. False
// when a state has none (the walk stops there).
bool walk_arrival(const GenerationContext& base, const Program& start, const Program& arrival,
                  const std::function<void(const Program&, const std::vector<Offered>&, const std::vector<std::size_t>&)>& visit) {
    const std::set<std::string> arrival_rows = rows_of(arrival);
    Program program = start;
    while (program.profile.duration < arrival.profile.duration) {
        std::vector<Offered> offers = offered_moves(base, program);
        std::vector<std::size_t> taken;
        for (std::size_t i = 0; i < offers.size(); ++i)
            if (takes(program, offers[i].child, arrival, arrival_rows)) taken.push_back(i);
        visit(program, offers, taken);
        if (taken.empty()) return false;
        program = std::move(offers[taken.front()].child);
    }
    return true;
}

int moves(const std::string& report_path, const std::string& out_path, const std::string& records_path = "") {
    const std::optional<RecordedFates> recorded =
        records_path.empty() ? std::nullopt : std::optional<RecordedFates>(RecordedFates(records_path));
    SavedSearch search(report_path);
    const GenerationContext& base = search.base;
    InteractionGate& gate = search.gate;
    const Array& frames = search.frames;
    const std::map<std::string, Program>& record_programs = search.programs;
    const Program& initial = search.initial;
    struct State {
        std::int64_t frame = 0, tick = 0;
        Array moves;
        std::map<std::int64_t, std::set<std::string>> taken;  // move index -> the records that took it
    };
    std::map<std::pair<std::int64_t, std::string>, State> states;
    std::vector<std::pair<std::int64_t, std::string>> order;
    int walked = 0, unmatched = 0, ambiguous = 0;
    for (const Value& frame_value : frames) {
        const Object& frame = fields(frame_value);
        const std::int64_t frame_id = as_int(at(frame, "id"));
        const Program* start_program = frame_start(frame, record_programs, initial);
        if (!start_program) continue;
        const Program& start = *start_program;
        // What the search solved in this frame (feasible nodes and arrivals): a move one of them contains was tried.
        struct Solved {
            Program program;
            std::string jumps;
            std::set<std::string> rows;
        };
        std::vector<Solved> solved;
        auto add_solved = [&](const Value& program_value) {
            Solved s{program_from_value(program_value), "", {}};
            for (bool j : s.program.profile.jump) s.jumps += j ? 'J' : '-';
            for (const PositionConstraint& row : s.program.profile.position_constraints) s.rows.insert(row_text(row));
            solved.push_back(std::move(s));
        };
        const Value& generation = get_or_null(frame, "generation");
        const Value& continuation = is_null(generation) ? kNull : get_or_null(fields(generation), "continuation");
        if (!is_null(continuation))
            for (const auto& [node_id, node] : fields(get_or_null(fields(continuation), "nodes")))
                if (const Value* program = get(fields(node), "program"); program && !is_null(*program)) add_solved(*program);
        for (const Value& record_value : items(at(frame, "records")))
            if (as_text(at(fields(record_value), "status")) == "feasible") add_solved(at(fields(record_value), "program"));
        // The search's saved exclusions in this frame, by the id it gives them (the digest of the child's physics key):
        // the screened and relaxed-infeasible candidates it checked, with the reason.
        std::map<std::string, Value> excluded;
        if (!is_null(continuation))
            for (const Value& exclusion : items(get_or_null(fields(continuation), "exclusions")))
                if (const Value* exclusion_id = get(fields(exclusion), "id"); exclusion_id && !is_null(*exclusion_id)) {
                    const Value& proof = get_or_null(fields(exclusion), "proof");
                    excluded.emplace(as_text(*exclusion_id), is_null(proof) ? kNull : get_or_null(fields(proof), "reason"));
                }
        auto saved_exclusion = [&](const Program& child) {
            const auto found = excluded.find(digest(text(program_physics_key(child))));
            return found == excluded.end() ? kNull : found->second;
        };
        auto tried = [&](const Program& parent, const Program& child) {
            std::string jumps;
            for (bool j : child.profile.jump) jumps += j ? 'J' : '-';
            const std::string signature = move_signature(child, child.profile.duration);
            for (const Solved& s : solved) {
                if (s.program.profile.duration < child.profile.duration || s.jumps.compare(0, jumps.size(), jumps) != 0)
                    continue;
                if (move_signature(s.program, child.profile.duration) != signature) continue;
                bool rows = true;
                for (std::size_t r = parent.profile.position_constraints.size();
                     rows && r < child.profile.position_constraints.size(); ++r)
                    rows = s.rows.count(row_text(child.profile.position_constraints[r])) > 0;
                if (rows) return true;
            }
            return false;
        };
        for (const Value& record_value : items(at(frame, "records"))) {
            const Object& record = fields(record_value);
            if (as_text(at(record, "status")) != "feasible") continue;
            const std::string id = as_text(at(record, "id"));
            const Program& arrival = record_programs.at(id);
            const std::set<std::string> arrival_rows = rows_of(arrival);
            Program program = start;
            ++walked;
            while (program.profile.duration < arrival.profile.duration) {
                const auto key = std::make_pair(frame_id, move_signature(program, program.profile.duration) + "#" +
                                                              std::to_string(program.profile.duration));
                auto [entry, fresh] = states.try_emplace(key);
                State& state = entry->second;
                std::vector<Program> children;
                std::vector<std::int64_t> matches;
                // The search's sound screen on the move: the reason it proves the program impossible, or null.
                auto screened = [&](const Program& child) {
                    const Value proof = gate.check_program(std::make_shared<const Program>(child), kNull).first;
                    return is_null(proof) ? kNull : get_or_null(fields(proof), "reason");
                };
                for (Offered& offer : offered_moves(base, program)) {
                    const auto index = static_cast<std::int64_t>(children.size());
                    if (fresh)
                        state.moves.push_back(object({{"move", text(frame::describe(offer.choice))},
                                                      {"generator", text(offer.generator)},
                                                      {"screen", screened(offer.child)},
                                                      {"solved", boolean(tried(program, offer.child))},
                                                      {"excluded", saved_exclusion(offer.child)},
                                                      {"record", recorded ? recorded->record(frame_id, program.profile.duration,
                                                                                             move_key(program, offer.child))
                                                                          : kNull}}));
                    if (takes(program, offer.child, arrival, arrival_rows)) matches.push_back(index);
                    children.push_back(std::move(offer.child));
                }
                if (fresh) {
                    state.frame = frame_id;
                    state.tick = program.profile.duration;
                    order.push_back(key);
                }
                if (matches.empty()) {
                    ++unmatched;
                    break;
                }
                if (matches.size() > 1) ++ambiguous;
                for (auto m : matches) state.taken[m].insert(id);
                program = std::move(children[static_cast<std::size_t>(matches.front())]);
            }
        }
    }
    std::ofstream out(out_path);
    for (const auto& key : order) {
        State& state = states.at(key);
        Array taken;
        for (const auto& [index, records] : state.taken) {
            Array ids;
            for (const auto& r : records) ids.push_back(text(r));
            taken.push_back(object({{"move", integer_value(index)}, {"records", array(std::move(ids))}}));
        }
        out << dumps(object({{"frame", integer_value(state.frame)}, {"tick", integer_value(state.tick)},
                             {"taken", array(std::move(taken))}, {"moves", array(std::move(state.moves))}}),
                     false, true)
            << '\n';
    }
    std::cerr << walked << " arrivals walked, " << order.size() << " states, " << unmatched << " unmatched, " << ambiguous
              << " ambiguous steps\n";
    return 0;
}

// The first contact after a jump landing at state `landing`: the first guide (contact_guides, one per tick in contact)
// that starts a stay, consecutive ticks on the same kind and surface, at or after `landing`. A floor's region rows
// start the state before the landing (contact_region_rows), so the jump's own stay starts before `landing` and is
// skipped whole. Null when none follows.
const Object* next_contact(const Array& guides, std::int64_t landing) {
    const Object* previous = nullptr;
    for (const Value& g : guides) {
        const Object& guide = fields(g);
        const bool continues = previous && as_int(at(guide, "tick")) == as_int(at(*previous, "tick")) + 1 &&
                               json_equal(at(guide, "kind"), at(*previous, "kind")) &&
                               json_equal(at(guide, "surface"), at(*previous, "surface"));
        if (!continues && as_int(at(guide, "tick")) >= landing) return &guide;
        previous = &guide;
    }
    return nullptr;
}

// The scene check of the search's repair (as replay_witness runs it), for the sweeps.
struct SceneCheck {
    Compiler compiler{false};
    SolveHooks hooks = compiler.hooks();
};

struct MoveCounts {
    int unanalyzed = 0, swept = 0;
};

// A state's path up to its decision (positions, velocities, each [x, z] per tick); none when the moves are not swept.
struct Path {
    const Array* positions = nullptr;
    const Array* velocities = nullptr;
};

// Every move offered at the decision state at `tick` (start {position, velocity}): its description, generator, the
// search's screen reason, airtime and, for a jump, `natural`: its natural jump toward `anchor` (the frame's anchor
// guide point) with its rows, and `contact`: toward the first contact guide point after its own landing in `guides`
// (`anchor` when none follows; no `contact` when `guides` is null). With a `path`, each `contact` also has its sweep
// (frame/sweep.hpp) against the scene. With `momentum` (null, or {target, heldStart, leavingTick, heldMoves}), each
// jump also has `momentum`: the same toward the momentum point, with its sweep, null when the state has none.
Array state_moves(SavedSearch& search, const SceneCheck& check, const std::vector<Offered>& offers, std::int64_t tick,
                  const Value& state_start, const Value& anchor, const Value& guides, const Path& path,
                  const Value* momentum, MoveCounts& counts) {
    const Value& scene = search.scene;
    InteractionGate& gate = search.gate;
    Array moves;
    for (const Offered& offer : offers) {
        const Program& child = offer.child;
        const Value proof = gate.check_program(std::make_shared<const Program>(child), kNull).first;
        Object move{{"move", text(frame::describe(offer.choice))},
                    {"generator", text(offer.generator)},
                    {"screen", is_null(proof) ? kNull : get_or_null(fields(proof), "reason")},
                    {"airtime", integer_value(child.profile.duration - tick)}};
        Value jump = kNull;
        if (child.profile.jump.at(static_cast<std::size_t>(tick))) {
            const auto [prepared, analysis] = gate.analyzed(std::make_shared<const Program>(child));
            if (analysis) {
                const Object& model = fields(analysis->model);
                const Array &magnitude = items(at(model, "magnitude")), &friction = items(at(model, "friction"));
                const Value coefficients =
                    object({{"magnitude", array(Array(magnitude.begin() + tick, magnitude.end()))},
                            {"friction", array(Array(friction.begin() + tick, friction.end()))}});
                // The move's own rows: the program's single-tick X/Z rows after the decision (its landing and contact
                // regions among them; the parent's end at `tick`).
                Array rows, names;
                for (const Value& wall_value : items(at(model, "walls"))) {
                    const Object& wall = fields(wall_value);
                    const std::string& mode = as_text(at(wall, "mode"));
                    const std::int64_t t1 = as_int(at(wall, "t1"));
                    if ((mode != "X" && mode != "Z") || !is_null(get_or_null(wall, "t2")) || t1 <= tick) continue;
                    rows.push_back(object({{"mode", text(mode)}, {"t1", integer_value(t1 - tick)},
                                           {"cmp", at(wall, "cmp")}, {"rhs", at(wall, "rhs")}}));
                    names.push_back(get_or_null(wall, "name"));
                }
                const Value jump_rows = array(std::move(rows));
                auto aimed = [&](const Value& at_point) {
                    Object natural_jump = fields(frame::natural_jump(state_start, coefficients, at_point, jump_rows));
                    natural_jump.erase(std::remove_if(natural_jump.begin(), natural_jump.end(),
                                                      [](const auto& e) {
                                                          return e.first == "positions" || e.first == "velocities";
                                                      }),
                                       natural_jump.end());
                    return natural_jump;
                };
                // The sweep toward `point` (frame/sweep.hpp) against the scene: the path up to the decision, then the
                // turned jump, checked as the search's repair checks a candidate. Something the jump hits between the
                // decision and its landing is in its way; a failure without a hit (a landing off its block) is only
                // noted.
                auto swept = [&](const Value& point) {
                    const Object& plan = fields(at(fields(prepared->result), "plan"));
                    const Object& vertical = fields(at(fields(prepared->result), "vertical"));
                    const Array& ys = items(at(vertical, "y"));
                    const std::int64_t landing = child.profile.duration;
                    auto hit = [&](const Value& turned) -> Value {
                        const Object& j = fields(turned);
                        const Array &jp = items(at(j, "positions")), &jv = items(at(j, "velocities"));
                        Array positions(path.positions->begin(), path.positions->begin() + tick + 1),
                            speeds(path.velocities->begin(), path.velocities->begin() + tick + 1);
                        positions.insert(positions.end(), jp.begin() + 1, jp.end());
                        speeds.insert(speeds.end(), jv.begin() + 1, jv.end());
                        const Object candidate{{"positions", array(std::move(positions))},
                                               {"velocity", array(std::move(speeds))},
                                               {"friction", at(model, "friction")}};
                        const Value checked_value = check_geometry(at(fields(scene), "collisionScene"), plan, candidate,
                                                                   vertical, check.hooks, INFINITY);
                        const Object& checked = fields(checked_value);
                        if (is_truthy(at(checked, "feasible"))) return kNull;
                        const Value& when = get_or_null(checked, "tick");
                        const std::int64_t t = is_null(when) ? -1 : as_int(when);
                        if (!get(checked, "solidIndex") || t < tick || t >= landing)
                            return object({{"reason", at(checked, "reason")}});
                        const std::int64_t solid = as_int(at(checked, "solidIndex"));
                        // The landing move clipping a floor at the landing's height is a landing off its edge (fit
                        // measures it), not something in the way.
                        if (t == landing - 1 &&
                            std::fabs(gate.geometry().boxes()[solid][4].value - num(ys.at(landing)).value) < 1e-6)
                            return object({{"reason", text("landing_floor_side")}});
                        return object({{"solid", integer_value(solid)}, {"tick", integer_value(t - tick)},
                                       {"axis", at(checked, "axis")}, {"reason", at(checked, "reason")},
                                       {"corners", frame::cluster_corners(scene, solid, num(ys.at(t + 1)).value)}});
                    };
                    ++counts.swept;
                    return frame::sweep(state_start, coefficients, point, jump_rows, hit);
                };
                Object natural_jump = aimed(anchor);
                natural_jump.emplace_back("rows", array(std::move(names)));
                jump = object(std::move(natural_jump));
                // Toward the first contact guide point after this jump's own landing.
                if (!is_null(guides)) {
                    const Object* next = next_contact(items(guides), child.profile.duration);
                    const Value& point = next ? at(*next, "point") : anchor;
                    const Value kind = next ? at(*next, "kind") : text("beyond");
                    Object contact = aimed(point);
                    contact.emplace_back("target", point);
                    contact.emplace_back("targetKind", kind);
                    if (path.positions) contact.emplace_back("sweep", swept(point));
                    move.emplace_back("contact", object(std::move(contact)));
                }
                // Toward the momentum point of the held strat the route enters next.
                if (momentum) {
                    Value toward_momentum = kNull;
                    if (!is_null(*momentum)) {
                        const Value& point = at(fields(*momentum), "target");
                        Object facts = aimed(point);
                        for (const auto& field : fields(*momentum)) facts.push_back(field);
                        if (path.positions) facts.emplace_back("sweep", swept(point));
                        toward_momentum = object(std::move(facts));
                    }
                    move.emplace_back("momentum", toward_momentum);
                }
            } else {
                ++counts.unanalyzed;
            }
        }
        move.emplace_back("natural", jump);
        moves.push_back(object(std::move(move)));
    }
    return moves;
}

// frame_facts natural REPORT OUT [FINAL...]: the natural jump of every jump move offered along each feasible anchor arrival. At
// each decision state of the arrival (as `moves` walks it), every move the generators build from there, with the
// search's screen reason and, for a jump, its natural jump (frame/natural_jump.hpp) from the arrival's solved state at
// that tick (the witness's position and velocity) toward the frame's anchor guide point, under the move's own rows
// and per-tick coefficients from the gate's analysis of the move's program. The target is the anchor guide point,
// which the search aims its node objective at before any move is chosen, so it carries nothing of the choice. Each
// jump also has `contact`: the natural jump aimed at the first contact guide point after the jump's own landing (the
// anchor guide point when none follows), with that target and its kind. The contact guide points are the arrival's
// own, except on the chain of a final record (FINALS: the route's final arrivals, which the caller picks): the
// records of that chain, frame by frame back to the first, all use the final's, so a jump that ends its arrival still
// aims at where the route goes next. On those chains each `contact` also has `sweep`: its heading turned left and
// right (frame/sweep.hpp), each heading checked against the scene. One JSON line per (arrival, state): frame, tick,
// record, target, start, taken (move indices) and moves.
int natural(const std::string& report_path, const std::string& out_path, const std::vector<std::string>& finals) {
    SavedSearch search(report_path);
    // The final records' chains: each record on one takes its final's guides (the first final's when on two).
    std::map<std::string, Value> chain_guides;
    const std::vector<std::vector<std::string>> chains = search.chains(finals);
    for (std::size_t c = 0; c < chains.size(); ++c) {
        const auto [final_frame, final_record] = search.record_by_id.at(finals[c]);
        const Value guides = search.contact_guides_of(*final_record, SavedSearch::anchor_point(*final_frame));
        for (const std::string& id : chains[c]) chain_guides.emplace(id, guides);
    }
    const SceneCheck check;
    MoveCounts counts;
    std::ofstream out(out_path);
    int states = 0, unmatched = 0, unguided = 0;
    for (const Value& frame_value : search.frames) {
        const Object& frame = fields(frame_value);
        const Program* start = frame_start(frame, search.programs, search.initial);
        const Value target = SavedSearch::anchor_point(frame);
        if (!start || is_null(target)) continue;
        for (const Value& record_value : items(at(frame, "records"))) {
            const Object& record = fields(record_value);
            if (as_text(at(record, "status")) != "feasible" || is_null(get_or_null(record, "witness"))) continue;
            const std::string& record_id = as_text(at(record, "id"));
            const Object& witness = fields(at(fields(at(record, "witness")), "candidate"));
            const Array &positions = items(at(witness, "positions")), &velocities = items(at(witness, "velocity"));
            const auto on_chain = chain_guides.find(record_id);
            const Value guides =
                on_chain != chain_guides.end() ? on_chain->second : search.contact_guides_of(record, target);
            if (is_null(guides)) ++unguided;
            const bool walked = walk_arrival(search.base, *start, search.programs.at(record_id), [&](const Program& program,
                                                                                               const std::vector<Offered>& offers,
                                                                                               const std::vector<std::size_t>& taken) {
                const std::int64_t tick = program.profile.duration;
                const Value state_start = object({{"position", positions.at(tick)}, {"velocity", velocities.at(tick)}});
                const Path path = on_chain != chain_guides.end() ? Path{&positions, &velocities} : Path{};
                Array moves = state_moves(search, check, offers, tick, state_start, target, guides, path, nullptr, counts);
                Array taken_moves;
                for (std::size_t i : taken) taken_moves.push_back(integer_value(static_cast<std::int64_t>(i)));
                out << dumps(object({{"frame", at(frame, "id")}, {"tick", integer_value(tick)}, {"record", at(record, "id")},
                                     {"target", target}, {"start", state_start}, {"taken", array(std::move(taken_moves))},
                                     {"moves", array(std::move(moves))}}),
                             false, true)
                    << '\n';
                ++states;
            });
            if (!walked) ++unmatched;
        }
    }
    std::cerr << states << " states, " << unmatched << " unmatched, " << counts.unanalyzed << " jumps without an analysis, "
              << unguided << " arrivals without contact guides, " << counts.swept << " jumps swept\n";
    return 0;
}

// A witness's state at `tick`: {position, velocity}, each [x, z].
Value state_at(const Object& candidate, std::int64_t tick) {
    return object({{"position", items(at(candidate, "positions")).at(tick)},
                   {"velocity", items(at(candidate, "velocity")).at(tick)}});
}

const Value& witness_candidate(const Object& record) { return at(fields(at(record, "witness")), "candidate"); }

// A decision state on a route chain: the moves offered there, those the route takes, and its start's source.
struct RouteState {
    const Object* frame;
    std::string record;
    std::int64_t tick;
    std::vector<Offered> offers;
    std::vector<std::size_t> taken;
    Value candidate;  // the witness the start is read from (its positions and velocities); null when a solve has none
    Object facts;     // source, and for a solve its status, seconds, objective and value
};

// A route move: the choice the route takes at a state, between supports (`onto` stays `from` when it ends on none).
struct RouteMove {
    std::int64_t tick, landing;
    bool jump, join;
    std::optional<std::string> from, onto;
    std::string description;
};

// A held strat: the moves [first, leaving) before the leaving jump moves[leaving], starting at tick `start` (L).
struct HeldStrat {
    std::int64_t start;
    std::size_t first, leaving;
};

// The route's held strats, found backward from each leaving jump J (a jump that is not a join and lands elsewhere):
// the held set starts as J's take-off support, and the moves before J are held while each is a join with the take-off
// at one end (its other end joins the set; the set never grows further) or has both ends in the set. The first move
// not held is the strat's entry; the next leaving jump is searched at or before it.
std::vector<HeldStrat> held_strats(const std::vector<RouteMove>& moves) {
    auto leaves = [](const RouteMove& m) { return m.jump && !m.join && m.from && m.onto && *m.onto != *m.from; };
    std::vector<HeldStrat> out;
    for (std::size_t end = moves.size(); end > 0;) {
        std::size_t leaving = end;
        while (leaving > 0 && !leaves(moves[leaving - 1])) --leaving;
        if (leaving == 0) break;
        --leaving;
        const std::string takeoff = *moves[leaving].from;
        std::set<std::string> held{takeoff};
        std::size_t first = leaving;
        for (; first > 0; --first) {
            const RouteMove& m = moves[first - 1];
            if (m.join && (m.from == takeoff || m.onto == takeoff)) {
                if (m.from) held.insert(*m.from);
                if (m.onto) held.insert(*m.onto);
            } else if (!m.from || !m.onto || !held.count(*m.from) || !held.count(*m.onto)) {
                break;
            }
        }
        out.push_back({moves[first].tick, first, leaving});
        end = first;
    }
    std::reverse(out.begin(), out.end());
    return out;
}

// frame_facts loop REPORT OUT SECONDS FINAL...: the route solved one jump at a time. Along the chain of each final
// record (FINALS, as `natural` takes them; a record on two chains belongs to the first), each decision state's start:
// the initial state at tick 0, the parent record's witness at a later frame's first state (the search's arrival solve,
// which keeps the search's own objective), and elsewhere a solve of the route's program up to that state
// (solve_program, SECONDS) that maximizes the coast point toward the route's next contact guide point: objective type
// COAST, position + A * velocity along the direction from the decision point to the guide point, A the travel share
// of the start velocity up to the guide's tick at the route's frictions. Once a chain is solved, each state's moves as
// `natural` writes a route state, from the state's own start (its sweeps checked on the start's own path), and each
// jump also aimed at the momentum point of the held strat the route enters next (held_strats; the first one starting
// after the state): the position at the strat's start in the start source of its leaving jump's landing state, or in
// the final record's witness when that jump ends the route. One JSON line per route state: frame, tick, record,
// target (the frame's anchor guide point), start, taken, moves and loop {source, status, seconds, objective, value,
// shift (how far the record's witness is from this start at the tick, in position and velocity)}.
int loop(const std::string& report_path, const std::string& out_path, double seconds, const std::vector<std::string>& finals) {
    SavedSearch search(report_path);
    const AnchorScene anchors(search.scene);
    const Value no_guides = object({{"anchors", array({})}, {"points", array({})}});
    SolveCaseOptions options;
    options.worker = PKC_NUMERICS_WORKER;
    const auto clock = [] { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); };
    const SceneCheck check;
    MoveCounts counts;
    std::ofstream out(out_path);
    std::map<std::string, std::vector<RouteState>> walked;  // record -> its states (none when skipped)
    std::set<std::string> written;
    int states = 0, solves = 0, feasible = 0, unmatched = 0, skipped = 0, unguided = 0;
    const std::vector<std::vector<std::string>> chains = search.chains(finals);
    for (std::size_t c = 0; c < chains.size(); ++c) {
        const auto [final_frame, final_record] = search.record_by_id.at(finals[c]);
        const Value guides = search.contact_guides_of(*final_record, SavedSearch::anchor_point(*final_frame));
        const Program& route = search.programs.at(finals[c]);
        const auto [prepared, analysis] = search.gate.analyzed(std::make_shared<const Program>(route));
        if (is_null(guides) || !analysis) {
            ++unguided;
            continue;
        }
        // The route's frictions per tick, for the coast share.
        const Array& friction = items(at(fields(analysis->model), "friction"));
        for (const std::string& record_id : chains[c]) {
            if (walked.count(record_id)) continue;
            std::vector<RouteState>& record_states = walked[record_id];
            const Object& frame = *search.record_by_id.at(record_id).first;
            const Program* start = frame_start(frame, search.programs, search.initial);
            const Value target = SavedSearch::anchor_point(frame);
            if (!start || is_null(target)) {
                ++skipped;
                continue;
            }
            const Value& parent = get_or_null(frame, "parent");
            const bool complete = walk_arrival(search.base, *start, search.programs.at(record_id), [&](const Program& program,
                                                                                                 const std::vector<Offered>& offers,
                                                                                                 const std::vector<std::size_t>& taken) {
                const std::int64_t tick = program.profile.duration;
                Value candidate = kNull;
                Object facts;
                if (tick == start->profile.duration) {
                    // A frame's first state: the initial state (the witness's tick 0), or where the parent arrived.
                    candidate = is_null(parent) ? witness_candidate(*search.record_by_id.at(record_id).second)
                                                : witness_candidate(*search.record_by_id.at(as_text(at(fields(parent), "candidate"))).second);
                    facts = {{"source", text(is_null(parent) ? "initial" : "parent_witness")}};
                } else {
                    // Toward the route's next stay after this state, from the centre of the face the prefix ends on.
                    const Object* next = next_contact(items(guides), tick + 1);
                    const Array& point = items(next ? at(*next, "point") : target);
                    const std::int64_t until = next ? as_int(at(*next, "tick")) : route.profile.duration;
                    const Value decision_point = anchors.decision_point(program, no_guides);
                    const Array& from = items(decision_point);
                    const double dx = num(point[0]).value - num(from[0]).value, dz = num(point[1]).value - num(from[2]).value;
                    const double length = std::hypot(dx, dz);
                    Value objective = kNull;
                    if (length > 1e-12) {
                        Array coast_friction;
                        for (std::int64_t k = tick; k < until; ++k) coast_friction.push_back(friction.at(k));
                        const std::size_t n = coast_friction.size();
                        const double coast = travel_radii(1., Array(n, real(0.)), coast_friction, 0.)[n];
                        objective = object(with(with(fields(direction_objective(dx / length, dz / length)), "type",
                                                     text("COAST")),
                                                "coast", real(coast)));
                    }
                    Value status, value = kNull;
                    const double began = clock();
                    try {
                        const Value solved = object(with(with(fields(to_value(program)), "decisionNode", text("loop")),
                                                         "decisionDepth", integer_value(1)));
                        const Value result = solve_program(search.scene, solved, options, seconds, objective);
                        const Object& r = fields(result);
                        status = at(r, "status");
                        const Value& repair = get_or_null(r, "repairState");
                        const Value accepted = is_truthy(repair) ? get_or_null(fields(repair), "acceptedResult") : kNull;
                        const Value best = is_truthy(accepted) ? get_or_null(fields(accepted), "best") : kNull;
                        if (as_text(status) == "feasible" && is_truthy(best)) {
                            candidate = at(fields(best), "candidate");
                            value = get_or_null(fields(candidate), "objective");
                            ++feasible;
                        }
                    } catch (const std::exception& error) {
                        status = text(std::string("error: ") + error.what());
                    }
                    ++solves;
                    facts = {{"source", text("solve")}, {"status", status}, {"seconds", real(clock() - began)},
                             {"objective", objective}, {"value", value}};
                }
                record_states.push_back({&frame, record_id, tick, offers, taken, std::move(candidate), std::move(facts)});
            });
            if (!complete) ++unmatched;
        }
        // The chain's route moves and held strats, and each strat's momentum point.
        std::vector<const RouteState*> chain_states;
        for (const std::string& record_id : chains[c])
            for (const RouteState& state : walked.at(record_id)) chain_states.push_back(&state);
        std::vector<RouteMove> moves;
        std::map<std::int64_t, const RouteState*> by_tick;
        // The route starts on the scene's start block, as the search's seed program does.
        const Value& start_block = get_or_null(fields(search.scene), "startBlock");
        std::optional<std::string> support =
            is_null(start_block) ? std::nullopt : std::optional<std::string>(as_text(start_block));
        for (const RouteState* state : chain_states) {
            by_tick.emplace(state->tick, state);
            if (state->taken.empty()) continue;
            const Offered& offer = state->offers.at(state->taken.front());
            const std::int64_t landing = offer.child.profile.duration;
            const bool jump = offer.child.profile.jump.at(static_cast<std::size_t>(state->tick));
            const std::optional<std::string>& onto = offer.choice.terminal_support.value;
            moves.push_back({state->tick, landing, jump, offer.generator == "stepping" || (jump && landing - state->tick <= 3),
                             support, onto ? onto : support, frame::describe(offer.choice)});
            if (onto) support = onto;
        }
        const std::vector<HeldStrat> strats = held_strats(moves);
        std::vector<Value> momentum_points;
        for (const HeldStrat& strat : strats) {
            const RouteMove& leaving = moves[strat.leaving];
            const auto landed = by_tick.find(leaving.landing);
            const Value* source = landed != by_tick.end() ? &landed->second->candidate
                                  : leaving.landing == route.profile.duration ? &witness_candidate(*final_record)
                                                                               : nullptr;
            if (!source || is_null(*source)) {
                momentum_points.push_back(kNull);
                continue;
            }
            Array held;
            for (std::size_t k = strat.first; k < strat.leaving; ++k) held.push_back(text(moves[k].description));
            momentum_points.push_back(object({{"target", items(at(fields(*source), "positions")).at(strat.start)},
                                              {"heldStart", integer_value(strat.start)},
                                              {"leavingTick", integer_value(leaving.tick)},
                                              {"heldMoves", array(std::move(held))}}));
        }
        // Each state's moves from its own start, toward the next strat's momentum point.
        for (const std::string& record_id : chains[c]) {
            if (!written.insert(record_id).second) continue;
            const Object& witness = fields(witness_candidate(*search.record_by_id.at(record_id).second));
            for (const RouteState& state : walked.at(record_id)) {
                const Value target = SavedSearch::anchor_point(*state.frame);
                Object facts = state.facts;
                Value start = kNull;
                Array moves_out, taken_out;
                if (!is_null(state.candidate)) {
                    const Object& candidate = fields(state.candidate);
                    start = state_at(candidate, state.tick);
                    std::size_t next = 0;
                    while (next < strats.size() && strats[next].start <= state.tick) ++next;
                    const Value& momentum = next < strats.size() ? momentum_points[next] : kNull;
                    moves_out = state_moves(search, check, state.offers, state.tick, start, target, guides,
                                            Path{&items(at(candidate, "positions")), &items(at(candidate, "velocity"))},
                                            &momentum, counts);
                    for (std::size_t i : state.taken) taken_out.push_back(integer_value(static_cast<std::int64_t>(i)));
                    const Array &mine = items(at(fields(start), "position")),
                                &theirs = items(items(at(witness, "positions")).at(state.tick)),
                                &my_speed = items(at(fields(start), "velocity")),
                                &their_speed = items(items(at(witness, "velocity")).at(state.tick));
                    facts.emplace_back(
                        "shift", object({{"position", real(std::hypot(num(mine[0]).value - num(theirs[0]).value,
                                                                      num(mine[1]).value - num(theirs[1]).value))},
                                         {"velocity", real(std::hypot(num(my_speed[0]).value - num(their_speed[0]).value,
                                                                      num(my_speed[1]).value - num(their_speed[1]).value))}}));
                }
                out << dumps(object({{"frame", at(*state.frame, "id")}, {"tick", integer_value(state.tick)},
                                     {"record", text(record_id)}, {"target", target}, {"start", start},
                                     {"taken", array(std::move(taken_out))}, {"moves", array(std::move(moves_out))},
                                     {"loop", object(std::move(facts))}}),
                             false, true)
                    << '\n'
                    << std::flush;
                ++states;
            }
        }
    }
    std::cerr << states << " states, " << solves << " solves, " << feasible << " feasible, " << unmatched << " unmatched, "
              << skipped << " records skipped, " << unguided << " chains without guides, " << counts.unanalyzed
              << " jumps without an analysis, " << counts.swept << " sweeps\n";
    return 0;
}

// The obstacle sides a node solve tried: per obstacle it added, each avoidance branch row that lies on the obstacle's
// cluster face, {solid, axis, cmp, rhs, corners}.
Array obstacle_sides(const Value& scene, const Object& repair) {
    const Value& generation = get_or_null(repair, "constraintGeneration");
    if (!is_truthy(generation)) return {};
    Array out;
    std::set<std::tuple<std::int64_t, std::string, std::string, double>> seen;
    for (const Value& obstacle : items(get_or_null(fields(generation), "obstacles"))) {
        const std::int64_t solid = as_int(items(obstacle).at(1));
        for (const Value& contact : items(get_or_null(repair, "contactLog"))) {
            // The contact log records its branch as JSON text.
            const Value& recorded = get_or_null(fields(contact), "branch");
            const Value branch = std::holds_alternative<std::string>(recorded.data) ? loads(as_text(recorded)) : recorded;
            for (const Value& group : items(branch))
                for (const Value& row_value : items(group)) {
                    const Array& row = items(row_value);  // [leg, tick, axis, cmp, rhs]
                    const std::string& axis = as_text(row.at(2));
                    const std::string& cmp = as_text(row.at(3));
                    const double rhs = num(row.at(4)).value;
                    if (!seen.insert({solid, axis, cmp, rhs}).second) continue;
                    const Value corners = frame::side_corners(scene, solid, axis, cmp == "GE", rhs);
                    if (is_null(corners)) continue;
                    out.push_back(object({{"solid", integer_value(solid)}, {"axis", text(axis)}, {"cmp", text(cmp)},
                                          {"rhs", real(rhs)}, {"corners", corners}}));
                }
        }
    }
    return out;
}

// frame_facts sequence CASE MOVES OUT SECONDS: builds one program from the case's initial state by the moves named in
// MOVES ('|'-separated, each as frame::describe names a choice, "grind z+ 1t onto air"), from the first choices the
// generators build with those descriptions whose programs the search's screen does not rule out (several choices
// share a description, so their variants are searched in turn), and solves it once with solve_program for SECONDS,
// writing one JSON line: the moves, the status, the witness's facts and the obstacle sides the solve tried.
// The case's scene and the generation context at its initial state.
std::pair<Value, GenerationContext> case_context(const std::string& case_path) {
    std::ifstream in(case_path);
    std::stringstream text_in;
    text_in << in.rdbuf();
    Value scene = prepare_scene(at(fields(loads(text_in.str())), "request"));
    GenerationContext base;
    base.scene = std::make_shared<const GenerationScene>(scene);
    base.threshold = Num{0., false};
    base.max_inputs = as_int(at(fields(movement_settings(scene)), "maxInputs"));
    return {std::move(scene), base};
}

GenerationContext context_at(const GenerationContext& base, const Program& program) {
    GenerationContext context = base;
    context.program = std::make_shared<const Program>(program);
    context.state = boundary_state(program);
    context.max_inputs = base.max_inputs - program.profile.duration;
    return context;
}

// One program from the initial state by the moves in `wanted` (as frame::describe names them), from the first choices
// with those descriptions whose programs the search's screen does not rule out. Several choices share a description
// (a slab boost names its entry side, not the face it steps onto), so the variants are searched depth first until
// every move in turn composes and passes the screen. On failure, `deepest` is the move no variant reached past and
// `offered_there` what the generators offered there.
std::optional<Program> build_sequence(const Value& scene, const GenerationContext& base, InteractionGate& gate,
                                      const std::vector<std::string>& wanted, std::size_t& deepest,
                                      std::set<std::string>& offered_there) {
    std::function<std::optional<Program>(const Program&, std::size_t)> build = [&](const Program& program,
                                                                                std::size_t i) -> std::optional<Program> {
        if (i == wanted.size()) return program;
        const GenerationContext context = context_at(base, program);
        std::set<std::string> offered;
        for (const char* kind : {"normal", "stepping", "ceiling"})
            for (const MovementChoice& choice : generate_choices(kind, context)) {
                const std::string name = frame::describe(choice);
                offered.insert(name);
                if (name != wanted[i]) continue;
                std::optional<Program> child = append_choice(program, choice);
                // FRAME_FACTS_UNSCREENED skips the search's screen.
                if (!child || (!std::getenv("FRAME_FACTS_UNSCREENED") &&
                               !is_null(gate.check_program(std::make_shared<const Program>(*child), kNull).first)))
                    continue;
                if (std::optional<Program> done = build(*child, i + 1)) return done;
            }
        if (i >= deepest) deepest = i, offered_there = offered;
        return std::nullopt;
    };
    return build(program_from_value(empty_program(at(fields(scene), "initial"), 0.)), 0);
}

std::vector<std::string> split_moves(const std::string& moves_text) {
    std::vector<std::string> wanted;
    std::stringstream list(moves_text);
    for (std::string move; std::getline(list, move, '|');) wanted.push_back(move);
    return wanted;
}

int sequence(const std::string& case_path, const std::string& moves_text, const std::string& out_path, double seconds) {
    const auto [scene, base] = case_context(case_path);
    InteractionGate gate(scene);
    const std::vector<std::string> wanted = split_moves(moves_text);
    std::size_t deepest = 0;
    std::set<std::string> offered_there;
    const auto clock = [] { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); };
    const double started = clock();
    const std::optional<Program> built = build_sequence(scene, base, gate, wanted, deepest, offered_there);
    const double built_at = clock();
    if (!built) {
        std::cerr << "no variant of '" << wanted[deepest] << "' (move " << deepest << ") composes and passes the screen; offered:\n";
        for (const std::string& name : offered_there) std::cerr << "  " << name << '\n';
        return 1;
    }
    const Program& program = *built;
    Array moves;
    for (const std::string& move : wanted) moves.push_back(text(move));
    Object line{{"moves", array(std::move(moves))}, {"ticks", integer_value(program.profile.duration)},
                {"program", to_value(program)}};
    // The search's screen on the whole program: a proof here means the node solve stops before solving.
    line.emplace_back("screen", gate.check_program(std::make_shared<const Program>(program), kNull).first);
    const double screened_at = clock();
    SolveCaseOptions options;
    options.worker = PKC_NUMERICS_WORKER;
    try {
        const Value solved = object(with(with(fields(to_value(program)), "decisionNode", text("sequence")),
                                         "decisionDepth", integer_value(1)));
        const Value result = solve_program(scene, solved, options, seconds);
        const double solved_at = clock();
        line.emplace_back("seconds", object({{"build", real(built_at - started)}, {"screen", real(screened_at - built_at)},
                                             {"solve", real(solved_at - screened_at)}}));
        if (const char* dump = std::getenv("FRAME_FACTS_RESULTS"))
            std::ofstream(std::string(dump) + ".json") << dumps(result, false, true);
        const Object& r = fields(result);
        line.emplace_back("status", at(r, "status"));
        const Value& repair = get_or_null(r, "repairState");
        const Value accepted = is_truthy(repair) ? get_or_null(fields(repair), "acceptedResult") : kNull;
        const Value best = is_truthy(accepted) ? get_or_null(fields(accepted), "best") : kNull;
        if (is_truthy(best)) {
            line.emplace_back("objective", get_or_null(fields(at(fields(best), "candidate")), "objective"));
            for (auto& field : witness_facts(scene, fields(best))) line.push_back(std::move(field));
        }
        if (is_truthy(repair)) line.emplace_back("obstacleSides", array(obstacle_sides(scene, fields(repair))));
    } catch (const std::exception& error) {
        line.emplace_back("status", text(std::string("error: ") + error.what()));
    }
    std::ofstream(out_path) << dumps(object(std::move(line)), false, true) << '\n';
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    const std::string command = argc > 1 ? argv[1] : "";
    if (command == "tight" && argc == 4) return tight(argv[2], argv[3]);
    if (command == "moves" && (argc == 4 || argc == 5)) return moves(argv[2], argv[3], argc == 5 ? argv[4] : "");
    if (command == "natural" && argc >= 4) return natural(argv[2], argv[3], std::vector<std::string>(argv + 4, argv + argc));
    if (command == "loop" && argc >= 6)
        return loop(argv[2], argv[3], std::stod(argv[4]), std::vector<std::string>(argv + 5, argv + argc));
    if (command == "sequence" && argc == 6) return sequence(argv[2], argv[3], argv[4], std::stod(argv[5]));
    std::cerr << "usage: frame_facts tight REPORT OUT | moves REPORT OUT [RECORDS] | natural REPORT OUT [FINAL...] | "
                 "loop REPORT OUT SECONDS FINAL... | sequence CASE MOVES OUT SECONDS\n";
    return 2;
}
