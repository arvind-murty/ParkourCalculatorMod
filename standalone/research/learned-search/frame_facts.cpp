// Facts about frames read off saved solves, for the learned-search prototype.
//
// frame_facts tight REPORT OUT: one JSON line per feasible record with a witness: its problem rebuilt from the
// witness as the independent replay rebuilds it, whether replaying the witness facings on it reproduces the witness
// positions exactly, and its guide points (pkc/frame/guide_points.hpp).
//
// frame_facts probe: candidate strats for one frame, each solved once (see probe below).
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
#include "pkc/frame/held_strats.hpp"
#include "pkc/frame/moves.hpp"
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
#include "pkc/validation/numerical.hpp"
#include "schema.hpp"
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
    out.emplace_back("guidePoints", frame::tight_guide_points(scene, at(rebuilt, "route"), at(rebuilt, "plan"), problem,
                                                               replay, at(candidate, "y")));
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

// A move appended to `parent`: its child's signature with the rows it adds, so its variants differ.
std::string move_key(const Program& parent, const Program& child);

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

// frame_facts moves REPORT OUT [RECORDS [SOLVE_STATES SECONDS]]: the per-move dataset. For every feasible anchor arrival (record) of the run, walks its
// program from the frame's start: at each decision state the generators build every move from there (all of them,
// unscreened), and the move whose program agrees with the arrival's (move_signature) and whose rows are all among the
// arrival's is the one taken. One JSON line
// per (frame, state): the state's tick, its own facts (frame::state_facts), every move offered (described, with its generator and its facts against the
// frame's anchor guide point, frame::choice_facts; the reason the search's screen rules it out, or null; whether a
// program the search solved feasibly in the frame, a node or an arrival, contains it; the reason of the search's saved
// exclusion with the same physics key, or null; whether the search's own generation at an ordinary decision offers
// it) and, per move taken, the records that took it. States shared by several records are written once.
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

// The state `program` solved as the search solves a node (solve_program, `seconds`): the status, and from the
// accepted witness the velocity [x, z] at its end tick (the node's decision velocity), its speed and its component
// toward `target`.
Value solved_state(const Value& scene, const Program& program, const std::array<double, 2>& target, double seconds) {
    SolveCaseOptions options;
    options.worker = PKC_NUMERICS_WORKER;
    const auto clock = [] { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); };
    const double started = clock();
    Object out;
    try {
        const Value solved = object(with(with(fields(to_value(program)), "decisionNode", text("speeds")),
                                         "decisionDepth", integer_value(1)));
        const Value result = solve_program(scene, solved, options, seconds);
        const Object& r = fields(result);
        out.emplace_back("status", at(r, "status"));
        const Value& repair = get_or_null(r, "repairState");
        const Value accepted = is_truthy(repair) ? get_or_null(fields(repair), "acceptedResult") : kNull;
        const Value best = is_truthy(accepted) ? get_or_null(fields(accepted), "best") : kNull;
        if (is_truthy(best)) {
            const Object& candidate = fields(at(fields(best), "candidate"));
            const Array& position = items(items(at(candidate, "positions")).back());
            const Array& velocity = items(items(at(candidate, "velocity")).back());
            const double vx = num(velocity.at(0)).value, vz = num(velocity.at(velocity.size() == 3 ? 2 : 1)).value;
            const double px = num(position.at(0)).value, pz = num(position.at(position.size() == 3 ? 2 : 1)).value;
            const double dx = target[0] - px, dz = target[1] - pz, length = std::hypot(dx, dz);
            out.emplace_back("velocity", array({real(vx), real(vz)}));
            out.emplace_back("speed", real(std::hypot(vx, vz)));
            out.emplace_back("speedAlong", real(length > 0. ? (vx * dx + vz * dz) / length : 0.));
        }
    } catch (const std::exception& error) {
        out.emplace_back("status", text(std::string("error: ") + error.what()));
    }
    out.emplace_back("seconds", real(clock() - started));
    return object(std::move(out));
}

// SOLVE_STATES (optional): a JSON lines file of {frame, tick}, or "all"; those states are also solved (solved_state,
// SECONDS each) and carry the result in their facts as `solved`.
int moves(const std::string& report_path, const std::string& out_path, const std::string& records_path = "",
          const std::string& solve_states_path = "", double solve_seconds = 0.) {
    const std::optional<RecordedFates> recorded =
        records_path.empty() ? std::nullopt : std::optional<RecordedFates>(RecordedFates(records_path));
    std::set<std::pair<std::int64_t, std::int64_t>> solve_states;
    const bool solve_all = solve_states_path == "all";
    if (!solve_states_path.empty() && !solve_all) {
        std::ifstream in(solve_states_path);
        for (std::string line; std::getline(in, line);)
            if (!line.empty()) {
                const Value v = loads(line);
                solve_states.insert({as_int(at(fields(v), "frame")), as_int(at(fields(v), "tick"))});
            }
    }
    const Value report = read_report(report_path);
    const Object& result = fields(at(fields(report), "result"));
    const Value scene = prepare_scene(at(result, "effectiveRequest"));
    GenerationContext base;
    base.scene = std::make_shared<const GenerationScene>(scene);
    base.threshold = Num{0., false};
    base.max_inputs = as_int(at(fields(movement_settings(scene)), "maxInputs"));
    InteractionGate gate(scene);
    const Array& frames = items(at(fields(at(fields(at(result, "searchState")), "dfs")), "frames"));
    std::map<std::string, Program> record_programs;
    for (const Value& frame : frames)
        for (const Value& record : items(at(fields(frame), "records")))
            if (const Value* program = get(fields(record), "program"); program && !is_null(*program))
                record_programs.emplace(as_text(at(fields(record), "id")), program_from_value(*program));
    const Program initial = program_from_value(empty_program(at(fields(scene), "initial"), 0.));
    struct State {
        std::int64_t frame = 0, tick = 0;
        Value facts;
        Array moves;
        std::map<std::int64_t, std::set<std::string>> taken;  // move index -> the records that took it
    };
    std::map<std::pair<std::int64_t, std::string>, State> states;
    std::vector<std::pair<std::int64_t, std::string>> order;
    int walked = 0, unmatched = 0, ambiguous = 0;
    for (const Value& frame_value : frames) {
        const Object& frame = fields(frame_value);
        const std::int64_t frame_id = as_int(at(frame, "id"));
        // The frame's anchor guide point [x, y, z]: the next guide point the moves' facts are measured against.
        const Array& guide = items(at(fields(at(frame, "guide")), "target"));
        const std::array<double, 2> target{num(guide.at(0)).value, num(guide.at(2)).value};
        // The frame's guide points up to its target: the route the moves' route progress is measured along.
        std::vector<std::array<double, 2>> route;
        for (const Value& point : items(at(fields(at(frame, "guide")), "points"))) {
            route.push_back({num(items(point).at(0)).value, num(items(point).at(2)).value});
            if (route.back() == target) break;
        }
        if (route.back() != target) route.push_back(target);
        // The frame's guide leg, from its first guide point to the target: what O10 reads at an ordinary decision.
        const Array& first = items(items(at(fields(at(frame, "guide")), "points")).at(0));
        const double leg_x = target[0] - num(first.at(0)).value, leg_z = target[1] - num(first.at(2)).value;
        const double leg_length = std::hypot(leg_x, leg_z);
        const Value& parent = get_or_null(frame, "parent");
        const Value candidate = is_null(parent) ? kNull : get_or_null(fields(parent), "candidate");
        const auto start_found = is_null(candidate) ? record_programs.end() : record_programs.find(as_text(candidate));
        if (!is_null(candidate) && start_found == record_programs.end()) continue;
        const Program& start = start_found == record_programs.end() ? initial : start_found->second;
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
            std::set<std::string> arrival_rows;
            for (const PositionConstraint& row : arrival.profile.position_constraints) arrival_rows.insert(row_text(row));
            Program program = start;
            bool pending_detail = false;
            ++walked;
            while (program.profile.duration < arrival.profile.duration) {
                GenerationContext context = base;
                context.program = std::make_shared<const Program>(program);
                context.state = boundary_state(program);
                context.max_inputs = base.max_inputs - program.profile.duration;
                const auto key = std::make_pair(frame_id, move_signature(program, program.profile.duration) + "#" +
                                                              std::to_string(program.profile.duration));
                auto [entry, fresh] = states.try_emplace(key);
                State& state = entry->second;
                std::vector<Program> children;
                std::vector<std::int64_t> matches;
                // What the search itself offers at an ordinary decision (no turnaround is flagged in these runs): the
                // generators with O10's forward filter along the frame's guide leg from the departure face's centre
                // and no run ticks (the minimum-run rule adds run ticks, run-offs and walking step-ups, O9, so every
                // move that does not jump on its first input counts as offered).
                std::set<std::string> offered;
                if (fresh) {
                    GenerationContext search_context = context;
                    search_context.run_tick_choices = false;
                    if (const auto face = frame::face_region(context, program); face && leg_length > 0.)
                        search_context.forward = Forward{{((*face)[0] + (*face)[2]) / 2, ((*face)[1] + (*face)[3]) / 2},
                                                         leg_class(leg_x / leg_length, leg_z / leg_length).allowed,
                                                         Num{0.3, false}};
                    for (const char* kind : {"normal", "stepping", "ceiling"})
                        for (const MovementChoice& choice : generate_choices(kind, search_context))
                            if (std::optional<Program> child = append_choice(program, choice))
                                offered.insert(move_key(program, *child));
                }
                // The search's sound screen on the move: the reason it proves the program impossible, or null.
                auto screened = [&](const Program& child) {
                    const Value proof = gate.check_program(std::make_shared<const Program>(child), kNull).first;
                    return is_null(proof) ? kNull : get_or_null(fields(proof), "reason");
                };
                for (const char* kind : {"normal", "stepping", "ceiling"})
                    for (const MovementChoice& choice : generate_choices(kind, context)) {
                        std::optional<Program> child = append_choice(program, choice);
                        if (!child) continue;
                        const auto index = static_cast<std::int64_t>(children.size());
                        if (fresh)
                            state.moves.push_back(object({{"move", text(frame::describe(choice))},
                                                          {"generator", text(kind)},
                                                          {"facts", frame::choice_facts(context, program, choice, *child, route)},
                                                          {"screen", screened(*child)},
                                                          {"solved", boolean(tried(program, *child))},
                                                          {"excluded", saved_exclusion(*child)},
                                                          {"record", recorded ? recorded->record(frame_id, program.profile.duration,
                                                                                                 move_key(program, *child))
                                                                              : kNull},
                                                          {"offered", boolean(offered.count(move_key(program, *child)) > 0 ||
                                                                              !choice.profile.jump.front())}}));
                        // Taken: the same moves as the arrival so far, and every row the move adds is one of the arrival's.
                        bool same = child->profile.duration <= arrival.profile.duration &&
                                    move_signature(*child, child->profile.duration) ==
                                        move_signature(arrival, child->profile.duration);
                        for (std::size_t r = program.profile.position_constraints.size();
                             same && r < child->profile.position_constraints.size(); ++r)
                            same = arrival_rows.count(row_text(child->profile.position_constraints[r])) > 0;
                        if (same) matches.push_back(index);
                        children.push_back(std::move(*child));
                    }
                if (fresh) {
                    state.frame = frame_id;
                    state.tick = program.profile.duration;
                    state.facts = frame::state_facts(context, program, route);
                    if (solve_all || solve_states.count({frame_id, state.tick}))
                        state.facts = object(with(fields(state.facts), "solved", solved_state(scene, program, target,
                                                                                               solve_seconds)));
                    order.push_back(key);
                }
                if (matches.empty()) {
                    ++unmatched;
                    break;
                }
                if (matches.size() > 1) ++ambiguous;
                for (auto m : matches) state.taken[m].insert(id);
                program = std::move(children[static_cast<std::size_t>(matches.front())]);
                // FRAME_FACTS_SCREEN_DETAIL: for each taken move the screen rules out alone, the proof, the verdict on
                // the arrival's own program and on the arrival's program through the next decision.
                if (std::getenv("FRAME_FACTS_SCREEN_DETAIL")) {
                    const Value alone = gate.check_program(std::make_shared<const Program>(program), kNull).first;
                    if (pending_detail) {
                        const Value next = gate.check_program(std::make_shared<const Program>(program), kNull).first;
                        std::cerr << "detail-next " << dumps(next, false, true) << '\n';
                        pending_detail = false;
                    }
                    if (!is_null(alone)) {
                        const Value whole = gate.check_program(std::make_shared<const Program>(arrival), kNull).first;
                        const Program cut = truncate_program(arrival, program.profile.duration);
                        const Value prefix = gate.check_program(std::make_shared<const Program>(cut), kNull).first;
                        Program unsettled = cut;
                        unsettled.settled_through.reset();
                        const Value open = gate.check_program(std::make_shared<const Program>(unsettled), kNull).first;
                        std::cerr << "detail-unsettled " << dumps(open, false, true).substr(0, 160) << '\n';
                        std::cerr << "detail-prefix " << dumps(prefix, false, true) << " rows mine "
                                  << program.profile.position_constraints.size() << " arrival's "
                                  << cut.profile.position_constraints.size() << " region choices mine "
                                  << (program.profile.region_choices ? program.profile.region_choices->size() : 0)
                                  << " arrival's " << (cut.profile.region_choices ? cut.profile.region_choices->size() : 0)
                                  << " committed mine " << program.committed_through.value_or(-1) << " arrival's "
                                  << cut.committed_through.value_or(-1) << " settled mine " << program.settled_through.value_or(-1)
                                  << " arrival's " << cut.settled_through.value_or(-1) << " scope mine "
                                  << dumps(program.solve_scope.value_or(Value{nullptr}), false, true) << " arrival's "
                                  << dumps(cut.solve_scope.value_or(Value{nullptr}), false, true).substr(0, 120) << '\n';
                        std::cerr << "detail " << frame_id << " " << id.substr(0, 8) << " t" << program.profile.duration
                                  << " '" << dumps(at(fields(state.moves.at(static_cast<std::size_t>(matches.front()))), "move"), false, true)
                                  << "' alone " << dumps(alone, false, true) << " arrival " << dumps(whole, false, true)
                                  << '\n';
                        pending_detail = true;
                    }
                }
            }
            if (pending_detail) std::cerr << "detail-next end-of-arrival\n";
            pending_detail = false;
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
                             {"facts", state.facts}, {"taken", array(std::move(taken))}, {"moves", array(std::move(state.moves))}}),
                     false, true)
            << '\n';
    }
    std::cerr << walked << " arrivals walked, " << order.size() << " states, " << unmatched << " unmatched, " << ambiguous
              << " ambiguous steps\n";
    return 0;
}

// frame_facts choices CASE: every choice the core's generators build from the case's initial state, one per line.
int choices(const std::string& case_path) {
    std::ifstream in(case_path);
    std::stringstream text_in;
    text_in << in.rdbuf();
    const Value scene = prepare_scene(at(fields(loads(text_in.str())), "request"));
    GenerationContext context;
    context.scene = std::make_shared<const GenerationScene>(scene);
    context.threshold = Num{0., false};
    const Program program = program_from_value(empty_program(at(fields(scene), "initial"), 0.));
    context.program = std::make_shared<const Program>(program);
    context.state = boundary_state(program);
    context.max_inputs = as_int(at(fields(movement_settings(scene)), "maxInputs"));
    for (const char* kind : {"normal", "stepping", "ceiling"})
        for (const MovementChoice& choice : generate_choices(kind, context))
            std::cout << kind << ": " << frame::describe(choice) << (append_choice(program, choice) ? "" : " (does not compose)")
                      << '\n';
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

// A held strat's facts per obstacle side: the side's corner nearest the take-off face, the take-off guide point (the
// face's point nearest that corner), the direction of progress from it to the corner, and each held move's facts
// against them (frame::move_facts).
Array strat_facts(const frame::HeldStrat& held, const Array& sides) {
    Array out;
    const auto region = frame::ground_region(held.program);
    if (!region) return out;
    auto clamp = [&](double v, int a) { return std::min(std::max(v, (*region)[a]), (*region)[a + 2]); };
    for (const Value& side_value : sides) {
        const Object& side = fields(side_value);
        std::array<double, 2> corner{}, guide{};
        double best = INFINITY;
        for (const Value& c : items(at(side, "corners"))) {
            const std::array<double, 2> p{num(items(c).at(0)).value, num(items(c).at(1)).value};
            const std::array<double, 2> g{clamp(p[0], 0), clamp(p[1], 1)};
            const double d = std::hypot(p[0] - g[0], p[1] - g[1]);
            if (d < best) best = d, corner = p, guide = g;
        }
        if (!(best > 0.)) continue;
        const std::array<double, 2> direction{(corner[0] - guide[0]) / best, (corner[1] - guide[1]) / best};
        Array moves;
        double offset = 0., distance = 0.;
        for (const frame::MoveFacts& f : frame::move_facts(held, held.entry, guide, direction)) {
            offset = std::max(offset, f.offset);
            distance = std::max(distance, f.distance);
            moves.push_back(object({{"move", text(f.move)}, {"ticks", integer_value(f.ticks)},
                                    {"offset", real(f.offset)}, {"distance", real(f.distance)}}));
        }
        out.push_back(object({{"side", side_value},
                              {"corner", array({real(corner[0]), real(corner[1])})},
                              {"guide", array({real(guide[0]), real(guide[1])})},
                              {"direction", array({real(direction[0]), real(direction[1])})},
                              {"maxOffset", real(offset)}, {"maxDistance", real(distance)},
                              {"moves", array(std::move(moves))}}));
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

// frame_facts expand CASE SEQUENCES ROUTE OUT: per line of SEQUENCES (moves '|'-separated, built as `sequence` builds
// them), one JSON line in the format of `moves`: the end state's tick and facts, and every move the generators build
// there (unscreened) with its facts against the guide points ROUTE ("x,z;x,z;...", the last one the target) and the
// screen's reason, or null; `error` when the sequence does not build. No solves.
int expand(const std::string& case_path, const std::string& sequences_path, const std::string& route_text,
           const std::string& out_path) {
    const auto [scene, base] = case_context(case_path);
    InteractionGate gate(scene);
    std::vector<std::array<double, 2>> route;
    std::stringstream points(route_text);
    for (std::string point; std::getline(points, point, ';');) {
        const std::size_t comma = point.find(',');
        route.push_back({std::stod(point.substr(0, comma)), std::stod(point.substr(comma + 1))});
    }
    std::ifstream sequences(sequences_path);
    std::ofstream out(out_path);
    for (std::string moves_text; std::getline(sequences, moves_text);) {
        std::size_t deepest = 0;
        std::set<std::string> offered_there;
        const std::optional<Program> built =
            build_sequence(scene, base, gate, split_moves(moves_text), deepest, offered_there);
        if (!built) {
            out << dumps(object({{"sequence", text(moves_text)}, {"error", text("move " + std::to_string(deepest))}}),
                         false, true)
                << '\n';
            continue;
        }
        const Program& program = *built;
        const GenerationContext context = context_at(base, program);
        Array moves;
        for (const char* kind : {"normal", "stepping", "ceiling"})
            for (const MovementChoice& choice : generate_choices(kind, context)) {
                std::optional<Program> child = append_choice(program, choice);
                if (!child) continue;
                const Value proof = gate.check_program(std::make_shared<const Program>(*child), kNull).first;
                moves.push_back(object({{"move", text(frame::describe(choice))}, {"generator", text(kind)},
                                        {"facts", frame::choice_facts(context, program, choice, *child, route)},
                                        {"screen", is_null(proof) ? kNull : get_or_null(fields(proof), "reason")}}));
            }
        out << dumps(object({{"sequence", text(moves_text)}, {"tick", integer_value(program.profile.duration)},
                             {"facts", frame::state_facts(context, program, route)}, {"moves", array(std::move(moves))}}),
                     false, true)
            << '\n';
    }
    return 0;
}

// frame_facts probe CASE ENTRY SET TAKEOFF TARGET OUT MAX_HELD LIMIT SECONDS: the held strats over the held SET (comma
// list of generator face names) from the case's initial state, entering on ENTRY ("move:face" or "face") and ending on
// TAKEOFF (pkc/frame/held_strats.hpp), each followed by every way to land on TARGET ("-": none), in held strat order;
// one JSON line each. The first LIMIT are each solved once as the anchor search solves a
// node (solve_program, SECONDS each), with their witness's guide points and the obstacle sides they tried; every line
// then gets its held moves' facts against each of those sides (strat_facts).
int probe(const std::string& case_path, const std::string& entry_text, const std::string& set_text,
          const std::string& takeoff, const std::string& target, const std::string& out_path, std::int64_t max_held,
          std::size_t limit, double seconds) {
    std::ifstream in(case_path);
    std::stringstream text_in;
    text_in << in.rdbuf();
    const Value request = at(fields(loads(text_in.str())), "request");
    const Value scene = prepare_scene(request);
    // A face is "face" or "move:face", the move that lands on it.
    auto held_face = [](const std::string& spec) {
        const auto colon = spec.find(':');
        return colon == std::string::npos ? frame::HeldFace{spec, ""}
                                          : frame::HeldFace{spec.substr(colon + 1), spec.substr(0, colon)};
    };
    std::vector<std::string> faces;
    std::stringstream list(set_text);
    for (std::string face; std::getline(list, face, ',');) faces.push_back(face);
    const frame::HeldFace goal = held_face(target);
    // No reachability gate: the variants are listed from the generators alone (a gate screens each appended program
    // with a relaxed solve); a strat is screened and solved only when it is solved below.
    GenerationContext base;
    base.scene = std::make_shared<const GenerationScene>(scene);
    base.threshold = Num{0., false};
    base.max_inputs = as_int(at(fields(movement_settings(scene)), "maxInputs"));
    const Program start = program_from_value(empty_program(at(fields(scene), "initial"), 0.));
    std::vector<std::pair<frame::HeldStrat, frame::HeldStrat>> strats;  // (held strat, finished on TARGET)
    // The direction of progress: from the initial position to the target block's centre.
    std::array<double, 2> progress{0., 0.};
    for (const Value& block : items(at(fields(request), "blocks")))
        if (as_text(at(fields(block), "id")) == goal.face) {
            const Array& box = items(items(at(fields(block), "boxes")).at(0));
            const Array& position = items(at(fields(at(fields(request), "initial")), "position"));
            progress = {(num(box[0]).value + num(box[3]).value) / 2 - num(position[0]).value,
                        (num(box[2]).value + num(box[5]).value) / 2 - num(position[2]).value};
        }
    for (const frame::HeldStrat& held :
         frame::held_strats(base, start, held_face(entry_text), faces, takeoff, progress, max_held)) {
        if (target == "-") {  // the held strats alone
            strats.emplace_back(held, held);
            continue;
        }
        for (frame::HeldStrat finished : frame::landings(base, held, goal.face, goal.entry))
            strats.emplace_back(held, std::move(finished));
    }
    std::cerr << strats.size() << " strats\n";
    SolveCaseOptions options;
    options.worker = PKC_NUMERICS_WORKER;
    std::vector<Object> lines;
    for (std::size_t i = 0; i < strats.size(); ++i) {
        const frame::HeldStrat& strat = strats[i].second;
        Array moves;
        for (const auto& m : strat.moves) moves.push_back(text(m));
        Object line{{"strat", integer_value(static_cast<std::int64_t>(i))}, {"held", integer_value(strat.held)},
                    {"jumps", integer_value(strat.jumps)}, {"meetingSteps", integer_value(strat.meeting_steps)},
                    {"ticks", integer_value(strat.program.profile.duration)}, {"moves", array(std::move(moves))},
                    {"program", to_value(strat.program)}};
        if (i >= limit) {
            line.emplace_back("status", text("unsolved"));
        } else {
            try {
                const Value program = object(with(with(fields(to_value(strat.program)), "decisionNode",
                                                       text("probe-" + std::to_string(i))),
                                                  "decisionDepth", integer_value(1)));
                const Value result = solve_program(scene, program, options, seconds);
                if (const char* dump = std::getenv("FRAME_FACTS_RESULTS"))  // each raw result, for debugging
                    std::ofstream(std::string(dump) + "-" + std::to_string(i) + ".json") << dumps(result, false, true);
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
        }
        lines.push_back(std::move(line));
    }
    // The obstacle sides the solved strats met: the frame's final jump shares its obstacles with every held strat.
    Array sides;
    std::set<std::string> seen;
    for (const Object& line : lines)
        if (const Value* found = get(line, "obstacleSides"))
            for (const Value& side : items(*found))
                if (seen.insert(dumps(side, false, true)).second) sides.push_back(side);
    std::ofstream out(out_path);
    for (std::size_t i = 0; i < strats.size(); ++i) {
        lines[i].emplace_back("facts", array(strat_facts(strats[i].first, sides)));
        out << dumps(object(std::move(lines[i])), false, true) << '\n';
    }
    return 0;
}

// frame_facts solve CASE PROBES OUT SECONDS: re-solves the programs of a probe's lines (`frame_facts probe` output), each
// once with solve_program for SECONDS, writing the line with the new status and its witness's guide points.
int solve(const std::string& case_path, const std::string& probes_path, const std::string& out_path, double seconds) {
    std::ifstream in(case_path);
    std::stringstream text_in;
    text_in << in.rdbuf();
    const Value scene = prepare_scene(at(fields(loads(text_in.str())), "request"));
    SolveCaseOptions options;
    options.worker = PKC_NUMERICS_WORKER;
    std::ifstream probes(probes_path);
    std::ofstream out(out_path);
    for (std::string text_line; std::getline(probes, text_line);) {
        Object line = fields(loads(text_line));
        const Value program = object(with(with(fields(at(line, "program")), "decisionNode",
                                               text("probe-" + dumps(at(line, "strat"), false, true))),
                                          "decisionDepth", integer_value(1)));
        Object kept;
        for (auto& [k, v] : line)
            if (k != "status" && k != "objective" && k != "relaxed" && k != "reproduced" && k != "guidePoints" &&
                k != "ground" && k != "positions" && k != "blocks")
                kept.emplace_back(k, v);
        try {
            const Value result = solve_program(scene, program, options, seconds);
            if (const char* dump = std::getenv("FRAME_FACTS_RESULTS"))
                std::ofstream(std::string(dump) + "-" + dumps(at(line, "strat"), false, true) + ".json") << dumps(result, false, true);
            const Object& r = fields(result);
            kept.emplace_back("status", at(r, "status"));
            const Value& repair = get_or_null(r, "repairState");
            const Value accepted = is_truthy(repair) ? get_or_null(fields(repair), "acceptedResult") : kNull;
            const Value best = is_truthy(accepted) ? get_or_null(fields(accepted), "best") : kNull;
            if (is_truthy(best)) {
                kept.emplace_back("objective", get_or_null(fields(at(fields(best), "candidate")), "objective"));
                for (auto& field : witness_facts(scene, fields(best))) kept.push_back(std::move(field));
            }
        } catch (const std::exception& error) {
            kept.emplace_back("status", text(std::string("error: ") + error.what()));
        }
        out << dumps(object(std::move(kept)), false, true) << '\n';
        out.flush();
    }
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    const std::string command = argc > 1 ? argv[1] : "";
    if (command == "tight" && argc == 4) return tight(argv[2], argv[3]);
    if (command == "choices" && argc == 3) return choices(argv[2]);
    if (command == "moves" && (argc == 4 || argc == 5)) return moves(argv[2], argv[3], argc == 5 ? argv[4] : "");
    if (command == "moves" && argc == 7) return moves(argv[2], argv[3], argv[4], argv[5], std::stod(argv[6]));
    if (command == "solve" && argc == 6) return solve(argv[2], argv[3], argv[4], std::stod(argv[5]));
    if (command == "sequence" && argc == 6) return sequence(argv[2], argv[3], argv[4], std::stod(argv[5]));
    if (command == "expand" && argc == 6) return expand(argv[2], argv[3], argv[4], argv[5]);
    if (command == "probe" && argc == 11)
        return probe(argv[2], argv[3], argv[4], argv[5], argv[6], argv[7], std::stoll(argv[8]), std::stoul(argv[9]),
                     std::stod(argv[10]));
    std::cerr << "usage: frame_facts tight REPORT OUT | moves REPORT OUT [RECORDS [SOLVE_STATES SECONDS]] | choices CASE | probe CASE ENTRY SET TAKEOFF TARGET OUT MAX_HELD LIMIT SECONDS | sequence CASE MOVES OUT SECONDS | expand CASE SEQUENCES ROUTE OUT | solve CASE PROBES OUT SECONDS\n";
    return 2;
}
