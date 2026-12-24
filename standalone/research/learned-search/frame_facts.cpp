// Facts about frames read off saved solves, for the learned-search prototype.
// Stale: it no longer builds against the current native core (ProgramProof and GateAnalysis fields, the removed
// truncate_program), not maintained.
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
// frame_facts probe and solve: candidate held strats for one frame, each solved once (see probe below).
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
#include "pkc/frame/natural_jump.hpp"
#include "pkc/frame/sweep.hpp"
#include "pkc/io/store.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/movement/settings.hpp"
#include "pkc/program.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/spatial/cells.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/application.hpp"
#include "pkc/search/dfs_state.hpp"
#include "pkc/search/repair.hpp"
#include "pkc/validation/numerical.hpp"
#include "codec.hpp"
#include "envelopes_internal.hpp"
#include "frame/records.hpp"
#include "numerics/records.hpp"
#include "program_records.hpp"
#include "schema.hpp"
#include "screen_records.hpp"
#include "search/anchors/policy_internal.hpp"
#include "search/application_internal.hpp"
#include "search/event_records.hpp"
#include "search/result_records.hpp"
#include "value_ops.hpp"

using namespace pkc;

namespace {

using frame::Point;

// The centre of a top face: its cover's point nearest the centre of the cover's bounding box.
pkc::GuidePoint face_centre(const Face& face) {
    std::vector<NumBox> cover;
    for (const Rect& c : face.cover) cover.push_back({c[0], face.plane, c[1], c[2], face.plane, c[3]});
    NumBox box = cover.at(0);
    for (const NumBox& b : cover)
        for (std::size_t k = 0; k < 3; ++k) {
            box[k] = std::min(box[k], b[k]);
            box[k + 3] = std::max(box[k + 3], b[k + 3]);
        }
    return nearest(cover, {(box[0] + box[3]) / 2, face.plane, (box[2] + box[5]) / 2});
}

template <class T>
Value encoded(const T& value) {
    return codec::encode(value);
}

template <class E>
Value name_of(E value) {
    return text(std::string(codec::enum_name(value)));
}

// The facts of one witness: whether its rebuilt problem reproduces it, its guide points and ground contacts.
Object witness_facts(const Scene& scene, const SceneGeometry& geometry, const RouteBest& witness) {
    Object out;
    const WitnessProblem rebuilt = witness_problem(scene, witness);
    if (!rebuilt.problem) {
        out.emplace_back("reproduced", boolean(false));
        out.emplace_back("reason", text("vertical_replay"));
        return out;
    }
    const Problem& problem = *rebuilt.problem;
    const Candidate& candidate = witness.candidate;
    // A relaxed witness replays its own acceleration vectors, as the independent replay does.
    const bool relaxed = candidate.model == CandidateModel::relaxed_disk;
    const Candidate replay =
        relaxed ? validate_controls(problem, candidate.controls.value()) : validate(problem, candidate.yaw);
    out.emplace_back("relaxed", boolean(relaxed));
    out.emplace_back("reproduced", boolean(replay.positions == candidate.positions));
    out.emplace_back("guidePoints", encoded(frame::guide_points(scene, geometry, rebuilt.route, problem)));
    out.emplace_back("tightPoints", encoded(frame::tight_guide_points(scene, geometry, rebuilt.route, problem, replay,
                                                                      candidate.y.value())));
    out.emplace_back("ground", encoded(frame::ground_contacts(rebuilt.route)));
    out.emplace_back("positions", encoded(replay.positions));
    Array blocks;
    for (const RouteFace& f : rebuilt.route.faces) blocks.push_back(text(f.id));
    out.emplace_back("blocks", array(std::move(blocks)));
    return out;
}

Value decision_node(const Program& program) {
    const auto& node = program.notes.decision_node;
    return node && *node ? text(**node) : kNull;
}

Value tight_record(const Scene& scene, const SceneGeometry& geometry, std::int64_t frame, const Record& record) {
    Object out{{"frame", integer_value(frame)}, {"record", text(record.id)},
               {"arrival", record.arrival ? integer_value(*record.arrival) : kNull},
               {"ticks", integer_value(record.ticks)}, {"node", decision_node(*record.program)}};
    for (auto& field : witness_facts(scene, geometry, *record.witness)) out.push_back(std::move(field));
    return object(std::move(out));
}

// The saved search's DFS state in a report.
DfsState saved_dfs(const Value& report) {
    return dfs_state_from_value(at(fields(at(fields(at(fields(report), "result")), "searchState")), "dfs"));
}

// The scene the saved search solved (its task's).
Scene saved_scene(const Value& report) {
    return scene_from_value(at(fields(at(fields(at(fields(report), "result")), "task")), "scene"));
}

int tight(const std::string& report_path, const std::string& out_path) {
    const Value report = read_report(report_path);
    const Scene scene = saved_scene(report);
    const SceneGeometry& geometry = scene_geometry(scene);
    const DfsState dfs = saved_dfs(report);
    std::ofstream out(out_path);
    int written = 0, failed = 0;
    for (const auto& frame : dfs.frames) {
        for (const auto& record : frame->records) {
            if (record->status != NumericalStatus::feasible || !record->witness) continue;
            try {
                out << dumps(tight_record(scene, geometry, frame->id, *record), false, true) << '\n';
                ++written;
            } catch (const std::exception& error) {
                std::cerr << record->id << ": " << error.what() << '\n';
                ++failed;
            }
        }
    }
    std::cerr << written << " records, " << failed << " failed\n";
    return failed == 0 ? 0 : 1;
}

// The moves a program schedules up to `ticks`, as far as the generators decide them: its jump inputs, which ticks it
// is grounded, its case events and its contact events (axis, direction, role and face). Variants of one move that
// agree on this (a step entering a face from its x- or its z+ side, a blip avoiding a wall on one side or the other)
// differ in their rows, which row_text compares.
std::string row_text(const ConstraintRow& row) {
    return std::string(codec::enum_name(row.mode)) + std::string(codec::enum_name(row.cmp)) + float_text(row.rhs) +
           "@" + std::to_string(row.t1.value()) + ":" + (row.t2 ? std::to_string(*row.t2) : "");
}

std::string move_signature(const Program& program, std::int64_t ticks) {
    const Program cut = ticks == program.profile.duration ? program : truncate_program(program, ticks);
    std::string out;
    for (bool j : cut.profile.jump) out += j ? 'J' : '-';
    out += '|';
    for (bool g : cut.profile.grounded) out += g ? 'G' : '-';
    for (const CaseEvent& e : cut.profile.case_events)
        out += "|case:" + std::string(codec::enum_name(e.movement_case)) + "@" + std::to_string(e.input);
    for (const ContactEvent& e : cut.profile.contact_events)
        out += "|contact:" + std::string(codec::enum_name(e.axis)) + std::to_string(e.direction) + ":" +
               (e.role ? std::string(codec::enum_name(*e.role)) : "") + ":" + e.face.value_or("");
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
                if (const Value* move = get(event, "moveKey"); move && !is_null(*move))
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

constexpr MovementType kGenerators[] = {MovementType::normal, MovementType::stepping, MovementType::ceiling};

GenerationContext context_at(const GenerationContext& base, const Program& program) {
    GenerationContext context = base;
    context.program = std::make_shared<const Program>(program);
    context.state = boundary_state(program);
    context.max_inputs = base.max_inputs - program.profile.duration;
    return context;
}

// Every move the core's generators build from `program` (all of them, unscreened), in generator order.
std::vector<Offered> offered_moves(const GenerationContext& base, const Program& program) {
    const GenerationContext context = context_at(base, program);
    std::vector<Offered> out;
    for (const MovementType kind : kGenerators)
        for (const MovementChoice& choice : generate_choices(kind, context))
            if (std::optional<Program> child = append_choice(program, choice))
                out.push_back({choice, std::string(codec::enum_name(kind)), std::move(*child)});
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
const Program* frame_start(const Frame& frame, const std::map<std::string, Program>& programs, const Program& initial) {
    if (!frame.parent) return &initial;
    const auto found = programs.find(frame.parent->candidate);
    return found == programs.end() ? nullptr : &found->second;
}

std::set<std::string> rows_of(const Program& program) {
    std::set<std::string> out;
    for (const ConstraintRow& row : program.profile.position_constraints) out.insert(row_text(row));
    return out;
}

// The generation context at the scene's initial state.
GenerationContext initial_context(const Scene& scene) {
    GenerationContext base;
    base.scene = std::make_shared<const GenerationScene>(scene);
    base.threshold = 0.;
    base.max_inputs = movement_settings(scene).domain.max_inputs;
    return base;
}

// A saved search read from its report: its scene and face table, the generation context at its initial state, its
// gate, its DFS frames and records by id, and each record's recorded program. Holds pointers into its own state, so it
// never moves.
struct SavedSearch {
    const Value report;
    const Scene scene;
    const SceneGeometry& geometry;  // the scene's own table
    GenerationContext base;
    InteractionGate gate;
    const DfsState dfs;
    const Program initial;
    std::map<std::string, Program> programs;
    std::map<std::int64_t, const Frame*> frame_by_id;
    std::map<std::string, std::pair<const Frame*, const Record*>> record_by_id;  // id -> (frame, record)

    explicit SavedSearch(const std::string& report_path)
        : report(read_report(report_path)),
          scene(saved_scene(report)),
          geometry(scene_geometry(scene)),
          base(initial_context(scene)),
          gate(scene),
          dfs(saved_dfs(report)),
          initial(empty_program(scene.initial, 0.)) {
        for (const auto& frame : dfs.frames) {
            frame_by_id.emplace(frame->id, frame.get());
            for (const auto& record : frame->records) {
                record_by_id.emplace(record->id, std::make_pair(frame.get(), record.get()));
                if (record->program) programs.emplace(record->id, *record->program);
            }
        }
    }
    SavedSearch(const SavedSearch&) = delete;
    SavedSearch& operator=(const SavedSearch&) = delete;

    // A frame's anchor guide point [x, z], nullopt when it has none.
    static std::optional<Point> anchor_point(const Frame& frame) {
        if (!frame.guide) return std::nullopt;
        return Point{frame.guide->target[0], frame.guide->target[2]};
    }

    // A record's contact guide points: those of its witness's route, past the last one `beyond`; nullopt when the
    // witness's vertical schedule does not rebuild.
    std::optional<std::vector<frame::ContactGuide>> contact_guides_of(const Record& record, const Point& beyond) const {
        const WitnessProblem rebuilt = witness_problem(scene, *record.witness);
        if (!rebuilt.problem) return std::nullopt;
        return frame::contact_guides(rebuilt.route, beyond);
    }

    // The route chain of each final record: its records from the first frame's to the final, following each frame's
    // parent {frame, candidate}.
    std::vector<std::vector<std::string>> chains(const std::vector<std::string>& finals) const {
        std::vector<std::vector<std::string>> out;
        for (const std::string& final_id : finals) {
            std::vector<std::string> chain;
            const Frame* frame = record_by_id.at(final_id).first;
            for (std::string id = final_id;;) {
                chain.push_back(id);
                if (!frame->parent) break;
                id = frame->parent->candidate;
                frame = frame_by_id.at(frame->parent->frame);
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

// The search's sound screen on a program: the reason it proves the program impossible, or null.
Value screen_reason(InteractionGate& gate, const Program& program) {
    const std::optional<ProgramProof> proof = gate.check_program(std::make_shared<const Program>(program), std::nullopt).first;
    return proof ? name_of(proof->reason) : kNull;
}

int moves(const std::string& report_path, const std::string& out_path, const std::string& records_path = "") {
    const std::optional<RecordedFates> recorded =
        records_path.empty() ? std::nullopt : std::optional<RecordedFates>(RecordedFates(records_path));
    SavedSearch search(report_path);
    const GenerationContext& base = search.base;
    InteractionGate& gate = search.gate;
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
    for (const auto& frame : search.dfs.frames) {
        const std::int64_t frame_id = frame->id;
        const Program* start_program = frame_start(*frame, record_programs, initial);
        if (!start_program) continue;
        const Program& start = *start_program;
        // What the search solved in this frame (feasible nodes and arrivals): a move one of them contains was tried.
        struct Solved {
            Program program;
            std::string jumps;
            std::set<std::string> rows;
        };
        std::vector<Solved> solved;
        auto add_solved = [&](const Program& program) {
            Solved s{program, "", rows_of(program)};
            for (bool j : s.program.profile.jump) s.jumps += j ? 'J' : '-';
            solved.push_back(std::move(s));
        };
        const Continuation* continuation = frame->generation.continuation();
        if (continuation && continuation->nodes)
            for (const auto& [node_id, node] : continuation->nodes->items)
                if (node.program) add_solved(*node.program);
        for (const auto& record : frame->records)
            if (record->status == NumericalStatus::feasible) add_solved(*record->program);
        // The search's saved exclusions in this frame, by the id it gives them (the child's program key):
        // the screened and relaxed-infeasible candidates it checked, with the reason.
        std::map<std::string, Value> excluded;
        if (continuation)
            for (const FrontierExclusion& exclusion : continuation->exclusions)
                if (!exclusion.id.empty())
                    excluded.emplace(exclusion.id, get_or_null(fields(encoded(exclusion.proof)), "reason"));
        auto saved_exclusion = [&](const Program& child) {
            const auto found = excluded.find(program_key(child));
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
        for (const auto& record : frame->records) {
            if (record->status != NumericalStatus::feasible) continue;
            const std::string& id = record->id;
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
                for (Offered& offer : offered_moves(base, program)) {
                    const auto index = static_cast<std::int64_t>(children.size());
                    if (fresh)
                        state.moves.push_back(object({{"move", text(frame::describe(offer.choice))},
                                                      {"generator", text(offer.generator)},
                                                      {"screen", screen_reason(gate, offer.child)},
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
// that starts a stay, consecutive ticks on the same kind and face, at or after `landing`. A floor's region rows start
// the state before the landing (contact_region_rows), so the jump's own stay starts before `landing` and is skipped
// whole. Null when none follows.
const frame::ContactGuide* next_contact(const std::vector<frame::ContactGuide>& guides, std::int64_t landing) {
    const frame::ContactGuide* previous = nullptr;
    for (const frame::ContactGuide& guide : guides) {
        const bool continues = previous && guide.tick == previous->tick + 1 && guide.kind == previous->kind &&
                               guide.face == previous->face;
        if (!continues && guide.tick >= landing) return &guide;
        previous = &guide;
    }
    return nullptr;
}

// The scene check of the search's repair (as replay_witness runs it), for the sweeps.
struct SceneHooks {
    Compiler compiler{false};
    SolveHooks hooks = compiler.hooks();
};

struct MoveCounts {
    int unanalyzed = 0, swept = 0;
};

// A state's path up to its decision (positions, velocities, each [x, z] per tick); none when the moves are not swept.
struct Path {
    const std::vector<Point>* positions = nullptr;
    const std::vector<Point>* velocities = nullptr;
};

// A jump's natural-jump facts: natural_jump's fields without its positions and velocities.
Object aimed_facts(const frame::NaturalJump& jump) {
    Object out = fields(encoded(jump));
    out.erase(std::remove_if(out.begin(), out.end(),
                             [](const auto& e) { return e.first == "positions" || e.first == "velocities"; }),
              out.end());
    return out;
}

// Every move offered at the decision state at `tick` (`start`): its description, generator, the search's screen
// reason, airtime and, for a jump, `natural`: its natural jump toward `anchor` (the frame's anchor guide point) with
// its rows, and `contact`: toward the first contact guide point after its own landing in `guides` (`anchor` when none
// follows; no `contact` without `guides`). With a `path`, each `contact` also has its sweep (frame/sweep.hpp) against
// the scene. With `momentum` (null, or {target, heldStart, leavingTick, heldMoves}), each jump also has `momentum`: the
// same toward the momentum point, with its sweep, null when the state has none.
Array state_moves(SavedSearch& search, const SceneHooks& check, const std::vector<Offered>& offers, std::int64_t tick,
                  const frame::JumpStart& start, const Point& anchor,
                  const std::vector<frame::ContactGuide>* guides, const Path& path, const Value* momentum,
                  MoveCounts& counts) {
    InteractionGate& gate = search.gate;
    Array moves;
    for (const Offered& offer : offers) {
        const Program& child = offer.child;
        Object move{{"move", text(frame::describe(offer.choice))},
                    {"generator", text(offer.generator)},
                    {"screen", screen_reason(gate, child)},
                    {"airtime", integer_value(child.profile.duration - tick)}};
        Value jump = kNull;
        if (child.profile.jump.at(static_cast<std::size_t>(tick))) {
            const auto analyzed = gate.analyzed(std::make_shared<const Program>(child));
            const std::shared_ptr<const GatePrepared>& prepared = analyzed.first;
            if (const std::shared_ptr<const GateAnalysis>& analysis = analyzed.second) {
                const Model& model = analysis->model;
                Model coefficients;
                coefficients.magnitude.assign(model.magnitude.begin() + tick, model.magnitude.end());
                coefficients.friction.assign(model.friction.begin() + tick, model.friction.end());
                // The move's own rows: the program's single-tick X/Z rows after the decision (its landing and contact
                // regions among them; the parent's end at `tick`).
                std::vector<ConstraintRow> rows;
                Array names;
                for (const ConstraintRow& wall : model.walls) {
                    if ((wall.mode != ConstraintMode::x && wall.mode != ConstraintMode::z) || wall.t2 ||
                        wall.t1.value() <= tick)
                        continue;
                    ConstraintRow row = wall;
                    row.t1 = *wall.t1 - tick;
                    rows.push_back(std::move(row));
                    names.push_back(wall.name ? text(*wall.name) : kNull);
                }
                auto aimed = [&](const Point& at_point) {
                    return aimed_facts(frame::natural_jump(start, coefficients, at_point, rows));
                };
                // The sweep toward `point` (frame/sweep.hpp) against the scene: the path up to the decision, then the
                // turned jump, checked as the search's repair checks a candidate. Something the jump hits between the
                // decision and its landing is in its way; a failure without a hit (a landing off its block) is only
                // noted.
                auto swept = [&](const Point& point) {
                    const Plan& plan = prepared->result.plan;
                    const VerticalCheck& vertical = prepared->result.vertical;
                    const std::vector<double>& ys = vertical.y;
                    const std::int64_t landing = child.profile.duration;
                    auto hit = [&](const frame::NaturalJump& turned) -> std::optional<frame::SweepHit> {
                        Candidate candidate;
                        candidate.positions.assign(path.positions->begin(), path.positions->begin() + tick + 1);
                        candidate.velocity.assign(path.velocities->begin(), path.velocities->begin() + tick + 1);
                        candidate.positions.insert(candidate.positions.end(), turned.positions.begin() + 1,
                                                   turned.positions.end());
                        candidate.velocity.insert(candidate.velocity.end(), turned.velocities.begin() + 1,
                                                  turned.velocities.end());
                        candidate.friction = model.friction;
                        const SceneCheck checked = check_geometry(search.geometry, search.scene.collision_scene.value(),
                                                                  plan, candidate, vertical, check.hooks, INFINITY);
                        if (checked.feasible) return std::nullopt;
                        const std::int64_t t = checked.tick.value_or(-1);
                        frame::SweepHit out;
                        out.reason = checked.reason ? std::string(codec::enum_name(*checked.reason)) : "";
                        if (!checked.face || t < tick || t >= landing) return out;
                        const Face& face = search.geometry.face(*checked.face);
                        const auto rectangle = static_cast<std::size_t>(checked.rectangle.value());
                        // The landing move clipping a floor at the landing's height is a landing off its edge (fit
                        // measures it), not something in the way: a side face whose cover rectangle tops out there.
                        if (t == landing - 1 && face.axis != 1 &&
                            std::fabs(side_extent(face, rectangle)[1] - ys.at(static_cast<std::size_t>(landing))) < 1e-6) {
                            out.reason = "landing_floor_side";
                            return out;
                        }
                        out.face = checked.face;
                        out.rectangle = checked.rectangle;
                        out.tick = t - tick;
                        out.axis = checked.axis;
                        out.corners = frame::face_corners(face, {rectangle});
                        return out;
                    };
                    ++counts.swept;
                    return encoded(frame::sweep(start, coefficients, point, rows, hit));
                };
                Object natural_jump = aimed(anchor);
                natural_jump.emplace_back("rows", array(std::move(names)));
                jump = object(std::move(natural_jump));
                // Toward the first contact guide point after this jump's own landing.
                if (guides) {
                    const frame::ContactGuide* next = next_contact(*guides, child.profile.duration);
                    const Point point = next ? next->point : anchor;
                    Object contact = aimed(point);
                    contact.emplace_back("target", encoded(point));
                    contact.emplace_back("targetKind", next ? name_of(next->kind) : text("beyond"));
                    if (path.positions) contact.emplace_back("sweep", swept(point));
                    move.emplace_back("contact", object(std::move(contact)));
                }
                // Toward the momentum point of the held strat the route enters next.
                if (momentum) {
                    Value toward_momentum = kNull;
                    if (!is_null(*momentum)) {
                        const Array& target = items(at(fields(*momentum), "target"));
                        const Point point{number(target.at(0), "momentum target"), number(target.at(1), "momentum target")};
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

// A witness's state at `tick`.
frame::JumpStart state_at(const Candidate& candidate, std::int64_t tick) {
    const auto t = static_cast<std::size_t>(tick);
    return {candidate.positions.at(t), candidate.velocity.at(t)};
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
    using Guides = std::optional<std::vector<frame::ContactGuide>>;
    // The final records' chains: each record on one takes its final's guides (the first final's when on two).
    std::map<std::string, Guides> chain_guides;
    const std::vector<std::vector<std::string>> chains = search.chains(finals);
    for (std::size_t c = 0; c < chains.size(); ++c) {
        const auto [final_frame, final_record] = search.record_by_id.at(finals[c]);
        const Guides guides = search.contact_guides_of(*final_record, SavedSearch::anchor_point(*final_frame).value());
        for (const std::string& id : chains[c]) chain_guides.emplace(id, guides);
    }
    const SceneHooks check;
    MoveCounts counts;
    std::ofstream out(out_path);
    int states = 0, unmatched = 0, unguided = 0;
    for (const auto& frame : search.dfs.frames) {
        const Program* start = frame_start(*frame, search.programs, search.initial);
        const std::optional<Point> target = SavedSearch::anchor_point(*frame);
        if (!start || !target) continue;
        for (const auto& record : frame->records) {
            if (record->status != NumericalStatus::feasible || !record->witness) continue;
            const std::string& record_id = record->id;
            const Candidate& witness = record->witness->candidate;
            const auto on_chain = chain_guides.find(record_id);
            const Guides guides =
                on_chain != chain_guides.end() ? on_chain->second : search.contact_guides_of(*record, *target);
            if (!guides) ++unguided;
            const bool walked = walk_arrival(search.base, *start, search.programs.at(record_id), [&](const Program& program,
                                                                                               const std::vector<Offered>& offers,
                                                                                               const std::vector<std::size_t>& taken) {
                const std::int64_t tick = program.profile.duration;
                const frame::JumpStart state_start = state_at(witness, tick);
                const Path path = on_chain != chain_guides.end() ? Path{&witness.positions, &witness.velocity} : Path{};
                Array moves = state_moves(search, check, offers, tick, state_start, *target, guides ? &*guides : nullptr,
                                          path, nullptr, counts);
                Array taken_moves;
                for (std::size_t i : taken) taken_moves.push_back(integer_value(static_cast<std::int64_t>(i)));
                out << dumps(object({{"frame", integer_value(frame->id)}, {"tick", integer_value(tick)},
                                     {"record", text(record_id)}, {"target", encoded(*target)},
                                     {"start", encoded(state_start)}, {"taken", array(std::move(taken_moves))},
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

// A decision state on a route chain: the moves offered there, those the route takes, and its start's source.
struct RouteState {
    const Frame* frame;
    std::string record;
    std::int64_t tick;
    std::vector<Offered> offers;
    std::vector<std::size_t> taken;
    std::optional<Candidate> candidate;  // the witness the start is read from; absent when a solve has none
    Object facts;                        // source, and for a solve its status, seconds, objective and value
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

// The program checked as a decision node of `node` at depth 1, for solve_program.
Program as_node(Program program, const std::string& node) {
    program.notes.decision_node = std::optional<std::string>{node};
    program.notes.decision_depth = 1;
    return program;
}

// A program solve's witness, absent when it has none.
const RouteBest* solved_witness(const ProgramSolve& solved) {
    const auto& repair = solved.repair_state;
    return repair && repair->accepted_result && repair->accepted_result->best ? &*repair->accepted_result->best : nullptr;
}

// frame_facts loop REPORT OUT SECONDS FINAL...: the route solved one jump at a time. Along the chain of each final
// record (FINALS, as `natural` takes them; a record on two chains belongs to the first), each decision state's start:
// the initial state at tick 0, the parent record's witness at a later frame's first state (the search's arrival solve,
// which keeps the search's own objective), and elsewhere a solve of the route's program up to that state
// (solve_program, SECONDS) that maximizes the coast point toward the route's next contact guide point: a coast
// objective, position + A * velocity along the direction from the decision point to the guide point, A the travel share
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
    SolveCaseOptions options;
    options.worker = PKC_NUMERICS_WORKER;
    const auto clock = [] { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); };
    const SceneHooks check;
    MoveCounts counts;
    std::ofstream out(out_path);
    std::map<std::string, std::vector<RouteState>> walked;  // record -> its states (none when skipped)
    std::set<std::string> written;
    int states = 0, solves = 0, feasible = 0, unmatched = 0, skipped = 0, unguided = 0;
    const std::vector<std::vector<std::string>> chains = search.chains(finals);
    for (std::size_t c = 0; c < chains.size(); ++c) {
        const auto [final_frame, final_record] = search.record_by_id.at(finals[c]);
        const std::optional<std::vector<frame::ContactGuide>> guides =
            search.contact_guides_of(*final_record, SavedSearch::anchor_point(*final_frame).value());
        const Program& route = search.programs.at(finals[c]);
        const auto [prepared, analysis] = search.gate.analyzed(std::make_shared<const Program>(route));
        if (!guides || !analysis) {
            ++unguided;
            continue;
        }
        // The route's frictions per tick, for the coast share.
        const std::vector<double>& friction = analysis->model.friction;
        for (const std::string& record_id : chains[c]) {
            if (walked.count(record_id)) continue;
            std::vector<RouteState>& record_states = walked[record_id];
            const Frame& frame = *search.record_by_id.at(record_id).first;
            const Program* start = frame_start(frame, search.programs, search.initial);
            const std::optional<Point> target = SavedSearch::anchor_point(frame);
            if (!start || !target) {
                ++skipped;
                continue;
            }
            const bool complete = walk_arrival(search.base, *start, search.programs.at(record_id), [&](const Program& program,
                                                                                                 const std::vector<Offered>& offers,
                                                                                                 const std::vector<std::size_t>& taken) {
                const std::int64_t tick = program.profile.duration;
                std::optional<Candidate> candidate;
                Object facts;
                if (tick == start->profile.duration) {
                    // A frame's first state: the initial state (the witness's tick 0), or where the parent arrived.
                    const Record& source = *search.record_by_id.at(frame.parent ? frame.parent->candidate : record_id).second;
                    candidate = source.witness->candidate;
                    facts = {{"source", text(frame.parent ? "parent_witness" : "initial")}};
                } else {
                    // Toward the route's next stay after this state, from the centre of the face the prefix ends on.
                    const frame::ContactGuide* next = next_contact(*guides, tick + 1);
                    const Point point = next ? next->point : *target;
                    const std::int64_t until = next ? next->tick : route.profile.duration;
                    const std::string face = anchors.visits(program).back().second;
                    const pkc::GuidePoint from = face_centre(scene_geometry(search.scene).face(face));
                    const double dx = point[0] - from[0], dz = point[1] - from[2];
                    const double length = std::hypot(dx, dz);
                    std::optional<Objective> objective;
                    if (length > 1e-12) {
                        const std::vector<double> coast_friction(friction.begin() + tick, friction.begin() + until);
                        const std::size_t n = coast_friction.size();
                        objective = direction_objective(dx / length, dz / length);
                        objective->coast = travel_radii(1., std::vector<double>(n, 0.), coast_friction, 0.)[n];
                    }
                    Value status, value = kNull;
                    const double began = clock();
                    try {
                        const ProgramSolve solved =
                            solve_program(search.scene, as_node(program, "loop"), options, seconds, objective);
                        status = name_of(solved.evaluation.status);
                        if (const RouteBest* best = solved_witness(solved);
                            best && solved.evaluation.status == NodeStatus::feasible) {
                            candidate = best->candidate;
                            value = real(best->candidate.objective);
                            ++feasible;
                        }
                    } catch (const std::exception& error) {
                        status = text(std::string("error: ") + error.what());
                    }
                    ++solves;
                    facts = {{"source", text("solve")}, {"status", status}, {"seconds", real(clock() - began)},
                             {"objective", objective ? encoded(*objective) : kNull}, {"value", value}};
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
        // The route starts on the scene's start face, as the search's seed program does.
        std::optional<std::string> support = search.geometry.start_face(search.scene).name;
        for (const RouteState* state : chain_states) {
            by_tick.emplace(state->tick, state);
            if (state->taken.empty()) continue;
            const Offered& offer = state->offers.at(state->taken.front());
            const std::int64_t landing = offer.child.profile.duration;
            const bool jump = offer.child.profile.jump.at(static_cast<std::size_t>(state->tick));
            const std::optional<std::string>& onto = offer.choice.terminal_support;
            moves.push_back({state->tick, landing, jump, offer.generator == "stepping" || (jump && landing - state->tick <= 3),
                             support, onto ? onto : support, frame::describe(offer.choice)});
            if (onto) support = onto;
        }
        const std::vector<HeldStrat> strats = held_strats(moves);
        std::vector<Value> momentum_points;
        for (const HeldStrat& strat : strats) {
            const RouteMove& leaving = moves[strat.leaving];
            const auto landed = by_tick.find(leaving.landing);
            const Candidate* source = landed != by_tick.end() && landed->second->candidate ? &*landed->second->candidate
                                      : leaving.landing == route.profile.duration ? &final_record->witness->candidate
                                                                                   : nullptr;
            if (!source) {
                momentum_points.push_back(kNull);
                continue;
            }
            Array held;
            for (std::size_t k = strat.first; k < strat.leaving; ++k) held.push_back(text(moves[k].description));
            momentum_points.push_back(object({{"target", encoded(source->positions.at(static_cast<std::size_t>(strat.start)))},
                                              {"heldStart", integer_value(strat.start)},
                                              {"leavingTick", integer_value(leaving.tick)},
                                              {"heldMoves", array(std::move(held))}}));
        }
        // Each state's moves from its own start, toward the next strat's momentum point.
        for (const std::string& record_id : chains[c]) {
            if (!written.insert(record_id).second) continue;
            const Candidate& witness = search.record_by_id.at(record_id).second->witness->candidate;
            for (const RouteState& state : walked.at(record_id)) {
                const std::optional<Point> target = SavedSearch::anchor_point(*state.frame);
                Object facts = state.facts;
                Value start = kNull;
                Array moves_out, taken_out;
                if (state.candidate) {
                    const Candidate& candidate = *state.candidate;
                    const frame::JumpStart from = state_at(candidate, state.tick);
                    start = encoded(from);
                    std::size_t next = 0;
                    while (next < strats.size() && strats[next].start <= state.tick) ++next;
                    const Value& momentum = next < strats.size() ? momentum_points[next] : kNull;
                    moves_out = state_moves(search, check, state.offers, state.tick, from, *target, &*guides,
                                            Path{&candidate.positions, &candidate.velocity}, &momentum, counts);
                    for (std::size_t i : state.taken) taken_out.push_back(integer_value(static_cast<std::int64_t>(i)));
                    const frame::JumpStart theirs = state_at(witness, state.tick);
                    facts.emplace_back(
                        "shift", object({{"position", real(std::hypot(from.position[0] - theirs.position[0],
                                                                      from.position[1] - theirs.position[1]))},
                                         {"velocity", real(std::hypot(from.velocity[0] - theirs.velocity[0],
                                                                      from.velocity[1] - theirs.velocity[1]))}}));
                }
                out << dumps(object({{"frame", integer_value(state.frame->id)}, {"tick", integer_value(state.tick)},
                                     {"record", text(record_id)}, {"target", target ? encoded(*target) : kNull},
                                     {"start", start}, {"taken", array(std::move(taken_out))},
                                     {"moves", array(std::move(moves_out))}, {"loop", object(std::move(facts))}}),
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

// The obstacle sides a node solve kept in its repair state: each single-tick avoidance row ('avoidance:<face>') of its
// hit points, its queued, unresolved and incumbent branches, its accepted variants and its accepted witness, once per
// face and bound, {face, axis, cmp, rhs, corners} with the face's corners on the row's side (face_corners). The
// repair keeps a finished branch only by its key, so a side tried, solved infeasible and dropped is not among them.
Array obstacle_sides(const SceneGeometry& geometry, const RepairState& repair) {
    std::vector<const std::vector<ConstraintRow>*> sources;
    for (const HitPoint& point : repair.hit_points) sources.push_back(&point.rows);
    for (const auto* branches : {&repair.pending, &repair.unresolved})
        for (const RepairBranch& branch : *branches) sources.push_back(&branch.rows);
    if (repair.incumbent) sources.push_back(&repair.incumbent->rows);
    for (const AcceptedVariant& variant : repair.accepted_variants) sources.push_back(&variant.best.plan.walls);
    if (repair.accepted_result && repair.accepted_result->best) sources.push_back(&repair.accepted_result->best->plan.walls);
    Array out;
    std::set<std::tuple<std::string, ConstraintMode, Comparison, double>> seen;
    for (const auto* rows : sources)
        for (const ConstraintRow& row : *rows) {
            const std::string name = row.name.value_or("");
            if (name.rfind("avoidance:", 0) != 0 || row.t2 ||
                (row.mode != ConstraintMode::x && row.mode != ConstraintMode::z))
                continue;
            const std::string face = name.substr(std::string("avoidance:").size());
            if (!seen.insert({face, row.mode, row.cmp, row.rhs}).second) continue;
            const Face* found = geometry.find_face(face);
            out.push_back(object({{"face", text(face)}, {"axis", name_of(row.mode)}, {"cmp", name_of(row.cmp)},
                                  {"rhs", real(row.rhs)},
                                  {"corners", found ? encoded(frame::face_corners(*found, {}, row)) : array({})}}));
        }
    return out;
}

// frame_facts sequence CASE MOVES OUT SECONDS: builds one program from the case's initial state by the moves named in
// MOVES ('|'-separated, each as frame::describe names a choice, "grind z+ 1t onto air"), from the first choices the
// generators build with those descriptions whose programs the search's screen does not rule out (several choices
// share a description, so their variants are searched in turn), and solves it once with solve_program for SECONDS,
// writing one JSON line: the moves, the status, the witness's facts and the obstacle sides the solve kept.
// The case's scene.
Scene case_scene(const std::string& case_path) {
    std::ifstream in(case_path);
    std::stringstream text_in;
    text_in << in.rdbuf();
    return prepare_scene(at(fields(loads(text_in.str())), "request"));
}

// One program from the initial state by the moves in `wanted` (as frame::describe names them), from the first choices
// with those descriptions whose programs the search's screen does not rule out. Several choices share a description
// (a slab boost names its entry side, not the face it steps onto), so the variants are searched depth first until
// every move in turn composes and passes the screen. On failure, `deepest` is the move no variant reached past and
// `offered_there` what the generators offered there.
std::optional<Program> build_sequence(const Scene& scene, const GenerationContext& base, InteractionGate& gate,
                                      const std::vector<std::string>& wanted, std::size_t& deepest,
                                      std::set<std::string>& offered_there) {
    std::function<std::optional<Program>(const Program&, std::size_t)> build = [&](const Program& program,
                                                                                std::size_t i) -> std::optional<Program> {
        if (i == wanted.size()) return program;
        const GenerationContext context = context_at(base, program);
        std::set<std::string> offered;
        for (const MovementType kind : kGenerators)
            for (const MovementChoice& choice : generate_choices(kind, context)) {
                const std::string name = frame::describe(choice);
                offered.insert(name);
                if (name != wanted[i]) continue;
                std::optional<Program> child = append_choice(program, choice);
                // FRAME_FACTS_UNSCREENED skips the search's screen.
                if (!child || (!std::getenv("FRAME_FACTS_UNSCREENED") && !is_null(screen_reason(gate, *child)))) continue;
                if (std::optional<Program> done = build(*child, i + 1)) return done;
            }
        if (i >= deepest) deepest = i, offered_there = offered;
        return std::nullopt;
    };
    return build(empty_program(scene.initial, 0.), 0);
}

std::vector<std::string> split_moves(const std::string& moves_text) {
    std::vector<std::string> wanted;
    std::stringstream list(moves_text);
    for (std::string move; std::getline(list, move, '|');) wanted.push_back(move);
    return wanted;
}

int sequence(const std::string& case_path, const std::string& moves_text, const std::string& out_path, double seconds) {
    const Scene scene = case_scene(case_path);
    const SceneGeometry& geometry = scene_geometry(scene);
    const GenerationContext base = initial_context(scene);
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
    const std::optional<ProgramProof> screen =
        gate.check_program(std::make_shared<const Program>(program), std::nullopt).first;
    line.emplace_back("screen", screen ? encoded(*screen) : kNull);
    const double screened_at = clock();
    SolveCaseOptions options;
    options.worker = PKC_NUMERICS_WORKER;
    try {
        const ProgramSolve solved = solve_program(scene, as_node(program, "sequence"), options, seconds);
        const double solved_at = clock();
        line.emplace_back("seconds", object({{"build", real(built_at - started)}, {"screen", real(screened_at - built_at)},
                                             {"solve", real(solved_at - screened_at)}}));
        if (const char* dump = std::getenv("FRAME_FACTS_RESULTS"))
            std::ofstream(std::string(dump) + ".json")
                << dumps(object({{"status", name_of(solved.evaluation.status)},
                                 {"repairState", solved.repair_state ? to_value(*solved.repair_state) : kNull}}),
                         false, true);
        line.emplace_back("status", name_of(solved.evaluation.status));
        if (const RouteBest* best = solved_witness(solved)) {
            line.emplace_back("objective", real(best->candidate.objective));
            for (auto& field : witness_facts(scene, geometry, *best)) line.push_back(std::move(field));
        }
        if (solved.repair_state) line.emplace_back("obstacleSides", array(obstacle_sides(geometry, *solved.repair_state)));
    } catch (const std::exception& error) {
        line.emplace_back("status", text(std::string("error: ") + error.what()));
    }
    std::ofstream(out_path) << dumps(object(std::move(line)), false, true) << '\n';
    return 0;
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
            const std::array<double, 2> p{num(items(c).at(0)), num(items(c).at(1))};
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

// One program solved once as a node (solve_program, SECONDS), its status, objective, witness facts and, with
// `sides`, the obstacle sides its repair kept appended to `line`.
void solve_into(Object& line, const Scene& scene, const Program& program, const std::string& node, double seconds,
                bool sides) {
    SolveCaseOptions options;
    options.worker = PKC_NUMERICS_WORKER;
    try {
        const ProgramSolve solved = solve_program(scene, as_node(program, node), options, seconds);
        line.emplace_back("status", name_of(solved.evaluation.status));
        if (const RouteBest* best = solved_witness(solved)) {
            line.emplace_back("objective", real(best->candidate.objective));
            for (auto& field : witness_facts(scene, scene_geometry(scene), *best)) line.push_back(std::move(field));
        }
        if (sides && solved.repair_state)
            line.emplace_back("obstacleSides", array(obstacle_sides(scene_geometry(scene), *solved.repair_state)));
    } catch (const std::exception& error) {
        line.emplace_back("status", text(std::string("error: ") + error.what()));
    }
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
    const Scene scene = prepare_scene(request);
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
    const GenerationContext base = initial_context(scene);
    const Program start = empty_program(scene.initial, 0.);
    std::vector<std::pair<frame::HeldStrat, frame::HeldStrat>> strats;  // (held strat, finished on TARGET)
    // The direction of progress: from the initial position to the target block's centre.
    std::array<double, 2> progress{0., 0.};
    for (const Value& block : items(at(fields(request), "blocks")))
        if (as_text(at(fields(block), "id")) == goal.face) {
            const Array& box = items(items(at(fields(block), "boxes")).at(0));
            const Array& position = items(at(fields(at(fields(request), "initial")), "position"));
            progress = {(num(box[0]) + num(box[3])) / 2 - num(position[0]),
                        (num(box[2]) + num(box[5])) / 2 - num(position[2])};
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
    std::vector<Object> lines;
    for (std::size_t i = 0; i < strats.size(); ++i) {
        const frame::HeldStrat& strat = strats[i].second;
        Array moves;
        for (const auto& m : strat.moves) moves.push_back(text(m));
        Object line{{"strat", integer_value(static_cast<std::int64_t>(i))}, {"held", integer_value(strat.held)},
                    {"jumps", integer_value(strat.jumps)}, {"meetingSteps", integer_value(strat.meeting_steps)},
                    {"ticks", integer_value(strat.program.profile.duration)}, {"moves", array(std::move(moves))},
                    {"program", to_value(strat.program)}};
        if (i >= limit)
            line.emplace_back("status", text("unsolved"));
        else
            solve_into(line, scene, strat.program, "probe-" + std::to_string(i), seconds, true);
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
    const Scene scene = case_scene(case_path);
    std::ifstream probes(probes_path);
    std::ofstream out(out_path);
    for (std::string text_line; std::getline(probes, text_line);) {
        Object line = fields(loads(text_line));
        Object kept;
        for (auto& [k, v] : line)
            if (k != "status" && k != "objective" && k != "relaxed" && k != "reproduced" && k != "guidePoints" &&
                k != "ground" && k != "positions" && k != "blocks")
                kept.emplace_back(k, v);
        solve_into(kept, scene, program_from_value(at(line, "program")),
                   "probe-" + dumps(at(line, "strat"), false, true), seconds, false);
        out << dumps(object(std::move(kept)), false, true) << '\n';
        out.flush();
    }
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
    if (command == "probe" && argc == 11)
        return probe(argv[2], argv[3], argv[4], argv[5], argv[6], argv[7], std::stoll(argv[8]), std::stoul(argv[9]),
                     std::stod(argv[10]));
    if (command == "solve" && argc == 6) return solve(argv[2], argv[3], argv[4], std::stod(argv[5]));
    std::cerr << "usage: frame_facts tight REPORT OUT | moves REPORT OUT [RECORDS] | natural REPORT OUT [FINAL...] | "
                 "loop REPORT OUT SECONDS FINAL... | sequence CASE MOVES OUT SECONDS | "
                 "probe CASE ENTRY SET TAKEOFF TARGET OUT MAX_HELD LIMIT SECONDS | solve CASE PROBES OUT SECONDS\n";
    return 2;
}
