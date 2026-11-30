// Facts about frames read off saved solves, for the learned-search prototype.
//
// frame_facts tight REPORT OUT: one JSON line per feasible record with a witness: its problem rebuilt from the
// witness as the independent replay rebuilds it, whether replaying the witness facings on it reproduces the witness
// positions exactly, and its guide points (pkc/frame/guide_points.hpp).
//
// frame_facts probe: candidate strats for one frame, each solved once (see probe below).
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <map>
#include <set>
#include <sstream>
#include <fstream>
#include <iostream>
#include <string>

#include "pkc/canonical.hpp"
#include "pkc/frame/guide_points.hpp"
#include "pkc/frame/held_strats.hpp"
#include "pkc/io/store.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/movement/settings.hpp"
#include "pkc/program.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/spatial/surfaces.hpp"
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

// frame_facts probe CASE ENTRY SET TAKEOFF TARGET OUT MAX_HELD LIMIT SECONDS: the held strats over the held SET (comma
// list of generator face names) from the case's initial state, entering on ENTRY ("move:face" or "face") and ending on
// TAKEOFF (pkc/frame/held_strats.hpp), each followed by every way to land on TARGET ("-": none), in held strat order;
// one JSON line each. The first LIMIT are each solved once as the anchor search solves a
// node (solve_program, SECONDS each), with their witness's guide points.
int probe(const std::string& case_path, const std::string& entry_text, const std::string& set_text,
          const std::string& takeoff, const std::string& target, const std::string& out_path, std::int64_t max_held,
          std::size_t limit, double seconds) {
    std::ifstream in(case_path);
    std::stringstream text_in;
    text_in << in.rdbuf();
    const Value scene = prepare_scene(at(fields(loads(text_in.str())), "request"));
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
    // The search's interaction gate: its reachability screens prune the generators' choices and the appended programs.
    InteractionGate gate(scene);
    GenerationContext base;
    base.gate = &gate;
    base.scene = std::make_shared<const GenerationScene>(scene);
    base.threshold = Num{0., false};
    base.max_inputs = as_int(at(fields(movement_settings(scene)), "maxInputs"));
    const Program start = program_from_value(empty_program(at(fields(scene), "initial"), 0.));
    std::vector<frame::HeldStrat> strats;
    for (const frame::HeldStrat& held : frame::held_strats(base, start, held_face(entry_text), faces, takeoff, max_held)) {
        if (target == "-") {  // the held strats alone
            strats.push_back(held);
            continue;
        }
        for (frame::HeldStrat finished : frame::landings(base, held, goal.face, goal.entry))
            strats.push_back(std::move(finished));
    }
    std::cerr << strats.size() << " strats\n";
    SolveCaseOptions options;
    options.worker = PKC_NUMERICS_WORKER;
    std::ofstream out(out_path);
    for (std::size_t i = 0; i < strats.size(); ++i) {
        const frame::HeldStrat& strat = strats[i];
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
            } catch (const std::exception& error) {
                line.emplace_back("status", text(std::string("error: ") + error.what()));
            }
        }
        out << dumps(object(std::move(line)), false, true) << '\n';
        out.flush();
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
    if (command == "solve" && argc == 6) return solve(argv[2], argv[3], argv[4], std::stod(argv[5]));
    if (command == "probe" && argc == 11)
        return probe(argv[2], argv[3], argv[4], argv[5], argv[6], argv[7], std::stoll(argv[8]), std::stoul(argv[9]),
                     std::stod(argv[10]));
    std::cerr << "usage: frame_facts tight REPORT OUT | choices CASE | probe CASE ENTRY SET TAKEOFF TARGET OUT MAX_HELD LIMIT SECONDS | solve CASE PROBES OUT SECONDS\n";
    return 2;
}
