// pkc_solve: one task through the solve entry (search/application.hpp), with the search --search names (forward unless
// it says backward, which takes none of the options below). The report is a checkpoint store at --output;
// --resume continues from a report saved with --save-progress (io/store.hpp read_report); --records writes the search
// records (io/search_records.hpp), appending to them on --resume, and --debug adds the debug events (pkc/debug.hpp) to
// them.
#include <atomic>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "../value_ops.hpp"
#include "../search/application_records.hpp"
#include "executable.hpp"
#include "pkc/canonical.hpp"
#include "pkc/search/application.hpp"

namespace {

std::atomic<bool> cancel{false};

extern "C" void on_signal(int) { cancel = true; }

int usage(const std::string& message) {
    std::cerr << "usage: pkc_solve --input CASE.json --output REPORT.json.gz [--resume REPORT] [--save-progress] "
                 "[--seconds S] [--max-solver-calls N] [--records RECORDS.jsonl [--debug]]\n"
                 "       pkc_solve --search backward --input CASE.json --output REPORT.json.gz [--seconds S] "
                 "[--max-solver-calls N] [--no-wall-hits] [--no-weaker-presses]\n"
              << message << "\n";
    return 2;
}

}  // namespace

int main(int argc, char** argv) {
    std::optional<std::string> input, output, resume, records;
    pkc::SolveCaseOptions options;
    const std::vector<std::string> args(argv + 1, argv + argc);
    for (std::size_t i = 0; i < args.size(); ++i) {
        const std::string& arg = args[i];
        const auto next = [&]() -> std::optional<std::string> {
            if (i + 1 >= args.size()) return std::nullopt;
            return args[++i];
        };
        if (arg == "--input") {
            input = next();
        } else if (arg == "--output") {
            output = next();
        } else if (arg == "--search") {
            const std::string search = next().value_or("");
            if (search != "forward" && search != "backward") return usage("--search is forward or backward");
            options.search = search == "backward" ? pkc::SearchDirection::backward : pkc::SearchDirection::forward;
        } else if (arg == "--no-wall-hits") {
            options.wall_hits = false;
        } else if (arg == "--no-weaker-presses") {
            options.weaker_presses = false;
        } else if (arg == "--save-progress") {
            options.save_progress = true;
        } else if (arg == "--seconds") {
            const auto v = next();
            if (!v) return usage("--seconds needs a value");
            options.seconds = std::stod(*v);
        } else if (arg == "--max-solver-calls") {
            const auto v = next();
            if (!v) return usage("--max-solver-calls needs a value");
            options.max_solver_calls = std::stoll(*v);
        } else if (arg == "--resume") {
            resume = next();
            if (!resume) return usage("--resume needs a value");
        } else if (arg == "--records") {
            records = next();
            if (!records) return usage("--records needs a value");
        } else if (arg == "--debug") {
            options.debug = true;
        } else {
            return usage("unknown argument " + arg);
        }
    }
    if (!input || !output) return usage("--input and --output are required");
    if (options.search == pkc::SearchDirection::backward && (options.save_progress || resume || records || options.debug))
        return usage("--search backward takes no --resume, --save-progress, --records or --debug");
    if (!options.wall_hits && options.search != pkc::SearchDirection::backward) return usage("--no-wall-hits needs --search backward");
    if (!options.weaker_presses && options.search != pkc::SearchDirection::backward) return usage("--no-weaker-presses needs --search backward");
    if (options.debug && !records) return usage("--debug writes into the search records: it needs --records");
    std::ifstream in(*input, std::ios::binary);
    if (!in) return usage("cannot read " + *input);
    std::stringstream text;
    text << in.rdbuf();
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);
    try {
        const pkc::Value fixture = pkc::loads(text.str());
        if (resume) {
            const pkc::Value prior = pkc::read_report(*resume);
            const pkc::Value* resumable = pkc::is_object(prior) ? pkc::get(pkc::fields(prior), "resumable") : nullptr;
            if (resumable && !pkc::is_truthy(*resumable))
                return usage("This report was saved without --save-progress and cannot be resumed");
            const pkc::Value* result = pkc::is_object(prior) ? pkc::get(pkc::fields(prior), "result") : nullptr;
            const pkc::Value* state =
                result && pkc::is_object(*result) ? pkc::get(pkc::fields(*result), "searchState") : nullptr;
            if (!state || !pkc::is_truthy(*state))
                state = pkc::is_object(prior) ? pkc::get(pkc::fields(prior), "searchState") : nullptr;
            if (!state || !pkc::is_truthy(*state)) return usage("Resume report has no saved automatic search state");
            options.load_resume_state = [saved = *state] {
                return pkc::codec::from_value<pkc::EventSearchState>(saved, "state");
            };
        }
        if (records) options.records = std::make_shared<pkc::SearchRecords>(*records, resume.has_value());
        options.worker = pkc::worker_beside(argv[0]);
        options.cancelled = [] { return cancel.load(); };
        const auto store = std::make_shared<pkc::CheckpointStore>(*output);
        options.make_saver = pkc::search_saver_factory(
            store, pkc::object({{"fixture", fixture}, {"bridge", pkc::object({{"bridge", pkc::text("native")}})}}));
        const pkc::SolvedCase solved = pkc::solve_case(fixture, options);
        store->close();
        const pkc::Object& r = pkc::fields(solved.result);
        const pkc::Value& best = pkc::at(r, "best");
        const pkc::Value& generation = pkc::get_or_null(r, "routeGeneration");
        const pkc::Value* routes = pkc::is_null(generation) ? nullptr : pkc::get(pkc::fields(generation), "routes");
        const pkc::Value summary = pkc::object(
            {{"status", pkc::at(r, "status")},
             {"termination", pkc::at(r, "termination")},
             {"work", pkc::at(r, "work")},
             {"routes", routes ? *routes : pkc::integer_value(0)},
             {"ticks", pkc::is_null(best) ? pkc::kNull : pkc::at(pkc::fields(pkc::at(pkc::fields(best), "plan")), "ticks")},
             {"objective",
              pkc::is_null(best) ? pkc::kNull : pkc::at(pkc::fields(pkc::at(pkc::fields(best), "candidate")), "objective")},
             {"validation", solved.validation}});
        std::cout << pkc::dumps(summary, false, false) << std::endl;
    } catch (const std::exception& error) {
        std::cerr << "pkc_solve: " << error.what() << "\n";
        return 1;
    }
    return cancel ? 130 : 0;
}
