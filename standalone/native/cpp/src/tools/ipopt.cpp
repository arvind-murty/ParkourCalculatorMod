// pkc_ipopt: cli/numerical.py (parkour-ipopt) over the native numerical solver (numerics/solver.hpp), with no
// Python: one request, solved by the pkc_numerics_worker beside the executable; the result JSON at --output.
#include <atomic>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <optional>
#include <string>
#include <vector>

#include "../value_ops.hpp"
#include "executable.hpp"
#include "pkc/canonical.hpp"
#include "pkc/io/capture.hpp"
#include "pkc/io/store.hpp"
#include "pkc/numerics/solver.hpp"

namespace {

std::atomic<bool> cancel{false};

extern "C" void on_signal(int) { cancel = true; }

int usage(const std::string& message) {
    std::cerr << "usage: pkc_ipopt --input REQUEST.json --output RESULT.json [--seconds S] [--feasibility-only] "
                 "[--threshold T] [--no-recorded-walls] [--initial-solution RESULT.json] [--ladder-capture CAPTURE.json] "
                 "[--capture-start TICK]\n"
              << message << "\n";
    return 2;
}

// write_json(path, result): indented JSON and a newline, through a temporary file in the same directory.
void write_json(const std::filesystem::path& path, const pkc::Value& result) {
    if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path());
    const std::filesystem::path temporary = path.string() + ".tmp";
    try {
        {
            std::ofstream out(temporary, std::ios::binary | std::ios::trunc);
            out << pkc::dumps_indented(result, 2) << '\n';
            if (!out) throw std::filesystem::filesystem_error("cannot write", temporary, std::make_error_code(std::errc::io_error));
        }
        std::filesystem::rename(temporary, path);
    } catch (...) {
        std::error_code ignored;
        std::filesystem::remove(temporary, ignored);
        throw;
    }
}

}  // namespace

int main(int argc, char** argv) {
    std::optional<std::string> input, output, initial_solution, ladder_capture;
    std::optional<double> seconds, threshold;
    std::optional<std::int64_t> capture_start;
    bool feasibility_only = false, no_recorded_walls = false;
    const std::vector<std::string> args(argv + 1, argv + argc);
    for (std::size_t i = 0; i < args.size(); ++i) {
        const std::string& arg = args[i];
        const auto next = [&]() -> std::optional<std::string> {
            if (i + 1 >= args.size()) return std::nullopt;
            return args[++i];
        };
        std::optional<std::string> value;
        if (arg == "--feasibility-only") {
            feasibility_only = true;
        } else if (arg == "--no-recorded-walls") {
            no_recorded_walls = true;
        } else if (arg == "--python") {
            return usage("--python: the native solver runs the pkc_numerics_worker beside pkc_ipopt");
        } else if (arg == "--input" || arg == "--output" || arg == "--seconds" || arg == "--threshold" ||
                   arg == "--initial-solution" || arg == "--ladder-capture" || arg == "--capture-start") {
            value = next();
            if (!value) return usage(arg + " needs a value");
            try {
                if (arg == "--input") input = value;
                else if (arg == "--output") output = value;
                else if (arg == "--seconds") seconds = std::stod(*value);
                else if (arg == "--threshold") threshold = std::stod(*value);
                else if (arg == "--initial-solution") initial_solution = value;
                else if (arg == "--ladder-capture") ladder_capture = value;
                else capture_start = std::stoll(*value);
            } catch (const std::logic_error&) {
                return usage(arg + ": invalid value " + *value);
            }
        } else {
            return usage("unknown argument " + arg);
        }
    }
    if (!input || !output) return usage("--input and --output are required");
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);
    pkc::Value result;
    try {
        pkc::Object request = pkc::fields(pkc::read_json(*input));
        if (threshold) pkc::put(request, "threshold", pkc::real(*threshold));
        if (no_recorded_walls) pkc::put(request, "contacts", pkc::array({}));
        if (initial_solution) {
            pkc::setdefault(request, "fallbackYaw", pkc::at(request, "yaw"));
            const pkc::Value previous = pkc::read_json(*initial_solution);
            pkc::put(request, "yaw", pkc::at(pkc::fields(pkc::at(pkc::fields(previous), "candidate")), "yaw"));
        }
        pkc::Value prepared = pkc::object(request);
        if (ladder_capture)
            prepared = pkc::attach_capture(prepared, pkc::read_json(*ladder_capture), capture_start);
        else if (capture_start)
            pkc::fail("--capture-start requires --ladder-capture");
        result = pkc::solve_numerical(prepared, seconds, feasibility_only ? std::optional<bool>(true) : std::nullopt,
                                      pkc::worker_beside(argv[0]), [] { return cancel.load(); }, {});
    } catch (const std::exception& error) {
        result = pkc::object({{"version", pkc::integer_value(1)}, {"status", pkc::text("error")},
                              {"feasible", pkc::boolean(false)}, {"candidate", pkc::kNull},
                              {"error", pkc::text(error.what())}});
    }
    try {
        write_json(*output, result);
    } catch (const std::exception& error) {
        result = pkc::object({{"status", pkc::text("error")}, {"feasible", pkc::boolean(false)},
                              {"error", pkc::text(std::string("Could not write result: ") + error.what())}});
    }
    const pkc::Object& r = pkc::fields(result);
    std::cout << pkc::dumps(pkc::object({{"status", pkc::at(r, "status")}, {"feasible", pkc::at(r, "feasible")},
                                         {"error", pkc::at(r, "error")}}),
                            false, false)
              << std::endl;
    const std::string& status = pkc::as_text(pkc::at(r, "status"));
    if (status == "feasible") return 0;
    if (status == "unknown") return 2;
    if (status == "error") return 3;
    if (status == "cancelled") return 130;
    std::cerr << "pkc_ipopt: unexpected status " << status << "\n";
    return 1;
}
