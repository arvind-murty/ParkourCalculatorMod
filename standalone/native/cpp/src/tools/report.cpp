// pkc_report: a saved solve report (a checkpoint store or a plain JSON report) as JSON, for tools that read reports
// without linking the core.
#include <fstream>
#include <iostream>
#include <optional>
#include <string>
#include <vector>

#include "pkc/canonical.hpp"
#include "pkc/io/store.hpp"

namespace {

int usage(const std::string& message) {
    std::cerr << "usage: pkc_report REPORT [--output REPORT.json]\n" << message << "\n";
    return 2;
}

}  // namespace

int main(int argc, char** argv) {
    std::optional<std::string> input, output;
    const std::vector<std::string> args(argv + 1, argv + argc);
    for (std::size_t i = 0; i < args.size(); ++i) {
        if (args[i] == "--output") {
            if (i + 1 >= args.size()) return usage("--output needs a value");
            output = args[++i];
        } else if (!input) {
            input = args[i];
        } else {
            return usage("unknown argument " + args[i]);
        }
    }
    if (!input) return usage("REPORT is required");
    try {
        const std::string text = pkc::dumps(pkc::read_report(*input), false, true);
        if (output) {
            std::ofstream out(*output, std::ios::binary);
            if (!(out << text)) return usage("cannot write " + *output);
        } else {
            std::cout << text << std::endl;
        }
    } catch (const std::exception& error) {
        std::cerr << "pkc_report: " << error.what() << "\n";
        return 1;
    }
    return 0;
}
