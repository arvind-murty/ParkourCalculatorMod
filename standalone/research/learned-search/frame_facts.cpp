// Facts about frames read off saved solves, for the learned-search prototype.
//
// frame_facts tight REPORT OUT: one JSON line per feasible record with a witness: its problem rebuilt from the
// witness as the independent replay rebuilds it, whether replaying the witness facings on it reproduces the witness
// positions exactly, and its guide points (pkc/frame/guide_points.hpp).
#include <cmath>
#include <fstream>
#include <iostream>
#include <string>

#include "pkc/canonical.hpp"
#include "pkc/frame/guide_points.hpp"
#include "pkc/io/store.hpp"
#include "pkc/scene/normalize.hpp"
#include "pkc/search/application.hpp"
#include "pkc/validation/numerical.hpp"
#include "schema.hpp"
#include "value_ops.hpp"

using namespace pkc;

namespace {

Value tight_record(const Value& scene, const Value& frame, const Object& record) {
    const Object& witness = fields(at(record, "witness"));
    Object out{{"frame", frame}, {"record", at(record, "id")}, {"arrival", at(record, "arrival")},
               {"ticks", at(record, "ticks")}, {"node", at(fields(at(record, "program")), "decisionNode")}};
    const Value rebuilt_value = witness_problem(scene, object(witness));
    const Object& rebuilt = fields(rebuilt_value);
    if (is_null(at(rebuilt, "problem"))) {
        out.emplace_back("reproduced", boolean(false));
        out.emplace_back("reason", text("vertical_replay"));
        return object(std::move(out));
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

}  // namespace

int main(int argc, char** argv) {
    const std::string command = argc > 1 ? argv[1] : "";
    if (command == "tight" && argc == 4) return tight(argv[2], argv[3]);
    std::cerr << "usage: frame_facts tight REPORT OUT\n";
    return 2;
}
