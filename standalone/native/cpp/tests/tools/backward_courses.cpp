// pkc_backward_courses: the backward search on many courses, too long for the suite (docs/TESTING.md#many-courses). One line a
// course; exit code 1 when a course is wrong.
#include <algorithm>
#include <cstdio>
#include <exception>
#include <fstream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "../../src/value_ops.hpp"
#include "pkc/canonical.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/application.hpp"
#include "support/backward_checks.hpp"
#include "support/numerics.hpp"
#include "support/random_courses.hpp"

namespace {

using namespace pkc;
using namespace pkc::test;

constexpr const char* kUsage =
    "usage: pkc_backward_courses ticks  COURSE... [--solves N]                  the ticks found, as pkc_solve finds them\n"
    "       pkc_backward_courses plain  SEEDS...  [--solves N] [--strength S] [--no-wall-hits]\n"
    "                                                                          the search against itself without its shortcuts\n"
    "       pkc_backward_courses played SEEDS...  [--solves N] [--times N]      the search against N plays of random keys\n"
    "       pkc_backward_courses repair COURSE... [--times N] [--step N]        the repair against clear paths made from N other ones\n"
    "       pkc_backward_courses quick | full                                  a set of all four, the same for everybody\n"
    "--anchors, with any of them: the route has to visit the courses' anchors; else they are left out\n"
    "COURSE: a case file, or SEEDS: FIRST-LAST or one seed. For repair, seeds below 100000 are jumps past posts\n";

// What `quick` (about a minute and a half of processor time) and `full` (10 to 20) run, one check after another.
std::vector<std::vector<std::string>> set_of_all(bool full) {
    const std::string linkcraft = PKC_CASES "/linkcraft2/", real11 = PKC_CASES "/real11/extended-anchors.json";
    const std::vector<std::string> stretches{linkcraft + "209-to-280.json", linkcraft + "706-to-792.json", linkcraft + "449-to-534.json"};
    const auto with = [&](std::vector<std::string> args) {
        args.insert(args.end(), stretches.begin(), stretches.end());
        return args;
    };
    // Single seeds: 175, 215 and 100390 were wrong once, with their anchors. Whole routes fail on 95, 110, 175 and 100295 either way,
    // on 215 and 100390 only with them. Of the stretches, 706 is the one whose low blocks and ceilings show a repair without its ways
    // past those. On 100157 a path of a list begins where no player can be. With wall hits `plain` takes about six times the work, so
    // more courses are checked without. It runs out of solves on 100006 and 100007 then, `played` on the first.
    if (!full)
        return {{"plain", "95", "110", "175", "215", "100305", "100390", "0-9", "100000-100005", "100008", "100009"},
                {"plain", "--no-wall-hits", "95", "110", "175", "215", "100305", "100390", "0-9", "100000-100009"},
                {"played", "0-9", "100000-100005", "100007-100009"},
                {"repair", "0-99", "100000-100019", "100157", linkcraft + "706-to-792.json"},
                with({"ticks", real11})};
    return {{"plain", "95", "110", "175", "215", "100305", "100390", "0-59", "100000-100029"},
            {"plain", "--no-wall-hits", "110", "175", "215", "100135", "100295", "100305", "100390", "0-99", "100000-100099"},
            {"played", "0-99", "100000-100099"},
            with({"repair", "0-999", "100000-100199"}),
            with({"ticks", real11, linkcraft + "to-first-ladder.json"})};
}

struct Asked {
    std::string check;
    std::vector<int> seeds;
    std::vector<std::string> files;
    int solves = 100000, step = 1;
    std::optional<int> times;
    std::optional<double> strength;
    bool anchors = false, wall_hits = true;
};

Asked read_arguments(const std::vector<std::string>& args) {
    if (args.empty()) throw std::invalid_argument("no check named");
    Asked out;
    out.check = args.front();
    const bool random_only = out.check == "plain" || out.check == "played";
    if (out.check != "ticks" && !random_only && out.check != "repair") throw std::invalid_argument("unknown check " + out.check);
    for (std::size_t i = 1; i < args.size(); ++i) {
        const std::string& arg = args[i];
        const auto next = [&] {
            if (++i >= args.size()) throw std::invalid_argument(arg + " needs a value");
            return args[i];
        };
        if (arg == "--solves") out.solves = std::stoi(next());
        else if (arg == "--times") out.times = std::stoi(next());
        else if (arg == "--step") out.step = std::max(1, std::stoi(next()));
        else if (arg == "--strength") out.strength = std::stod(next());
        else if (arg == "--anchors") out.anchors = true;
        else if (arg == "--no-wall-hits" && out.check == "plain") out.wall_hits = false;
        else if (arg.find_first_not_of("0123456789-") == std::string::npos) {
            const std::size_t dash = arg.find('-');
            const int first = std::stoi(arg), last = dash == std::string::npos ? first : std::stoi(arg.substr(dash + 1));
            for (int seed = first; seed <= last; ++seed) out.seeds.push_back(seed);
        } else if (random_only) throw std::invalid_argument(out.check + " takes seeds, not " + arg);
        else out.files.push_back(arg);
    }
    if (out.seeds.empty() && out.files.empty()) throw std::invalid_argument("no course named");
    return out;
}

Value case_file(const std::string& path, bool anchors) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::invalid_argument("cannot read " + path);
    std::stringstream text;
    text << in.rdbuf();
    Value fixture = loads(text.str());
    return anchors ? fixture : without_anchors(fixture);
}

RandomCourse seeded(int seed, bool anchors) {
    RandomCourse course = random_course(seed);
    if (!anchors) course.anchors = {course.anchors.front(), course.anchors.back()};
    return course;
}

// Counts the courses and the wrong ones, and prints each as it is done.
struct Report {
    long courses = 0, wrong = 0, unfinished = 0;
    void line(const std::string& course, const std::string& what) {
        ++courses;
        std::printf("%s: %s\n", course.c_str(), what.c_str());
    }
};

void ticks(const Asked& asked, Report& report) {
    const auto one = [&](const std::string& name, const Value& fixture) {
        const Solved solved = solve_backward(fixture, asked.solves, worker());
        report.wrong += solved.ticks && !solved.replays, report.unfinished += !solved.finished;
        report.line(name, (solved.ticks ? std::to_string(*solved.ticks) + " ticks" : solved.finished ? "no route" : "out of solves") +
                              (solved.ticks && !solved.replays ? ", WRONG: its replay fails" : ""));
    };
    for (const int seed : asked.seeds) one(std::to_string(seed), seeded(seed, asked.anchors).fixture());
    for (const std::string& file : asked.files) one(file.substr(file.rfind('/') + 1), case_file(file, asked.anchors));
}

void plain(const Asked& asked, Report& report) {
    long faces = 0, open = 0, learned = 0;
    for (const int seed : asked.seeds) {
        const RandomCourse course = seeded(seed, asked.anchors);
        const double strength = asked.strength.value_or(course.strength);
        const Compared compared = compare_with_plain(course, strength, asked.solves, asked.wall_hits);
        faces += compared.faces, open += compared.open, learned += compared.learned;
        std::string what = !compared.finished ? "out of solves" : compared.ticks ? std::to_string(*compared.ticks) + " ticks" : "no route";
        if (compared.hits) what += ", " + std::to_string(compared.hits) + " wall hits";
        if (!compared.wrong.empty()) {
            what += ", WRONG";
            for (const std::string& wrong : compared.wrong) what += "\n    " + wrong;
        }
        report.wrong += !compared.wrong.empty(), report.unfinished += !compared.finished;
        report.line(std::to_string(seed), what);
    }
    std::printf("%ld faces on the way solved to, %ld whole routes failed, %ld times it learned which moves\n", faces, open, learned);
}

void played(const Asked& asked, Report& report) {
    long arrived = 0, as_fast = 0;
    for (const int seed : asked.seeds) {
        const Played compared = compare_with_plays(seeded(seed, asked.anchors), asked.times.value_or(20000), asked.solves);
        arrived += compared.played.has_value(), as_fast += compared.played && compared.played == compared.ticks;
        report.wrong += !compared.wrong.empty(), report.unfinished += !compared.finished;
        std::string what = !compared.finished ? "out of solves" : compared.ticks ? std::to_string(*compared.ticks) + " ticks" : "no route";
        what += compared.played ? ", played in " + std::to_string(*compared.played) : ", no play gets there";
        for (const std::string& wrong : compared.wrong) what += "\n    WRONG, " + wrong;
        report.line(std::to_string(seed), what);
    }
    std::printf("%ld courses played to the goal, %ld of them as fast as the search\n", arrived, as_fast);
}

void repair(const Asked& asked, Report& report) {
    const int times = asked.times.value_or(20);
    long tried = 0, hit = 0, passed = 0;
    const auto one = [&](const std::string& name, const Attacked& attacked) {
        tried += attacked.tried, hit += attacked.hit, passed += attacked.passed, report.wrong += !attacked.wrong.empty();
        std::string what = std::to_string(attacked.tried) + " tried, " + std::to_string(attacked.hit) + " always hit, clear paths followed past " +
                           std::to_string(attacked.passed) + " hits";
        for (const std::string& wrong : attacked.wrong) what += "\n    WRONG, " + wrong;
        report.line(name, what);
    };
    const char* const kinds[] = {"tall", "joined", "floor", "low"};
    for (const int seed : asked.seeds) {
        if (seed >= kWithCeilings) {  // every move of the course, for the steps and low ceilings posts don't have
            const RandomCourse course = seeded(seed, asked.anchors);
            const Scene scene = course.scene();
            one(std::to_string(seed), attack_moves(scene, course.faces(scene), static_cast<std::size_t>(asked.step), times));
            continue;
        }
        for (const Posts kind : kPosts)
            if (const std::optional<RandomCourse> course = random_posts(kind, seed))
                one(std::to_string(seed) + " " + kinds[static_cast<std::size_t>(kind)], attack_jumps(*course, times));
    }
    for (const std::string& file : asked.files) {
        const Value fixture = case_file(file, asked.anchors);
        const SearchTask task = prepare_search_task(fixture);
        const std::vector<std::string> anchors = build_guides(task.scene, task.goal, anchor_settings(at(fields(fixture), "anchorSearch"), task.scene)).anchors;
        one(file.substr(file.rfind('/') + 1), attack_moves(task.scene, anchors, static_cast<std::size_t>(asked.step), times));
    }
    std::printf("%ld tried, %ld always hit, clear paths followed past %ld hits\n", tried, hit, passed);
}

}  // namespace

int main(int argc, char** argv) {
    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    const std::vector<std::string> args(argv + 1, argv + argc);
    const bool anchors = args.size() == 2 && args.back() == "--anchors";
    const std::string set = args.size() == 1 || anchors ? args.front() : "";
    const bool is_set = set == "quick" || set == "full";
    std::vector<Asked> all;
    try {
        for (const auto& run : is_set ? set_of_all(set == "full") : std::vector<std::vector<std::string>>{args}) {
            all.push_back(read_arguments(run));
            if (is_set) all.back().anchors = anchors;
        }
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s%s\n", kUsage, error.what());
        return 2;
    }
    Report report;
    try {
        for (const Asked& asked : all) {
            if (all.size() > 1) std::printf("== %s%s\n", asked.check.c_str(), asked.wall_hits ? "" : " --no-wall-hits");
            if (asked.check == "ticks") ticks(asked, report);
            else if (asked.check == "plain") plain(asked, report);
            else if (asked.check == "played") played(asked, report);
            else repair(asked, report);
        }
    } catch (const std::exception& error) {
        std::fprintf(stderr, "pkc_backward_courses: %s\n", error.what());
        return 1;
    }
    std::printf("%ld courses, %ld out of solves, %ld wrong\n", report.courses, report.unfinished, report.wrong);
    return report.wrong ? 1 : 0;
}
