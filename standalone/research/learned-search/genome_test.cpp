// A genome rebuilds its Launchpad map block for block, and each distractor lands where its kind says.
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>

#include "genome.hpp"
#include "pkc/canonical.hpp"
#include "value_ops.hpp"

using namespace learned_search;

namespace {

bool expect(bool condition, const std::string& what) {
    std::cout << (condition ? "ok   " : "FAIL ") << what << '\n';
    return condition;
}

bool near(double a, double b) { return std::abs(a - b) < 1e-9; }

bool overlaps(const Box& a, const Box& b) {
    return a.x0 < b.x1 && b.x0 < a.x1 && a.z0 < b.z1 && b.z0 < a.z1 && a.y0 < b.y1 && b.y0 < a.y1;
}

}  // namespace

int main() {
    bool passed = true;
    std::ifstream in(LS_TESTDATA "/launchpad-seed1.json");
    std::stringstream text;
    text << in.rdbuf();
    const pkc::Value map = pkc::loads(text.str());
    const pkc::Object& request = pkc::fields(pkc::at(pkc::fields(map), "request"));
    Genome genome = genome_from_provenance(pkc::at(pkc::fields(map), "provenance"));
    Course course = build(genome);

    const pkc::Array& blocks = pkc::items(pkc::at(request, "blocks"));
    bool same = blocks.size() == course.blocks.size();
    for (std::size_t i = 0; same && i < blocks.size(); ++i) {
        const pkc::Object& b = pkc::fields(blocks[i]);
        const pkc::Array& box = pkc::items(pkc::items(pkc::at(b, "boxes")).at(0));
        double v[6];
        for (int k = 0; k < 6; ++k) pkc::numeric(box[k], v[k]);
        const Box& c = course.blocks[i].box;
        same = pkc::as_text(pkc::at(b, "id")) == course.blocks[i].id && near(v[0], c.x0) && near(v[1], c.y0) &&
               near(v[2], c.z0) && near(v[3], c.x1) && near(v[4], c.y1) && near(v[5], c.z1);
    }
    passed &= expect(same && !course.collides, "the genome rebuilds the generated map block for block");
    passed &= expect(course.landings.back() == pkc::as_text(pkc::at(request, "goalBlock")) &&
                         course.landings.size() == genome.hops.size() + 1,
                     "the route landings run from the start to the goal");

    const Descriptor d = describe(genome);
    passed &= expect(d.landings == 6 && d.techniques == 4 && d.turns == 0, "descriptor: 6 hops, 4 techniques, no turns");

    // Off landing 1 (b2, heading +Z, right is -X): a decoy two blocks of air to the side at its height.
    Distractor decoy = make_distractor(course, 1, DistractorKind::Decoy, 1);
    passed &= expect(near(decoy.box.x1, -2) && near(decoy.box.y1, .5) && near(decoy.box.z0, 7.875),
                     "a decoy sits two blocks of air beside its landing");
    Distractor parallel = make_distractor(course, 1, DistractorKind::Parallel, -1);
    Distractor shortcut = make_distractor(course, 1, DistractorKind::Shortcut, 1);
    bool clear = true;
    for (const Distractor& x : {decoy, parallel, shortcut})
        for (const auto& b : course.blocks) clear = clear && !overlaps(x.box, b.box);
    passed &= expect(clear, "no distractor overlaps the route");
    Genome with = genome;
    with.distractors = {decoy, parallel, shortcut};
    Course rebuilt = build(with);
    passed &= expect(rebuilt.blocks.size() == course.blocks.size() + 3 && rebuilt.landings == course.landings,
                     "distractors add blocks without changing the route landings");
    bool threw = false;
    try {
        make_distractor(course, static_cast<int>(course.landings.size()) - 1, DistractorKind::Shortcut, 1);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    passed &= expect(threw, "the goal has no next landing to shortcut");
    std::cout << (passed ? "PASSED" : "FAILED") << '\n';
    return passed ? 0 : 1;
}
