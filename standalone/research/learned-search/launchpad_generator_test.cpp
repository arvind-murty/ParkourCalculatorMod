// Template geometry: the local frame in every heading, the turnaround angle over its dial, collisions and the
// head hitter's own ceiling; the technique check on a traced witness route.
#include <cmath>
#include <iostream>

#include "launchpad_generator.hpp"
#include "pkc/canonical.hpp"

using namespace learned_search;

namespace {

bool expect(bool condition, const std::string& what) {
    std::cout << (condition ? "ok   " : "FAIL ") << what << '\n';
    return condition;
}

bool near(double a, double b) { return std::abs(a - b) < 1e-9; }

}  // namespace

int main() {
    bool passed = true;
    std::vector<Placed> course;
    Launch start = start_launch(course);
    passed &= expect(near(start.x, .5) && near(start.z, 2.5) && start.heading.z == 1, "the start launches from its last cell");

    Built jump = build_hop(start, {Technique::Jump, 0}, 2, 2);
    const Box& b = jump.blocks[0].box;
    passed &= expect(near(b.x0, 0) && near(b.x1, 1) && near(b.z0, 5) && near(b.z1, 6) && near(b.y1, 1),
                     "a flat jump with gap 2 lands two cells past the runway's end");
    passed &= expect(near(jump.next.z, 5.5) && !collides(course, jump), "the next launch is the landing cell");

    Launch east{.5, .5, 1, {1, 0}, "b1"};
    Built east_jump = build_hop(east, {Technique::Jump, 0}, 1, 2);
    const Box& e = east_jump.blocks[0].box;
    passed &= expect(near(e.x0, 2) && near(e.x1, 3) && near(e.z0, 0) && near(e.z1, 1), "a +X heading lands along +X");

    for (double gap = .625; gap < 4.5; gap += .0625) {
        Built turn = build_hop(start, {Technique::Turnaround, 0, 0, 0, 1}, gap, 2);
        const Box& t = turn.blocks[0].box;
        double dx = (t.x0 + t.x1) / 2 - start.x, dz = (t.z0 + t.z1) / 2 - start.z;
        double angle = std::acos(dz / std::hypot(dx, dz)) * 180 / M_PI;
        if (angle <= 110 || collides(course, turn) || turn.next.heading.z != -1) {
            passed &= expect(false, "turnaround at gap " + std::to_string(gap));
            break;
        }
    }
    passed &= expect(true, "every turnaround gap turns more than 110 degrees, clear of the run-up, heading back");

    Built hh = build_hop(start, {Technique::HeadHitter, 0, 2}, 3, 2);
    passed &= expect(!hh.ceiling.empty() && !collides(course, hh), "a head hitter's ceiling over its own run-up is allowed");
    passed &= expect(collides({{"c", {-1, 2.5, 4, 3, 3.5, 12}, false}}, build_hop(start, {Technique::Jump, 0}, 2, 2)),
                     "a box in a landing's standing room collides");
    std::vector<Placed> with_hh = course;
    with_hh.insert(with_hh.end(), hh.blocks.begin(), hh.blocks.end());
    passed &= expect(collides(with_hh, build_hop(start, {Technique::Jump, 0}, 3, 20)), "a landing inside the run-up collides");

    Built neo = build_hop(start, {Technique::Neo, 0, 0, 1}, 1, 2);
    const Box& wall = neo.blocks[0].box;
    passed &= expect(near(wall.z0, 3) && near(wall.z1, 4) && wall.y1 > start.top + 1.8 && !collides(course, neo),
                     "a neo's wall stands right past the runway, taller than a jump");
    // The solver joins tops at one height whose player-space rectangles overlap on one axis and are within 0.012 on
    // the other: a landing beside the start (x 0..1, z 0..3), 0.25 past its corner along z, is the same face.
    auto beside = [](double dz, double dx) {
        Built b;
        b.blocks.push_back({"x", {-1 - dx, 0, 3 + dz, -dx, 1, 4 + dz}, true});
        return b;
    };
    passed &= expect(collides(course, beside(.25, 0)), "a landing touching the start's corner by 0.25 merges with it");
    passed &= expect(collides(course, beside(.25, .5)), "0.5 aside and 0.25 along still merges");
    passed &= expect(!collides(course, beside(.625, 0)) && !collides(course, beside(0, .625)),
                     "0.625 apart along either axis is a face of its own");

    // A witness route as trace.py writes it to routes.json: events name faces ("b3 under"; a top face by its blocks,
    // merged tops joined: "b4+b5"), accepted rows are row records.
    Built hop;
    hop.landing = "b4", hop.runway = "b2", hop.ceiling = "b3", hop.wall = "b3";
    hop.heading = {0, 1};
    hop.blocks.push_back({"b3", {0, 2, 3, 1, 3, 4}, false});
    struct Events {
        std::string landings = R"([{"face": "b2", "tick": 0}, {"face": "b2", "tick": 1}, {"face": "b2", "tick": 2},
                                   {"face": "b4+b5", "tick": 9}])";
        std::string ceilings = "[]", walls = "[]", cases = "[]", rows = "null";
    };
    auto used = [&](Technique t, const Events& e) {
        const pkc::Value route = pkc::loads(R"({"acceptedAlternative": )" + e.rows + R"(, "movement": {"jumps": [3], )" +
                                            R"("landings": )" + e.landings + R"(, "ceilings": )" + e.ceilings +
                                            R"(, "walls": )" + e.walls + R"(, "cases": )" + e.cases + "}}");
        return technique_used({t}, hop, route, "b2");
    };
    passed &= expect(used(Technique::Momentum, {}), "three ticks on the runway, then the merged landing top");
    Events elsewhere;
    elsewhere.landings = R"([{"face": "b2", "tick": 0}])";
    passed &= expect(!used(Technique::Jump, elsewhere), "a route that never lands on the hop's block used nothing");
    Events ceiling;
    ceiling.ceilings = R"([{"face": "b3 under", "tick": 4}])";
    passed &= expect(used(Technique::HeadHitter, ceiling) && !used(Technique::HeadHitter, {}),
                     "a head hitter hits the underside of its ceiling");
    Events wall_hit, side_row;
    wall_hit.walls = R"([{"face": "b3 Z-", "tick": 4, "side": null}])";
    side_row.rows = R"([{"t1": 4, "mode": "X", "cmp": "LE", "rhs": -0.3, "name": "avoidance:b3 Z-"}])";
    passed &= expect(used(Technique::Neo, wall_hit) && used(Technique::Neo, side_row) && !used(Technique::Neo, {}),
                     "a neo touches its wall's face or keeps past its side face (X <= x0 - 0.3)");
    Events step;
    step.cases = R"([{"case": "normal_step", "tick": 9, "face": "b4+b5", "entries": [], "ceilings": []}])";
    passed &= expect(used(Technique::Stepping, step), "a stepping case onto the landing's face");
    std::cout << (passed ? "PASSED" : "FAILED") << '\n';
    return passed ? 0 : 1;
}
