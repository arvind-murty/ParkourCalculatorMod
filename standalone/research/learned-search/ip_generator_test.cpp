// Placement follows IP-Reborn's selectNext: launch from the block's last cell, land (distance + 1) cells
// along the heading and `offset` cells to its right; Minecraft's +Z heading has -X on its right.
#include <iostream>

#include "ip_generator.hpp"

using namespace learned_search;

namespace {

bool expect(bool condition, const char* what) {
    std::cout << (condition ? "ok   " : "FAIL ") << what << '\n';
    return condition;
}

bool same(const CourseBlock& a, const CourseBlock& b) {
    return a.x == b.x && a.y == b.y && a.z == b.z && a.heading.x == b.heading.x && a.heading.z == b.heading.z &&
           a.length == b.length;
}

}  // namespace

int main() {
    CourseBlock start{0, 0, 0, {0, 1}, 4};
    bool passed = true;
    passed &= expect(same(place(start, {3, 0, 0, 2, 0}), {0, 0, 7, {0, 1}, 2}), "straight hop from the runway's end");
    passed &= expect(same(place(start, {2, 1, 1, 1, 0}), {-1, 1, 6, {0, 1}, 1}), "offset 1 lands one cell to -X");
    passed &= expect(same(place(start, {3, -2, 0, 3, -1}), {4, -2, 3, {1, 0}, 3}), "a left turn from +Z heads +X");
    passed &= expect(same(place(start, {1, 0, 0, 1, 1}), {-2, 0, 3, {-1, 0}, 1}), "a right turn from +Z heads -X");
    passed &= expect(collides({start}, {0, 2, 2, {0, 1}, 1}), "a block in the runway's headroom collides");
    passed &= expect(!collides({start}, {0, 3, 2, {0, 1}, 1}), "a block three above the runway does not");
    passed &= expect(!collides({start}, {1, 0, 2, {0, 1}, 1}), "an adjacent column does not");

    Rng a(7), b(7);
    bool repeats = true;
    for (int i = 0; i < 100; ++i) {
        Hop x = propose(a, IpWeights{}), y = propose(b, IpWeights{});
        repeats &= x.distance == y.distance && x.height == y.height && x.offset == y.offset && x.runway == y.runway &&
                   x.turn == y.turn;
    }
    passed &= expect(repeats, "a seed repeats its proposals");
    std::cout << (passed ? "PASSED" : "FAILED") << '\n';
    return passed ? 0 : 1;
}
