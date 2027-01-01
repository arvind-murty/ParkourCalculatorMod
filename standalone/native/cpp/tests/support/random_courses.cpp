#include "support/random_courses.hpp"

#include <cmath>
#include <random>
#include <stdexcept>

#include "pkc/spatial/surfaces.hpp"
#include "support/backward.hpp"

namespace pkc::test {
namespace {

// The engine's own numbers, which the standard fixes, and not test::Random's: the seeds are older than their place here.
// Every draw is a statement or an element of a braced list of its own, as the order within an expression isn't fixed.
class Draws {
public:
    explicit Draws(int seed) : engine_(static_cast<std::uint32_t>(seed)) {}
    std::uint32_t below(std::uint32_t n) { return static_cast<std::uint32_t>(engine_() % n); }
    bool one_in(std::uint32_t n) { return below(n) == 0; }
    // From `low` to `high` in halves.
    double half(double low, double high) { return std::round((low + (high - low) * below(1000) / 1000.) * 2) / 2; }
    // `low`, or some steps of `by` more, to `high`.
    double step(double low, double high, double by) { return low + by * below(static_cast<std::uint32_t>((high - low) / by + 1.5)); }

private:
    std::mt19937 engine_;
};

}  // namespace

Scene RandomCourse::scene() const { return course(blocks, at, speed); }

std::vector<std::string> RandomCourse::faces(const Scene& scene) const {
    const SceneGeometry& geometry = scene_geometry(scene);
    std::vector<std::string> out{geometry.start_face(scene).name};
    for (std::size_t i = 1; i < anchors.size(); ++i) out.push_back(geometry.block_top(anchors[i]).name);
    return out;
}

Value RandomCourse::fixture() const {
    Array between;
    for (std::size_t i = 1; i + 1 < anchors.size(); ++i) between.push_back(text(anchors[i]));
    return object({{"request", course_request(blocks, at, speed)}, {"anchorSearch", object({{"anchors", array(between)}})}, {"settings", json(R"({"work_only": true})")}});
}

RandomCourse random_course(int seed) {
    Draws draw(seed);
    RandomCourse out;
    auto& blocks = out.blocks;
    blocks.push_back({"start", {-1.5, 0, -1, 1, 1, 1}});
    out.anchors.push_back("start");
    double x = 1, z = 0, y = 1;
    const int hops = 2 + seed % 3;
    for (int hop = 0; hop < hops; ++hop) {
        const std::string n = std::to_string(hop);
        x += draw.half(2, 3.5);
        z += draw.half(-2, 2);
        if (draw.one_in(3)) y += .5;
        if (draw.one_in(4)) y -= .5;
        const double w = draw.half(.5, 2), d = draw.half(.5, 1.5);
        const std::string name = hop + 1 == hops ? "goal" : "p" + n;
        blocks.push_back({name, {x, y - 1, z - d / 2, x + w, y, z + d / 2}});
        if (draw.one_in(3)) blocks.push_back({"wall" + n, {x - 1.25, y - 1, z - draw.half(0, 1.5) - .5, x - 1, y + 3, z + draw.half(0, 1)}});
        if (draw.one_in(3)) blocks.push_back({"aside" + n, {x - 1.5, y - 1, z + 2, x + .5, y, z + 3}});
        if (hop + 1 < hops && draw.below(2)) out.anchors.push_back(name);
        if (seed >= kWithCeilings) {
            if (draw.below(2)) {
                const double from = x - draw.half(0, 2), up = y + draw.half(2, 3);
                blocks.push_back({"above" + n, {from, up, z - 2, from + draw.half(.5, 2.5), up + 1, z + 2}});
            }
            if (draw.below(2)) blocks.push_back({"low" + n, {x - draw.half(.5, 1.5), y - 1, z - d / 2, x, y - .5, z + d / 2}});
            if (draw.one_in(3)) blocks.push_back({"high" + n, {x + w, y - 1, z - d / 2, x + w + draw.half(.5, 1), y + (draw.below(2) ? .5 : 1), z + d / 2}});
        }
        x += w;
    }
    out.anchors.push_back("goal");
    if (seed % 5 == 0) out.strength = 1. - .01 * (seed % 4);
    return out;
}

std::optional<RandomCourse> random_posts(Posts kind, int seed) {
    Draws draw(seed);
    RandomCourse out;
    auto& blocks = out.blocks;
    out.anchors = {"start", "goal"};
    out.at = {-2.5, 0.};
    const double half = draw.step(.25, 1.25, .25);
    blocks.push_back({"start", {-3, 0, -half, 2, 1, half}});
    const double far = draw.step(4.5, 6.25, .25), z = draw.step(-3, 3, .5);
    blocks.push_back({"goal", {far, 0, z - .5, far + 1, 1, z + .5}});
    const std::uint32_t posts = 2 + draw.below(3);
    const bool over_start = kind == Posts::floor || kind == Posts::low;
    for (std::uint32_t i = 0; i < posts; ++i) {
        const std::string n = std::to_string(i);
        const double w = draw.step(.25, 1.5, .25), d = draw.step(.25, 2.5, .25);
        const double x0 = over_start ? draw.step(-1.5, 1.5, .25) : draw.step(0, far - .5, .25), z0 = draw.step(-3, 1.5, .25);
        if (kind == Posts::joined && i) {
            const std::array<double, 6> last = blocks.back().second;
            blocks.push_back({"post" + n, {last[0], 1, last[5], last[3] + draw.step(0, 1, .25), 4, last[5] + d}});
            continue;
        }
        const double top = kind == Posts::low ? draw.step(1.25, 1.5, .25) : kind == Posts::floor ? 2.5 : 4.;
        blocks.push_back({"post" + n, {x0, 1, z0, x0 + w, top, z0 + d}});
        if (kind == Posts::low && draw.below(2))
            blocks.push_back({"roof" + n, {x0 + draw.step(-.5, .5, .25), 2.9, z0 + draw.step(-.5, .5, .25), x0 + w + draw.step(-.5, .5, .25), 3.5,
                                           z0 + d + draw.step(-.5, .5, .25)}});
    }
    for (const auto& [name, box] : blocks)
        if (box[0] >= box[3] || box[2] >= box[5]) return std::nullopt;
    try {
        (void)out.faces(out.scene());
    } catch (const std::invalid_argument&) {
        return std::nullopt;
    }
    return out;
}

}  // namespace pkc::test
