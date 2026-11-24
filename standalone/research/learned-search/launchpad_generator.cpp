#include "launchpad_generator.hpp"

#include <algorithm>
#include <cmath>

#include "value_ops.hpp"

namespace learned_search {

namespace {

constexpr double kStandingRoom = 1.8;
constexpr int kStartRunway = 3;

Heading right_of(Heading h) { return {-h.z, h.x}; }

// Local frame of a launch: u along the heading, v to its right; the launch's last cell is u, v in [0, 1].
struct Frame {
    double ox, oz;
    Heading h, r;

    Frame(const Launch& from) : h(from.heading), r(right_of(from.heading)) {
        ox = from.x - .5 * h.x - .5 * r.x;
        oz = from.z - .5 * h.z - .5 * r.z;
    }
    Box box(double u0, double u1, double v0, double v1, double y0, double y1) const {
        double xa = ox + u0 * h.x + v0 * r.x, xb = ox + u1 * h.x + v1 * r.x;
        double za = oz + u0 * h.z + v0 * r.z, zb = oz + u1 * h.z + v1 * r.z;
        return {std::min(xa, xb), y0, std::min(za, zb), std::max(xa, xb), y1, std::max(za, zb)};
    }
    void centre(double u, double v, double& x, double& z) const {
        x = ox + u * h.x + v * r.x;
        z = oz + u * h.z + v * r.z;
    }
};

bool overlap(double a0, double a1, double b0, double b1) { return a0 < b1 && b0 < a1; }

bool footprints_overlap(const Box& a, const Box& b) { return overlap(a.x0, a.x1, b.x0, b.x1) && overlap(a.z0, a.z1, b.z0, b.z1); }

bool intersects(const Box& a, const Box& b) { return footprints_overlap(a, b) && overlap(a.y0, a.y1, b.y0, b.y1); }

// Tops at one height are one face to the solver, which the anchor policy rejects, when their player-space
// rectangles (each side widened by the player's float half width) are less than the 0.012 free width apart on both
// axes and overlap on one (spatial/surfaces.py `_adjacent`).
bool merges(const Box& a, const Box& b) {
    constexpr double kPlayerWidth = 2 * 0.30000001192092896, kMinFreeWidth = .012;
    double gx = std::max(a.x0, b.x0) - std::min(a.x1, b.x1) - kPlayerWidth;
    double gz = std::max(a.z0, b.z0) - std::min(a.z1, b.z1) - kPlayerWidth;
    return a.y1 == b.y1 && gx < kMinFreeWidth && gz < kMinFreeWidth && (gx < 0 || gz < 0);
}

bool in_standing_room(const Box& landing, const Box& other) {
    return footprints_overlap(landing, other) && overlap(landing.y1, landing.y1 + kStandingRoom, other.y0, other.y1);
}

pkc::Num num(double v) { return v == std::floor(v) ? pkc::whole(static_cast<std::int64_t>(v)) : pkc::flt(v); }

bool mentions(const pkc::Value& field, const std::string& block) {
    if (!std::holds_alternative<std::string>(field.data)) return false;
    const std::string& names = pkc::as_text(field);
    std::size_t at = 0;
    while (at <= names.size()) {
        std::size_t end = names.find('+', at);
        if (names.substr(at, end == std::string::npos ? std::string::npos : end - at) == block) return true;
        if (end == std::string::npos) break;
        at = end + 1;
    }
    return false;
}

}  // namespace

const char* technique_name(Technique technique) {
    switch (technique) {
        case Technique::Jump: return "jump";
        case Technique::Momentum: return "momentum";
        case Technique::HeadHitter: return "head_hitter";
        case Technique::Neo: return "neo";
        case Technique::Slab: return "slab";
        case Technique::Stepping: return "stepping";
        case Technique::Turnaround: return "turnaround";
    }
    return "?";
}

Technique sample_technique(Rng& rng) { return static_cast<Technique>(rng.pick({2, 1, 1, 1, 1, 1, 1})); }

HopSpec sample_hop(Rng& rng, Technique technique) {
    HopSpec spec{technique};
    switch (technique) {
        case Technique::Jump: spec.dy = std::vector<double>{1, 0, -1}[rng.pick({1, 2, 1})]; break;
        case Technique::Slab: spec.dy = rng.uniform() < .5 ? .5 : -.5; break;
        case Technique::HeadHitter: spec.ceiling = rng.uniform() < .5 ? 2. : 2.5; break;
        case Technique::Neo: spec.depth = 1; break;
        case Technique::Turnaround: spec.side = rng.uniform() < .5 ? 1 : -1; break;
        case Technique::Momentum:
        case Technique::Stepping: break;
    }
    return spec;
}

GapRange gap_range(const HopSpec& spec) {
    switch (spec.technique) {
        case Technique::Jump: return {1, spec.dy > 0 ? 4. : spec.dy < 0 ? 6. : 5., true};
        case Technique::Momentum: return {2, 6, true};
        case Technique::HeadHitter: return {2, 6, true};
        case Technique::Neo: return {spec.depth, spec.depth + 4, true};
        case Technique::Slab: return {1, spec.dy > 0 ? 4.5 : 5.5, true};
        case Technique::Stepping: return {0, 0, false};
        // The landing is two cells back; up to 4.5 cells aside keeps the turn above 110 degrees, and 0.612
        // aside (the player's width plus the 0.012 free-width tolerance) keeps its top a face of its own.
        case Technique::Turnaround: return {.612, 4.5, true};
    }
    return {0, 0, false};
}

Built build_hop(const Launch& from, const HopSpec& spec, double gap, int next_id) {
    Frame f(from);
    Built built;
    built.heading = from.heading;
    auto add = [&](const Box& box, bool landing) {
        built.blocks.push_back({"b" + std::to_string(next_id++), box, landing});
        return built.blocks.back().id;
    };
    double top = from.top, u_end = 0, v_end = .5;
    Heading heading = from.heading;
    switch (spec.technique) {
        case Technique::Jump:
        case Technique::Slab: {
            double thick = spec.technique == Technique::Slab ? .5 : 1;
            built.landing = add(f.box(1 + gap, 2 + gap, 0, 1, top + spec.dy - thick, top + spec.dy), true);
            top += spec.dy, u_end = 1.5 + gap;
            break;
        }
        case Technique::Momentum:
        case Technique::HeadHitter: {
            // A four-cell run-up one cell ahead; a head hitter's ceiling covers all but its first cell, so the run-up
            // is entered from open air.
            built.runway = add(f.box(2, 6, 0, 1, top - 1, top), true);
            if (spec.technique == Technique::HeadHitter)
                built.ceiling = add(f.box(3, 6, 0, 1, top + spec.ceiling, top + spec.ceiling + 1), false);
            built.landing = add(f.box(6 + gap, 7 + gap, 0, 1, top - 1, top), true);
            u_end = 6.5 + gap;
            break;
        }
        case Technique::Neo: {
            built.wall = add(f.box(1, 1 + spec.depth, 0, 1, top - 1, top + 3), false);
            built.landing = add(f.box(1 + gap, 2 + gap, 0, 1, top - 1, top), true);
            u_end = 1.5 + gap;
            break;
        }
        case Technique::Stepping: {
            built.landing = add(f.box(1, 2, 0, 1, top - .5, top + .5), true);
            top += .5, u_end = 1.5;
            break;
        }
        case Technique::Turnaround: {
            double v0 = spec.side > 0 ? 1 + gap : -1 - gap;
            built.landing = add(f.box(-2, -1, v0, v0 + 1, top - 1, top), true);
            u_end = -1.5, v_end = v0 + .5;
            heading = {-heading.x, -heading.z};
            break;
        }
    }
    double x, z;
    f.centre(u_end, v_end, x, z);
    built.next = {x, z, top, heading, built.landing};
    return built;
}

bool collides(const std::vector<Placed>& course, const Built& built) {
    for (const auto& n : built.blocks) {
        for (const auto& e : course) {
            if (intersects(n.box, e.box)) return true;
            if (e.landing && in_standing_room(e.box, n.box)) return true;
            if (n.landing && in_standing_room(n.box, e.box)) return true;
            if (n.landing && e.landing && merges(n.box, e.box)) return true;
        }
        for (const auto& m : built.blocks) {
            if (&m == &n) continue;
            bool own_ceiling = n.id == built.runway && m.id == built.ceiling;
            if (n.landing && !own_ceiling && in_standing_room(n.box, m.box)) return true;
        }
    }
    return false;
}

bool technique_used(const HopSpec& spec, const Built& built, const pkc::Value& route, const std::string& launch) {
    if (pkc::is_null(route)) return false;
    const pkc::Object& r = pkc::fields(route);
    const pkc::Object& m = pkc::fields(pkc::at(r, "movement"));
    std::int64_t first_on_landing = -1, first_on_runway = -1, first_on_launch = -1;
    int runway_ticks = 0;
    for (const auto& l : pkc::items(pkc::at(m, "landings"))) {
        const pkc::Object& e = pkc::fields(l);
        const pkc::Value& tick = pkc::at(e, "tick");
        if (!std::holds_alternative<std::int64_t>(tick.data)) continue;
        std::int64_t t = std::get<std::int64_t>(tick.data);
        const std::string& block = pkc::as_text(pkc::at(e, "block"));
        if (block == built.landing && first_on_landing < 0) first_on_landing = t;
        if (block == built.runway) {
            ++runway_ticks;
            if (first_on_runway < 0) first_on_runway = t;
        }
        if (block == launch && first_on_launch < 0) first_on_launch = t;
    }
    if (first_on_landing < 0) return false;
    switch (spec.technique) {
        case Technique::Jump:
        case Technique::Slab:
        case Technique::Turnaround: return true;
        case Technique::Momentum: {
            int jumps = 0;
            for (const auto& j : pkc::items(pkc::at(m, "jumps"))) {
                std::int64_t t = std::get<std::int64_t>(j.data);
                if (t >= first_on_runway && t < first_on_landing) ++jumps;
            }
            return runway_ticks >= 3 || jumps >= 2;
        }
        case Technique::HeadHitter:
            for (const auto& c : pkc::items(pkc::at(m, "ceilings")))
                if (mentions(pkc::at(pkc::fields(c), "block"), built.ceiling)) return true;
            return false;
        case Technique::Neo: {
            for (const auto& p : pkc::items(pkc::at(r, "passages")))
                if (mentions(pkc::at(pkc::fields(p), "block"), built.wall)) return true;
            // A route that goes around the wall keeps the player's centre past one of its side faces: an accepted
            // row [alternative, tick, axis, LE|GE, value] on the axis across the heading at that face +- 0.3.
            const Box* wall = nullptr;
            for (const auto& b : built.blocks)
                if (b.id == built.wall) wall = &b.box;
            const char* side_axis = built.heading.x != 0 ? "Z" : "X";
            double low = (built.heading.x != 0 ? wall->z0 : wall->x0) - .3, high = (built.heading.x != 0 ? wall->z1 : wall->x1) + .3;
            const pkc::Value& rows = pkc::at(r, "acceptedAlternative");
            if (!pkc::is_null(rows))
                for (const auto& row : pkc::items(rows)) {
                    const pkc::Array& v = pkc::items(row);
                    double value = 0;
                    if (v.size() < 5 || pkc::as_text(v[2]) != side_axis || !pkc::numeric(v[4], value)) continue;
                    const std::string& cmp = pkc::as_text(v[3]);
                    if ((cmp == "LE" && std::abs(value - low) < .01) || (cmp == "GE" && std::abs(value - high) < .01)) return true;
                }
            for (const auto& w : pkc::items(pkc::at(m, "walls")))
                if (mentions(pkc::at(pkc::fields(w), "block"), built.wall)) return true;
            return false;
        }
        case Technique::Stepping:
            for (const auto& c : pkc::items(pkc::at(m, "cases"))) {
                const pkc::Object& e = pkc::fields(c);
                const pkc::Value* block = pkc::get(e, "block");
                const pkc::Value& tick = pkc::at(e, "tick");
                bool here = block ? mentions(*block, built.landing)
                                  : std::holds_alternative<std::int64_t>(tick.data) &&
                                        std::get<std::int64_t>(tick.data) >= first_on_launch;
                if (here) return true;
            }
            return false;
    }
    return false;
}

Launch start_launch(std::vector<Placed>& course) {
    course.push_back({"b1", {0, 0, 0, 1, 1, kStartRunway}, true});
    return {.5, kStartRunway - .5, 1, {0, 1}, "b1"};
}

CaseSpec launchpad_case(const std::vector<Placed>& course, const std::string& goal, bool anchored,
                        const Heading& last_heading, const CourseSettings& settings, pkc::Value provenance) {
    CaseSpec spec;
    double x0 = 0, z0 = 0, x1 = 0, z1 = 0, top = 0;
    for (const auto& p : course) {
        const Box& b = p.box;
        spec.blocks.push_back({p.id, {pkc::Box{num(b.x0), num(b.y0), num(b.z0), num(b.x1), num(b.y1), num(b.z1)}}});
        x0 = std::min(x0, b.x0), z0 = std::min(z0, b.z0), x1 = std::max(x1, b.x1), z1 = std::max(z1, b.z1);
        top = std::max(top, b.y1);
    }
    spec.start = course.front().id;
    spec.goal = goal;
    if (anchored)
        for (std::size_t i = 1; i < course.size(); ++i)
            if (course[i].landing && course[i].id != goal) spec.anchors.push_back(course[i].id);
    spec.position = {pkc::flt(.5), pkc::whole(1), pkc::flt(.5)};
    spec.velocity = {pkc::whole(0), pkc::flt(-0.0784000015258789), pkc::whole(0)};
    spec.yaw = pkc::whole(0);
    spec.geometry_bounds = {num(std::floor(x0) - 8), pkc::whole(-200), num(std::floor(z0) - 8),
                            num(std::ceil(x1) + 8), num(std::max(24., std::ceil(top) + 8)), num(std::ceil(z1) + 8)};
    spec.objective_axis = last_heading.x != 0 ? "X" : "Z";
    spec.objective_sense = (last_heading.x + last_heading.z) > 0 ? "MAX" : "MIN";
    spec.movement_types = settings.movement_types;
    spec.seconds = settings.seconds;
    spec.max_solver_calls = settings.max_solver_calls;
    spec.max_inputs = settings.max_inputs;
    spec.provenance = std::move(provenance);
    return spec;
}

}  // namespace learned_search
