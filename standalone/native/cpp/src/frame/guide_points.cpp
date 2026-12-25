#include "pkc/frame/guide_points.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <tuple>

#include "pkc/movement/contact_combinations.hpp"
#include "pkc/search/anchors/policy.hpp"

namespace pkc::frame {
namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

GuideKind contact_kind(const ContactEvent& event) {
    return event.axis != Axis::y ? GuideKind::wall : event.direction < 0 ? GuideKind::support : GuideKind::ceiling;
}

// The tick of an event's first region rows.
std::int64_t first_tick(const std::vector<ConstraintRow>& rows) {
    std::int64_t tick = std::numeric_limits<std::int64_t>::max();
    for (const ConstraintRow& row : rows) tick = std::min(tick, row.t1.value());
    return tick;
}

using RowKey = std::tuple<ConstraintMode, std::int64_t, Comparison, double>;  // mode, tick, cmp, rhs

struct Contact {
    GuideKind kind;
    std::optional<std::string> face;
};

// The region rows of the route's contact events, as the route compiles them, with the contact they bound.
std::map<RowKey, Contact> contact_rows(const Route& route) {
    std::map<RowKey, Contact> out;
    for (const ContactEvent& event : route.profile.profile.contact_events)
        for (const ConstraintRow& row : contact_region_rows(event))
            out[{row.mode, row.t1.value(), row.cmp, row.rhs}] = {contact_kind(event), event.face};
    return out;
}

// The face an obstacle row holds the player off, from its name; none for any other row.
std::optional<std::string> obstacle_face(const std::string& name) {
    const std::size_t colon = name.find(':');
    if (colon == std::string::npos) return std::nullopt;
    const std::string family = name.substr(0, colon);
    if (family == "avoidance" || family == "walk_off")
        return name.substr(colon + 1);
    return std::nullopt;
}

// A guide point with what the tight variant needs: its wall, and an obstacle row's face.
struct Indexed {
    std::size_t wall;
    GuidePoint point;
    const Face* face = nullptr;
    ConstraintRow row;
};

std::vector<Indexed> points(const Scene& scene, const SceneGeometry& geometry, const Route& route,
                            const Problem& problem) {
    const std::map<RowKey, Contact> contacts = contact_rows(route);
    std::set<RowKey> seen;
    std::vector<Indexed> out;
    for (std::size_t i = 0; i < problem.walls.size(); ++i) {
        const ConstraintRow& wall = problem.walls[i];
        if ((wall.mode != ConstraintMode::x && wall.mode != ConstraintMode::z) || wall.t2) continue;
        const RowKey key{wall.mode, wall.t1.value(), wall.cmp, wall.rhs};
        if (wall.cmp == Comparison::equal || !seen.insert(key).second) continue;
        Indexed indexed{i, {}, nullptr, wall};
        GuidePoint& point = indexed.point;
        point.tick = *wall.t1;
        point.axis = wall.mode == ConstraintMode::x ? Axis::x : Axis::z;
        point.side = wall.cmp == Comparison::greater_equal ? GuideSide::lo : GuideSide::hi;
        point.coordinate = wall.rhs;
        point.name = wall.name;
        const std::string name = wall.name.value_or("");
        if (std::optional<std::string> face = obstacle_face(name)) {
            point.kind = GuideKind::obstacle;
            indexed.face = geometry.find_face(*face);
            point.corners = indexed.face ? face_corners(*indexed.face, {}, wall) : std::vector<Point>{};
            point.face = std::move(face);
        } else if (name == "contact:region") {
            if (const auto found = contacts.find(key); found != contacts.end()) {
                point.kind = found->second.kind;
                point.face = found->second.face;
            }
        } else if (name.rfind("initial:0:", 0) == 0) {
            point.kind = GuideKind::start;
            point.face = geometry.start_face(scene).name;
        }
        out.push_back(std::move(indexed));
    }
    return out;
}

}  // namespace

std::vector<GroundContact> ground_contacts(const Route& route) {
    std::vector<GroundContact> out;
    for (const ContactEvent& event : route.profile.profile.contact_events) {
        if (event.axis != Axis::y || event.direction != -1 || !event.regions) continue;
        const std::vector<ConstraintRow> rows = contact_region_rows(event);
        if (rows.empty()) continue;
        out.push_back({first_tick(rows), bounding_region(*event.regions), event.face});
    }
    return out;
}

std::vector<GuidePoint> guide_points(const Scene& scene, const SceneGeometry& geometry, const Route& route,
                                     const Problem& problem) {
    std::vector<GuidePoint> out;
    for (Indexed& indexed : points(scene, geometry, route, problem)) out.push_back(std::move(indexed.point));
    return out;
}

std::vector<ContactGuide> contact_guides(const Route& route, const Point& beyond) {
    struct Guide {
        ContactGuide guide;
        const ContactEvent* event;
    };
    std::vector<Guide> guides;
    for (const ContactEvent& event : route.profile.profile.contact_events) {
        const std::vector<ConstraintRow> rows = contact_region_rows(event);
        if (rows.empty()) continue;
        const std::int64_t tick = first_tick(rows);
        std::array<double, 4> bounds{-kInf, -kInf, kInf, kInf};
        for (const ConstraintRow& row : rows) {
            if (*row.t1 != tick) continue;
            const int axis = row.mode == ConstraintMode::x ? 0 : 1;
            if (row.cmp != Comparison::less_equal) bounds[axis] = std::max(bounds[axis], row.rhs);
            if (row.cmp != Comparison::greater_equal) bounds[axis + 2] = std::min(bounds[axis + 2], row.rhs);
        }
        ContactGuide guide{contact_kind(event), tick, {}, event.face, {}};
        for (std::size_t side = 0; side < 4; ++side)
            if (std::isfinite(bounds[side])) guide.region[side] = bounds[side];
        guides.push_back({std::move(guide), &event});
    }
    std::stable_sort(guides.begin(), guides.end(),
                     [](const Guide& a, const Guide& b) { return a.guide.tick < b.guide.tick; });
    // Backward from `beyond`: each contact's point nearest the next one, as the search places them (contact_point).
    pkc::GuidePoint next{beyond[0], 0., beyond[1]};
    for (auto guide = guides.rbegin(); guide != guides.rend(); ++guide) {
        next = contact_point(route.profile.profile, *guide->event, next);
        guide->guide.point = {next[0], next[2]};
    }
    std::vector<ContactGuide> out;
    for (Guide& guide : guides) out.push_back(std::move(guide.guide));
    return out;
}

std::vector<GuidePoint> tight_guide_points(const Scene& scene, const SceneGeometry& geometry, const Route& route,
                                           const Problem& problem, const Candidate& replay,
                                           const std::vector<double>& y) {
    const std::vector<Point>& positions = replay.positions;
    const std::vector<double> slacks = wall_slacks(problem, positions, replay.yaw);
    std::vector<GuidePoint> out;
    for (Indexed& indexed : points(scene, geometry, route, problem)) {
        GuidePoint& point = indexed.point;
        const double slack = slacks[indexed.wall];
        if (slack > kTightSlack) continue;
        if (point.kind == GuideKind::obstacle) {
            const auto tick = static_cast<std::size_t>(point.tick);
            const int other_axis = point.axis == Axis::x ? 1 : 0;
            const double other = positions.at(tick).at(other_axis);
            const double step = tick + 1 < positions.size() ? positions.at(tick + 1).at(other_axis) - other : 0.;
            std::vector<Point> tight;
            const Face* face = indexed.face;
            // A side face's cover rectangles at the witness's feet decide which part of it the player passes beside.
            const std::vector<std::size_t> beside = face && face->axis != 1 ? rectangles_at(*face, y.at(tick))
                                                                            : std::vector<std::size_t>{};
            if (face && (face->axis == 1 || !beside.empty())) {
                const std::vector<Point> ends = face_corners(*face, beside, indexed.row);
                // Along the face, its first end is the low one; across a side face, its plane is the obstacle's low
                // end on the other axis when the face looks toward -.
                const bool across = face->axis != 1 && face->axis != (point.axis == Axis::x ? 0 : 2);
                for (std::size_t e = 0; e < ends.size(); ++e) {
                    const double end = ends[e][other_axis];
                    const bool low = across ? face->sign < 0 : e == 0;
                    const bool past = low ? other <= end : other >= end;
                    const bool reaches = (end - other) * step > 0 && std::fabs(end - other) <= std::fabs(step);
                    if (past || reaches) tight.push_back(ends[e]);
                }
            }
            point.corners = std::move(tight);
        }
        point.slack = slack;
        out.push_back(std::move(point));
    }
    return out;
}

std::vector<std::size_t> rectangles_at(const Face& face, double feet) {
    std::vector<std::size_t> out;
    for (std::size_t r = 0; r < face.cover.size(); ++r)
        if (at_height(face, r, feet, feet)) out.push_back(r);
    return out;
}

std::vector<Point> face_corners(const Face& face, const std::vector<std::size_t>& rectangles,
                                const std::optional<ConstraintRow>& row) {
    std::vector<std::size_t> chosen = rectangles;
    if (chosen.empty())
        for (std::size_t r = 0; r < face.cover.size(); ++r) chosen.push_back(r);
    double lo = kInf, hi = -kInf;
    if (face.axis != 1) {
        auto at = [&](double end) {
            return face.axis == 0 ? Point{face.plane, end} : Point{end, face.plane};
        };
        // A row across the face (past one of its ends or in a gap) meets it at the rectangle end on the row's line.
        if (row && (row->mode == ConstraintMode::x ? 0 : 2) != face.axis) {
            std::set<double> ends;
            for (const std::size_t r : chosen)
                for (const std::size_t side : {2, 3})
                    if (const double end = side_extent(face, r)[side]; std::fabs(end - row->rhs) <= kEdgeTolerance)
                        ends.insert(end);
            std::vector<Point> out;
            for (const double end : ends) out.push_back(at(end));
            return out;
        }
        for (const std::size_t r : chosen) {
            const std::array<double, 4> extent = side_extent(face, r);
            lo = std::min(lo, extent[2]);
            hi = std::max(hi, extent[3]);
        }
        if (lo > hi) return {};
        return {at(lo), at(hi)};
    }
    if (!row) {
        std::vector<Point> out;
        for (const std::size_t r : chosen) {
            const Rect& c = face.cover.at(r);
            out.insert(out.end(), {{c[0], c[1]}, {c[0], c[3]}, {c[2], c[1]}, {c[2], c[3]}});
        }
        return out;
    }
    const int axis = row->mode == ConstraintMode::x ? 0 : 2;
    const std::int64_t sign = row->cmp == Comparison::greater_equal ? 1 : -1;
    double line{};
    for (const Edge& edge : edges(face))
        if (edge.axis == axis && edge.sign == sign && std::fabs(edge.coordinate - row->rhs) <= kEdgeTolerance) {
            line = edge.coordinate;
            lo = std::min(lo, edge.lo);
            hi = std::max(hi, edge.hi);
        }
    if (lo > hi) return {};
    return axis == 0 ? std::vector<Point>{{line, lo}, {line, hi}} : std::vector<Point>{{lo, line}, {hi, line}};
}

}  // namespace pkc::frame
