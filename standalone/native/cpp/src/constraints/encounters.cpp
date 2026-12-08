// The avoidance options for one face a solve hit, in a selected landing segment: stay back (the face's side on every
// tick phase) or go past one edge (the face's side up to a switch, the edge's side on one tick phase, then free).
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <set>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "pkc/canonical.hpp"
#include "pkc/constraints/avoidance.hpp"
#include "pkc/constraints/contacts.hpp"
#include "pkc/envelopes.hpp"
#include "../value_ops.hpp"
#include "variant_state.hpp"

namespace pkc {

namespace {

constexpr MovementPhase kPhases[3] = {MovementPhase::y, MovementPhase::x, MovementPhase::z};
constexpr double kInf = std::numeric_limits<double>::infinity();

Region region(const EncounterSide& side) {
    Region out{};
    for (int i = 0; i < 4; ++i) out[i] = side.region[i] ? *side.region[i] : (i < 2 ? -kInf : kInf);
    return out;
}

Region region(const std::array<std::optional<double>, 4>& values) {
    Region out{};
    for (int i = 0; i < 4; ++i) out[i] = values[i] ? *values[i] : (i < 2 ? -kInf : kInf);
    return out;
}

bool region_within(const Region& outer, const Region& inner) {
    return outer[0] <= inner[0] && outer[1] <= inner[1] && inner[2] <= outer[2] && inner[3] <= outer[3];
}

bool nested(const Region& a, const Region& b) { return region_within(a, b) || region_within(b, a); }

bool intersects(const Region& a, const Region& b) {
    for (int i : {0, 1})
        if (!(std::max(a[i], b[i]) <= std::min(a[i + 2], b[i + 2]))) return false;
    return true;
}

const EncounterSide& side_at(const VariantItem& item, std::int64_t i) { return item.sides->at(i); }

// Sides of different active sets describe one place when their regions nest.
bool same(const VariantItem& item, std::int64_t a, std::int64_t b) {
    if (a == b) return true;
    const EncounterSide &first = side_at(item, a), &second = side_at(item, b);
    return first.axis != EncounterAxis::y && second.axis != EncounterAxis::y && nested(region(first), region(second));
}

// The axis bounds [lo, hi] of an envelope state or phase box.
std::pair<double, double> range_of(const SpaceBox& bounds, ConstraintMode mode) {
    const Interval& r = mode == ConstraintMode::x ? bounds.x : mode == ConstraintMode::y ? bounds.y : bounds.z;
    return {r[0], r[1]};
}

bool satisfied(const EncounterSide& side, const SpaceBox& bounds) {
    for (const SideBound& bound : side.bounds) {
        const auto [lo, hi] = range_of(bounds, coordinate_mode(bound.axis));
        if (!(bound.direction > 0 ? lo >= bound.plane : hi <= bound.plane)) return false;
    }
    return true;
}

bool reaches(const EncounterSide& side, const SpaceBox& bounds) {
    for (const SideBound& bound : side.bounds) {
        const auto [lo, hi] = range_of(bounds, coordinate_mode(bound.axis));
        if (!(bound.direction > 0 ? hi >= bound.plane : lo <= bound.plane)) return false;
    }
    return true;
}

// A face side as the variant state keeps it; its region's unbounded edges are null.
EncounterSide encounter_side(const FaceSide& side) {
    EncounterSide out;
    std::set<Axis> axes;
    for (const SideBound& b : side.bounds) {
        out.key.emplace_back(b.axis, b.direction, b.plane);
        axes.insert(b.axis);
    }
    out.bounds = side.bounds;
    for (int i = 0; i < 4; ++i)
        if (!std::isinf(side.region[i])) out.region[i] = std::optional<double>{side.region[i]};
    out.axis = axes.size() == 1 ? encounter_axis(*axes.begin()) : EncounterAxis::xz;
    if (side.bounds.size() == 1) {
        out.direction = side.bounds[0].direction;
        out.plane = std::optional<double>{side.bounds[0].plane};
    }
    return out;
}

// One cover rectangle of the hit face in world axes: its player-space height [y0, y1] and its horizontal extent
// [x0, z0, x1, z1] (a side face's is the line along its plane).
struct Piece {
    Rect rect{};  // the cover rectangle as the face table holds it
    double y0{}, y1{};
    NumBox box{};                    // the piece as a flat player-space box at the face's plane
    std::array<bool, 2> closed{};    // a side face's: whether its lower and upper height edges are closed
};

std::vector<Piece> pieces_of(const Face& face) {
    const double plane = face.plane;
    std::vector<Piece> out;
    for (std::size_t k = 0; k < face.cover.size(); ++k) {
        const Rect& r = face.cover[k];
        const double u0 = r[0], v0 = r[1], u1 = r[2], v1 = r[3];
        const std::array<bool, 4>& c = face.closed.at(k);
        if (face.axis == 0) out.push_back({r, u0, u1, {plane, u0, v0, plane, u1, v1}, {c[0], c[2]}});  // tangents Y, Z
        else if (face.axis == 1) out.push_back({r, plane, plane, {u0, plane, v0, u1, plane, v1}, {}});  // X, Z
        else out.push_back({r, v0, v1, {u0, v0, plane, u1, v1, plane}, {c[1], c[3]}});  // tangents X, Y
    }
    return out;
}

// The pieces at the player's height during a move with feet in [y_lo, y_hi] (`pieces` is pieces_of(face)): a side
// face's pieces whose height overlaps it (at_height); a top or underside's only during a Y move that crosses its plane
// (no other move crosses a horizontal face).
std::vector<std::size_t> active(const Face& face, const std::vector<Piece>& pieces, MovementPhase phase, double y_lo,
                                double y_hi) {
    std::vector<std::size_t> out;
    for (std::size_t k = 0; k < pieces.size(); ++k)
        if (face.axis == 1 ? phase == MovementPhase::y && y_lo < pieces[k].y0 && pieces[k].y0 < y_hi
                           : at_height(face, k, y_lo, y_hi))
            out.push_back(k);
    return out;
}

// The horizontal direction [x, z] an objective maximizes, as the disk relaxation's cost reads it.
std::array<double, 2> objective_direction(const Objective& objective) {
    const double sense = objective.sense == ObjectiveSense::maximize ? 1. : -1.;
    if (objective.custom_yaw) {
        const double angle = *objective.custom_yaw * M_PI / 180.;
        return {-std::sin(angle) * sense, std::cos(angle) * sense};
    }
    return objective.axis == Axis::x ? std::array<double, 2>{sense, 0.} : std::array<double, 2>{0., sense};
}

// A contact that ends a stretch: a landing or a step onto a top.
bool ends_stretch(const ContactEvent& e) {
    return e.axis == Axis::y && e.direction == -1 && (e.role == ContactRole::landing || e.role == ContactRole::step);
}

// A state at which the program stands on a face, and that face's regions.
struct Standing {
    std::int64_t state = 0;
    std::string face;
    const std::vector<Region>* regions = nullptr;
};

// Every state by `through` at which the program stands on a face, in state order (a contact's first when two share a
// state). A landing or step contact holds the state after its input on its regions. A stepping case records its own
// face instead: the higher top it ends on (normal step, slab boost, blip, blip-up), or for a corner blip or corner
// blip-up, which end beside the higher face past its corner, the lower landing. A corner jump cancel or grind never
// stands on its face (zero rise, beside a corner or under a ceiling).
std::vector<Standing> standings(const VariantProfile& profile, const SceneGeometry& geometry, std::int64_t through) {
    std::vector<Standing> out;
    const auto on = [&](std::int64_t at, const std::string& name, const std::vector<Region>& regions) {
        if (at <= through && !regions.empty()) out.push_back({at, name, &regions});
    };
    for (const ContactEvent& e : profile.contact_events)
        if (ends_stretch(e) && e.regions) on(e.offset + 1, e.face.value_or(""), *e.regions);
    for (const CaseEvent& c : profile.case_events) {
        const auto at = [&](const char* anchor, const std::optional<std::string>& name) {
            if (name) on(c.anchors.at(anchor), *name, geometry.face(*name).regions);
        };
        switch (c.movement_case) {
            case MovementCase::normal_step:
            case MovementCase::blip:
            case MovementCase::blip_up: at("hit", c.face); break;
            case MovementCase::slab_boost: at("jump", c.face); break;
            case MovementCase::corner_blip:
            case MovementCase::corner_blip_up: at("landing", c.lower_face); break;
            default: break;
        }
    }
    std::stable_sort(out.begin(), out.end(), [](const Standing& a, const Standing& b) { return a.state < b.state; });
    out.erase(std::unique(out.begin(), out.end(), [](const Standing& a, const Standing& b) { return a.state == b.state; }),
              out.end());
    return out;
}

// The region a standing targets: the one holding the position there, else the nearest (the solver's tolerance can
// leave a region row's position just outside).
const Region& targeted(const Standing& standing, const std::vector<std::array<double, 2>>& positions) {
    const std::array<double, 2>& at = positions.at(static_cast<std::size_t>(standing.state));
    const Region* out = nullptr;
    double nearest = kInf;
    for (const Region& r : *standing.regions) {
        const double dx = std::max({r[0] - at[0], 0., at[0] - r[2]}), dz = std::max({r[1] - at[1], 0., at[1] - r[3]});
        if (!out || dx * dx + dz * dz < nearest) {
            nearest = dx * dx + dz * dz;
            out = &r;
        }
    }
    return *out;
}

// Whether a region [x0, z0, x1, z1] lies wholly behind a side face, on its inner side of the plane: an edge on the
// plane included.
bool region_beyond(const Face& face, const Region& r) {
    const std::size_t lo = face.axis == 0 ? 0 : 1;  // the region's bounds on the face's axis
    return face.sign < 0 ? r[lo] >= face.plane : r[lo + 2] <= face.plane;
}

// The item's stay-back region, the outward half-plane of its face as a side region [x0, z0, x1, z1] (null unbounded),
// and the favoured half, from landing blocks: a block favours go past when its targeted rectangle lies beyond the
// face, else stay back. A hit before the landing ending its stretch goes past when that landing is beyond; otherwise
// (that landing in front of the face, a hit after it, or a stretch no landing ends) the next landing block decides:
// the program's first later standing on another face than its latest by the stretch's end, else the first of the next
// anchors' faces it does not stand on (an area is beyond when all its regions are). With neither (past the goal), the
// guide point decides, else the objective direction. A face across Y (a top or underside) has no stay back.
// `by` (may be null) gets the rule that decided, for the debug events.
std::pair<std::optional<std::array<std::optional<double>, 4>>, Half> stay_back(
    const Face& face, const VariantInputs& inputs, const SceneGeometry& geometry,
    const std::vector<Standing>& standing, std::int64_t hit, std::int64_t end, FavouredBy* by) {
    const auto decided = [by](const char* rule, const std::optional<std::string>& on = std::nullopt) {
        if (by) *by = {rule, on};
    };
    if (face.axis == 1) {
        decided("top_or_underside");
        return {std::nullopt, Half::go_past};
    }
    const auto beyond = [&](const Standing& s) { return region_beyond(face, targeted(s, inputs.reference.value())); };
    const Standing* landing = nullptr;  // the latest standing by the stretch's end
    for (const Standing& s : standing)
        if (s.state <= end) landing = &s;
    std::optional<bool> back;
    // The hit's phase is its face's axis, after the Y move: a hit at tick end - 1 is after the landing.
    if (landing && landing->state == end && hit < end - 1 && beyond(*landing)) {
        back = false;
        decided("landing", landing->face);
    }
    for (const Standing& s : standing)
        if (!back && s.state > end && (!landing || s.face != landing->face)) {
            back = !beyond(s);
            decided("later_landing", s.face);
        }
    if (!back && inputs.next_anchors)
        for (const std::string& name : *inputs.next_anchors) {
            if (landing && name == landing->face) continue;
            const std::vector<Region>& regions = geometry.face(name).regions;
            back = !std::all_of(regions.begin(), regions.end(), [&](const Region& r) { return region_beyond(face, r); });
            decided("next_anchor", name);
            break;
        }
    if (!back && inputs.guide_point) {
        back = face.sign * ((*inputs.guide_point)[static_cast<std::size_t>(face.axis)] - face.plane) >= 0;
        decided("guide_point");
    } else if (!back && inputs.objective) {
        back = face.sign * objective_direction(*inputs.objective)[face.axis / 2] >= 0;
        decided("objective");
    }
    std::array<std::optional<double>, 4> half{};
    half[static_cast<std::size_t>(face.axis / 2 + (face.sign < 0 ? 2 : 0))] = face.plane;
    return {half, back.value_or(false) ? Half::stay_back : Half::go_past};
}

// The side above (direction 1) or below (-1) a feet height: it constrains nothing horizontally.
EncounterSide y_side(double plane, std::int64_t direction) {
    EncounterSide out;
    out.key = {{Axis::y, direction, plane}};
    out.axis = EncounterAxis::y;
    out.direction = direction;
    out.plane = std::optional<double>{plane};
    return out;
}

// Above the face's highest piece the player is below its feet, else below its lowest.
EncounterSide vertical_side(const std::vector<Piece>& pieces, double y_lo) {
    std::optional<double> below;
    for (const auto& p : pieces)
        if (p.y1 <= y_lo) below = below ? std::max(*below, p.y1) : p.y1;
    if (below) return y_side(*below, 1);
    double plane = pieces.front().y0;
    for (const auto& p : pieces) plane = std::min(plane, p.y0);
    return y_side(plane, -1);
}

// The hit part of a side face: the pieces holding the hit's horizontal coordinate, joined along y into the run that
// holds the hit height, as one piece spanning that run (its edges' flags are the run's ends'). None when no piece
// holds the hit (a hit position outside the cover).
std::optional<Piece> hit_part(const Face& face, const std::vector<Piece>& pieces, const std::array<double, 3>& hit) {
    const std::size_t h0 = face.axis == 0 ? 2 : 0;  // the piece box's horizontal tangent: Z for an X face, X for a Z face
    const double u = hit[h0], y = hit[1];
    std::vector<const Piece*> column;
    for (const auto& p : pieces)
        if (p.box[h0] <= u && u <= p.box[h0 + 3]) column.push_back(&p);
    std::optional<Piece> run;
    for (bool grew = true; grew;) {
        grew = false;
        for (const Piece* p : column) {
            const bool joins = run ? p->y0 <= run->y1 && run->y0 <= p->y1 : p->y0 <= y && y <= p->y1;
            if (!joins || (run && run->y0 <= p->y0 && p->y1 <= run->y1)) continue;
            if (!run) {
                run = *p;
            } else {
                if (p->y0 < run->y0) run->y0 = p->y0, run->closed[0] = p->closed[0];
                if (p->y1 > run->y1) run->y1 = p->y1, run->closed[1] = p->closed[1];
            }
            grew = true;
        }
    }
    return run;
}

enum class LandingSide { ambiguous, before, beyond };

// The landing ending a stretch at state `end` against a side face's plane, by its targeted rectangle: before when it
// lies in front of the face, beyond when behind it, else (straddling, or nothing stands at `end`) ambiguous.
LandingSide landing_side(const Face& face, const std::vector<Standing>& standing, std::int64_t end,
                         const VariantInputs& inputs) {
    const std::size_t lo = face.axis == 0 ? 0 : 1;  // a region [x0, z0, x1, z1]'s bounds on the face's axis
    for (const Standing& s : standing) {
        if (s.state != end) continue;
        const Region& r = targeted(s, inputs.reference.value());
        if (face.sign < 0 ? r[lo + 2] <= face.plane : r[lo] >= face.plane) return LandingSide::before;
        return region_beyond(face, r) ? LandingSide::beyond : LandingSide::ambiguous;
    }
    return LandingSide::ambiguous;
}

// The finite contact region precedes that input's horizontal movement: entry/exit geometry, never a new position
// pin at tick+1 (post-contact travel envelopes can extend beyond the support's footprint).
SpaceBox support_region(const VariantProfile& profile, const Envelopes& envelopes, std::int64_t tick) {
    for (const ContactEvent& e : profile.contact_events) {
        if (e.axis != Axis::y || e.direction != -1 || e.offset + 1 != tick || !e.regions) continue;
        const std::vector<Region>& regions = *e.regions;
        double x0 = regions[0][0], z0 = regions[0][1], x1 = regions[0][2], z1 = regions[0][3];
        for (const Region& r : regions) {
            x0 = std::min(x0, r[0]);
            z0 = std::min(z0, r[1]);
            x1 = std::max(x1, r[2]);
            z1 = std::max(z1, r[3]);
        }
        const double top = e.plane.value();  // the landing's support height
        return SpaceBox{{x0, x1}, {top, top}, {z0, z1}};
    }
    return envelopes.states.at(tick);
}

// Whether the player can reach a piece of the face during a move: its plane inside the piece (closed bounds).
Interaction region_query(std::int64_t tick, MovementPhase phase, const NumBox& box) {
    return phase_alternatives(tick, box, {phase}, false);
}

// The existing priority of a row set: the hitting solve's squared violation of each row, summed.
double violation(const ConstraintVariants& owner, const std::vector<ConstraintRow>& rows, const Envelopes& envelopes) {
    double total = 0.;
    for (const ConstraintRow& row : rows) {
        const double sign = row.cmp == Comparison::greater_equal ? 1 : -1;
        const double gap = sign * (row.rhs - owner.coordinate(row.mode, *row.t1, envelopes));
        total += std::max(0., gap) * std::max(0., gap);
    }
    return total;
}

}  // namespace

std::vector<std::pair<std::int64_t, std::int64_t>> landing_segments(const VariantProfile& profile,
                                                                     std::int64_t through) {
    // A query ending at an airborne head hit does not create a landing boundary.
    std::set<std::int64_t> cuts{0, through};
    for (const ContactEvent& e : profile.contact_events) {
        if (!ends_stretch(e)) continue;
        const std::int64_t cut = e.offset + 1;
        if (0 < cut && cut < through) cuts.insert(cut);
    }
    const auto end = std::min<std::int64_t>(through, static_cast<std::int64_t>(profile.grounded.size()));
    for (std::int64_t t = 1; t < end; ++t)
        if (profile.grounded[t] && !profile.grounded[t - 1]) cuts.insert(t);
    std::vector<std::int64_t> sorted(cuts.begin(), cuts.end());
    std::vector<std::pair<std::int64_t, std::int64_t>> out;
    for (std::size_t i = 0; i + 1 < sorted.size(); ++i) out.emplace_back(sorted[i], sorted[i + 1]);
    return out;
}

VariantProfile variant_profile(const Profile& profile) {
    return {profile.grounded, profile.contact_events, profile.case_events, profile.region_choices};
}

std::optional<ProgramEnding> program_ending(const VariantProfile& profile, const SceneGeometry& geometry,
                                            const std::vector<std::array<double, 2>>& positions, std::int64_t through) {
    // The final contact: the latest standing (a corner jump cancel or grind stands on no face of its own, so the
    // face it launched from, its last landing, stays final).
    const std::vector<Standing> standing = standings(profile, geometry, through);
    if (standing.empty()) return std::nullopt;
    const Standing& last = standing.back();
    ProgramEnding out;
    out.state = last.state;
    out.face = last.face;
    for (const auto& [b, e] : landing_segments(profile, through))
        if (b < last.state && last.state <= e) out.first = b;  // the stretch holding the move into that state
    out.rectangle = targeted(last, positions);
    return out;
}

bool deferred_clip(const Face& face, std::int64_t tick, const ProgramEnding& ending, const std::array<double, 2>& start) {
    if (tick < ending.first) return false;  // only the last movement waits
    const Region& r = ending.rectangle;
    if (face.axis != 1) return !region_beyond(face, r);
    // A top or underside waits unless its outline lies between the movement's start and the rectangle: a plane
    // separates the two with the start on the outline's side.
    Region outline{kInf, kInf, -kInf, -kInf};
    for (const Rect& c : face.cover)
        outline = {std::min(outline[0], c[0]), std::min(outline[1], c[1]), std::max(outline[2], c[2]),
                   std::max(outline[3], c[3])};
    for (std::size_t i = 0; i < 2; ++i)
        if ((outline[i + 2] <= r[i] && start[i] <= r[i]) || (outline[i] >= r[i + 2] && start[i] >= r[i + 2]))
            return false;
    return true;
}

std::vector<ConstraintRow> canonical_rows(const std::vector<ConstraintRow>& rows) {
    using Key = std::tuple<std::int64_t, ConstraintMode, Comparison>;
    std::vector<std::pair<Key, ConstraintRow>> bounds;
    for (const ConstraintRow& row : rows) {
        const Key key{*row.t1, row.mode, row.cmp};
        auto found = std::find_if(bounds.begin(), bounds.end(), [&](const auto& b) { return b.first == key; });
        if (found == bounds.end())
            bounds.emplace_back(key, row);
        else if (row.cmp == Comparison::greater_equal ? row.rhs > found->second.rhs : row.rhs < found->second.rhs)
            found->second = row;
    }
    std::stable_sort(bounds.begin(), bounds.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    std::vector<ConstraintRow> out;
    for (auto& [_, row] : bounds) out.push_back(std::move(row));
    return out;
}

bool rows_entailed(const Envelopes& envelopes, const std::vector<ConstraintRow>& selected,
                   const std::vector<ConstraintRow>& required) {
    std::vector<std::pair<std::pair<std::int64_t, ConstraintMode>, std::pair<double, double>>> bounds;
    auto lookup = [&](std::int64_t t, ConstraintMode mode) -> std::pair<double, double>& {
        for (auto& [key, value] : bounds)
            if (key.first == t && key.second == mode) return value;
        bounds.push_back({{t, mode}, range_of(envelopes.states.at(t), mode)});
        return bounds.back().second;
    };
    for (const ConstraintRow& row : selected) {
        auto& [lo, hi] = lookup(*row.t1, row.mode);
        if (row.cmp == Comparison::greater_equal) lo = std::max(lo, row.rhs);
        if (row.cmp == Comparison::less_equal) hi = std::min(hi, row.rhs);
    }
    for (const ConstraintRow& row : required) {
        const auto [lo, hi] = lookup(*row.t1, row.mode);
        // A range bound taken from a row sits kRowWidening outside it: within twice that, the row is implied.
        if ((row.cmp == Comparison::greater_equal && lo < row.rhs - 2 * kRowWidening) ||
            (row.cmp == Comparison::less_equal && hi > row.rhs + 2 * kRowWidening))
            return false;
    }
    return true;
}

VariantItem prepare_encounter(ConstraintVariants& owner, const VariantItem& item, const Envelopes& envelopes) {
    // Prepared atomically: a raised check leaves the unprocessed item resumable.
    if (item.phases) return item;
    const std::string& name = item.faces->at(0);
    const Face& face = owner.geometry().face(name);
    const std::vector<Piece> pieces = pieces_of(face);
    const VariantProfile& profile = owner.profile();
    std::vector<EncounterSide> sides;
    std::vector<EncounterPhase> phases;
    std::vector<std::array<std::int64_t, 2>> vertical_clear, excluded_faces;
    std::vector<std::tuple<std::int64_t, std::vector<std::int64_t>>> covered;
    std::vector<std::int64_t> uncertain_at;

    auto index = [&](EncounterSide side) -> std::int64_t {
        for (std::size_t i = 0; i < sides.size(); ++i)
            if (sides[i].key == side.key) return static_cast<std::int64_t>(i);
        sides.push_back(std::move(side));
        return static_cast<std::int64_t>(sides.size()) - 1;
    };
    auto cover_of = [&](const std::vector<std::size_t>& subset) {
        std::vector<Rect> cover;
        for (auto k : subset) cover.push_back(pieces[k].rect);
        return cover;
    };
    auto sides_of = [&](const std::vector<Rect>& cover) {
        std::vector<std::int64_t> out;
        for (const FaceSide& s : face_sides(face, cover)) out.push_back(index(encounter_side(s)));
        return out;
    };
    auto boundary = [&](std::int64_t tick) {
        const SpaceBox bounds = support_region(profile, envelopes, tick);
        const auto [y_lo, y_hi] = range_of(bounds, ConstraintMode::y);
        const auto at_height = active(face, pieces, MovementPhase::y, y_lo, y_hi);
        if (at_height.empty()) return std::vector<std::int64_t>{index(vertical_side(pieces, y_lo))};
        std::vector<std::int64_t> out;
        for (auto i : sides_of(cover_of(at_height)))
            if (reaches(sides[i], bounds)) out.push_back(i);
        return out;
    };
    const auto entry = boundary(*item.begin);
    const auto exit = boundary(*item.end);
    std::set<std::int64_t> uncertain;
    for (const CaseEvent& e : profile.case_events) uncertain.insert(e.input);
    if (envelopes.model && envelopes.model->vertical)
        for (const VerticalContact& c : envelopes.model->vertical->contacts)
            if (c.movement_case) uncertain.insert(c.state - 1);
    // The switch window, where corners and over/under may sit (a side face): the hit's stretch when the landing ending
    // it lies beyond the face; the next stretch, from the first position after the landing, when it lies before the
    // face; else the generator's whole horizon. Corners start at `start` and climb both ways, or forward only.
    const std::int64_t begin = *item.begin, end = *item.end, hit = *item.hit_tick;
    std::int64_t lo = begin, hi = end - 1, start = hit;
    bool forward = false;
    const int along = face.axis == 0 ? 1 : 2;  // the move crossing a side face, as a phase index
    const std::vector<Standing> standing = standings(profile, owner.geometry(), owner.through());
    if (face.axis != 1) {
        const LandingSide side = landing_side(face, standing, end, owner.inputs());
        if (side == LandingSide::before) {
            start = face.axis == 2 ? end - 1 : end;  // x(L + 1) for a z-facing face; x and z at L + 1 for an x-facing
            forward = true;
            lo = start;
            hi = start - 1;  // empty unless the next stretch is within the horizon
            for (const auto& [b, e] : landing_segments(profile, owner.through()))
                if (b == end) hi = e - 1;
        } else if (side == LandingSide::ambiguous) {
            lo = 0;
            hi = owner.through() - 1;
        }
    }
    const std::optional<Piece> part = face.axis == 1 ? std::nullopt : hit_part(face, pieces, *item.hit_position);
    std::set<std::int64_t> required_x, required_z;
    for (std::int64_t tick = std::min(begin, lo); tick <= std::max(end - 1, hi); ++tick) {
        const bool extra = tick < begin || tick >= end;  // a window move outside the stretch: for corners only
        for (int p = 0; p < 3; ++p) {
            const MovementPhase phase = kPhases[p];
            if (face.axis == 1 && p != 0) continue;  // only a Y move crosses a top or underside
            if (extra && (p != along || tick < lo || tick > hi)) continue;
            owner.check();
            owner.metric("phaseChecks");
            const std::int64_t at_phase = 3 * tick + p;
            const PhaseBoxes& boxes = envelopes.phases.at(tick);
            const SpaceBox& bounds = phase == MovementPhase::y ? boxes.y : phase == MovementPhase::x ? boxes.x : boxes.z;
            const auto [y_lo, y_hi] = range_of(bounds, ConstraintMode::y);
            const auto at_height = active(face, pieces, phase, y_lo, y_hi);
            if (at_height.empty() && extra) continue;
            if (at_height.empty()) {
                const std::int64_t vertical = index(vertical_side(pieces, y_lo));
                vertical_clear.push_back({at_phase, vertical});
                covered.emplace_back(at_phase, std::vector<std::int64_t>{vertical});
                owner.metric("excludedPhases");
                continue;
            }
            // The part of each piece the player can reach during this move: the piece clipped to the move's horizontal
            // reach, then proved reachable by the envelope. The sides are built around those parts only.
            std::vector<Piece> reachable;
            std::vector<Interaction> queries;
            for (auto k : at_height) {
                Piece reach = pieces[k];
                const auto [x_lo, x_hi] = range_of(bounds, ConstraintMode::x);
                const auto [z_lo, z_hi] = range_of(bounds, ConstraintMode::z);
                reach.box[0] = std::max(reach.box[0], x_lo);
                reach.box[3] = std::min(reach.box[3], x_hi);
                reach.box[2] = std::max(reach.box[2], z_lo);
                reach.box[5] = std::min(reach.box[5], z_hi);
                if (reach.box[0] > reach.box[3] || reach.box[2] > reach.box[5]) continue;
                const NumBox& b = reach.box;
                reach.rect = face.axis == 0   ? Rect{b[1], b[2], b[4], b[5]}
                             : face.axis == 1 ? Rect{b[0], b[2], b[3], b[5]}
                                              : Rect{b[0], b[1], b[3], b[4]};
                queries.push_back(region_query(tick, phase, reach.box));
                reachable.push_back(std::move(reach));
            }
            const std::vector<ReachVerdict> checks = interaction_reachability_many(envelopes, queries);
            for (std::size_t n = reachable.size(); n-- > 0;)
                if (checks[n].ruled_out) reachable.erase(reachable.begin() + static_cast<std::ptrdiff_t>(n));
            if (reachable.empty() && extra) continue;
            if (reachable.empty()) {
                std::vector<std::int64_t> certain;
                for (auto i : sides_of(cover_of(at_height)))
                    if (satisfied(sides[i], bounds)) certain.push_back(i);
                covered.emplace_back(at_phase, certain);
                owner.metric("excludedPhases");
                continue;
            }
            if (uncertain.count(tick)) {
                // Named cases have extra internal probes that neither realized endpoints nor sweep rows specify:
                // keep the unknown for the named-case scene replay to judge.
                if (extra) continue;
                uncertain_at.push_back(at_phase);
                owner.metric("uncertainPhases");
                continue;
            }
            const auto states_x = phase_states(tick, phase, Axis::x), states_z = phase_states(tick, phase, Axis::z);
            std::vector<std::pair<std::int64_t, std::vector<ConstraintRow>>> faces;
            std::vector<Rect> reachable_cover;
            for (const auto& r : reachable) reachable_cover.push_back(r.rect);
            for (auto i : sides_of(reachable_cover)) {
                std::vector<ConstraintRow> rows;
                for (const SideBound& bound : sides[i].bounds)
                    for (auto t : bound.axis == Axis::x ? states_x : states_z)
                        rows.push_back(owner.face_row(bound, t, name));
                faces.emplace_back(i, std::move(rows));
            }
            std::vector<Interaction> face_queries;
            for (const auto& [_, rows] : faces) face_queries.push_back({rows, {}, {}});
            const std::vector<ReachVerdict> face_checks = interaction_reachability_many(envelopes, face_queries);
            EncounterPhase entry_phase;
            entry_phase.at = at_phase;
            entry_phase.extra = extra;
            for (std::size_t n = 0; n < faces.size(); ++n) {
                const auto& [i, rows] = faces[n];
                entry_phase.sides.push_back(i);  // every side of the move, offered or not
                if (face_checks[n].ruled_out) {
                    owner.metric("excludedFaces");
                    excluded_faces.push_back({at_phase, i});
                    continue;
                }
                entry_phase.options[std::to_string(i)] = rows;
                entry_phase.costs[std::to_string(i)] = rows.empty() ? 0. : violation(owner, rows, envelopes);
            }
            if (!extra) {
                required_x.insert(states_x.begin(), states_x.end());
                required_z.insert(states_z.begin(), states_z.end());
            }
            phases.push_back(std::move(entry_phase));
        }
    }
    // The moves a corner may sit on: each window move along the face's axis that can cross its plane where the face is
    // at the player's height, with the sides of its whole cover there. A corner only has to get past an end, so its sides are the face's real
    // ends, not the part the move can reach, and a move already past one counts. An end is not offered on a move whose
    // previous one is already wholly past it: a corner there is staying back.
    std::vector<EncounterPhase> corner_moves;
    if (face.axis != 1) {
        const auto along_move = [&](std::int64_t tick) -> const SpaceBox& {
            return along == 1 ? envelopes.phases.at(tick).x : envelopes.phases.at(tick).z;
        };
        for (std::int64_t tick = lo; tick <= hi; ++tick) {
            if (uncertain.count(tick)) continue;
            owner.check();
            const auto [a_lo, a_hi] = range_of(along_move(tick), face.axis == 0 ? ConstraintMode::x : ConstraintMode::z);
            if (face.plane < a_lo || face.plane > a_hi) continue;
            const auto [y_lo, y_hi] = range_of(along_move(tick), ConstraintMode::y);
            const auto at_height = active(face, pieces, kPhases[along], y_lo, y_hi);
            if (at_height.empty()) continue;
            EncounterPhase move;
            move.at = 3 * tick + along;
            for (auto i : sides_of(cover_of(at_height)))
                if (tick == 0 || !satisfied(sides[i], along_move(tick - 1))) move.sides.push_back(i);
            corner_moves.push_back(std::move(move));
        }
    }
    std::vector<std::tuple<std::int64_t, MovementPhase>> possible;
    for (const EncounterPhase& p : phases)
        if (!p.extra) possible.emplace_back(p.at / 3, kPhases[p.at % 3]);
    VariantItem result = item;
    if (face.axis != 1) result.corner_moves = std::move(corner_moves);
    // Over or under the hit part: the sides above its top and below its bottom.
    if (part)
        result.hit_part = HitPart{part->y0, part->y1, part->closed, index(y_side(part->y1, 1)),
                                  index(y_side(part->y0, -1))};
    // A top or underside's ways off it, as the walk-off leaves a footprint: past each edge of its cover's bounding box.
    if (face.axis == 1) {
        Region edge{kInf, kInf, -kInf, -kInf};  // x0, z0, x1, z1
        for (const Rect& r : face.cover)
            for (std::size_t k = 0; k < 4; ++k)
                if (k < 2 ? r[k] < edge[k] : r[k] > edge[k]) edge[k] = r[k];
        OrderedMap<std::int64_t> leave;
        for (const auto& [axis, direction, k] : {std::tuple<Axis, int, std::size_t>{Axis::x, -1, 0}, {Axis::x, 1, 2},
                                                 {Axis::z, -1, 1}, {Axis::z, 1, 3}}) {
            Rect bounds{-kInf, -kInf, kInf, kInf};
            bounds[axis == Axis::x ? (direction < 0 ? 2 : 0) : (direction < 0 ? 3 : 1)] = edge[k];
            const FaceSide side{{SideBound{axis, direction, edge[k]}}, bounds};
            leave[std::string(axis == Axis::x ? "X" : "Z") + (direction < 0 ? "-" : "+")] = index(encounter_side(side));
        }
        result.leave_sides = std::move(leave);
        result.footprint = edge;
    }
    result.sides = sides;
    result.phases = phases;
    result.vertical_clear = vertical_clear;
    result.covered_phases = covered;
    result.uncertain = uncertain_at;
    result.excluded_faces = excluded_faces;
    result.entry_faces = entry;
    result.exit_faces = exit;
    result.required = RequiredStates{{required_x.begin(), required_x.end()}, {required_z.begin(), required_z.end()}};
    result.possible_phases = possible;
    result.window = std::array<std::int64_t, 2>{lo, hi};
    result.start = start;
    result.forward = forward;
    FavouredBy by;
    const auto [stay, favoured] =
        stay_back(face, owner.inputs(), owner.geometry(), standing, hit, end, owner.inputs().debug ? &by : nullptr);
    result.stay_back = stay;
    result.favoured = favoured;
    if (owner.inputs().debug) result.favoured_by = by;
    auto& state = owner.mutable_state();
    const std::array<std::int64_t, 2> segment{begin, end};
    if (!uncertain_at.empty()) {
        const UncertainInteraction record{*item.faces, segment, uncertain_at};
        if (std::none_of(state.uncertain_interactions.begin(), state.uncertain_interactions.end(),
                         [&](const UncertainInteraction& u) {
                             return u.faces == record.faces && u.segment == record.segment && u.phases == record.phases;
                         }))
            state.uncertain_interactions.push_back(record);
    }
    state.encounter_log.push_back({*item.faces, *item.owner, favoured, hit, {lo, hi}, start, forward, segment, sides,
                                   possible, covered, excluded_faces, vertical_clear, uncertain_at});
    owner.metric("preparedEncounters");
    return result;
}

Value to_value(const EncounterSide& side) { return codec::encode(side); }
Value to_value(const VariantItem& item) { return codec::encode(item); }

namespace {

using Spans = std::vector<std::array<std::int64_t, 3>>;  // [first phase, last phase, side index]

Passage describe(const VariantItem& item, const Spans& spans) {
    // Exact phase spans are diagnostic truth; integer gates remain convenient labels for consumers that display a
    // tick. Generated rows are never rebuilt from these labels.
    std::vector<std::pair<std::int64_t, std::int64_t>> timeline;
    for (const auto& [a, b, f] : spans) {
        bool first = false;
        for (const EncounterPhase& p : *item.phases) {
            if (a <= p.at && p.at <= b) timeline.emplace_back(p.at, f);
            first = first || p.at == a;
        }
        if (!first) timeline.emplace_back(a, f);  // an over/under corner sits on a clear phase
    }
    const std::vector<std::int64_t>& entry = *item.entry_faces;
    if (!spans.empty() && entry.size() == 1 && !same(item, entry[0], spans[0][2]))
        // Geometric entry is already covered before the first emitted row; its phase is the selected landing.
        timeline.insert(timeline.begin(), {std::max<std::int64_t>(0, 3 * *item.begin - 1), entry[0]});
    const std::int64_t last = spans.empty() ? 0 : spans.back()[1];
    for (const auto& [at_phase, certain] : *item.covered_phases)
        if (!spans.empty() && timeline[0].first < at_phase && at_phase < last && certain.size() == 1)
            timeline.emplace_back(at_phase, certain[0]);
    for (const auto& [a, f] : *item.vertical_clear)
        if (!spans.empty() && timeline[0].first < a && a <= last) timeline.emplace_back(a, f);
    for (const auto& [a, f] : *item.vertical_clear) {
        if (!spans.empty() && a > last) {
            timeline.emplace_back(a, f);
            break;
        }
    }
    // By phase only: a corner's two sides share one phase and keep their spans' order (the face's side first).
    std::stable_sort(timeline.begin(), timeline.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    std::vector<std::int64_t> chosen, switches;
    for (const auto& [a, face] : timeline) {
        if (chosen.empty() || !same(item, chosen.back(), face)) {
            chosen.push_back(face);
            switches.push_back(a);
        }
    }
    const std::vector<EncounterSide>& sides = *item.sides;
    Passage p;
    p.owner = *item.owner;
    p.segment = {*item.begin, *item.end};
    for (auto i : chosen) p.faces.push_back(sides.at(i));
    for (std::size_t n = 1; n < switches.size(); ++n) {
        p.gates.push_back(switches[n] / 3);
        p.switch_phases.push_back(switches[n]);
    }
    for (const auto& [a, b, f] : spans) p.phase_spans.emplace_back(a, b, sides.at(f).key);
    for (auto i : entry) p.entry_faces.push_back(sides.at(i));
    for (auto i : *item.exit_faces) p.exit_faces.push_back(sides.at(i));
    p.kind = passage_kind(p.faces);
    p.blockage_counts = blockage_counts(p.faces);
    p.blockage_count = std::max<std::int64_t>(0, static_cast<std::int64_t>(p.faces.size()) - 1);
    return p;
}

// Stay back: every chosen side lies within the face's outward half-plane, and the face is still at the player's height
// after the last row (a face clear to the end of the stretch is gone past, over or under it).
bool stays_back(const VariantItem& item, const Spans& spans) {
    if (!item.stay_back) return false;
    const std::int64_t last = spans.back()[1];
    for (const auto& [a, f] : *item.vertical_clear)
        if (a > last) return false;
    const Region outer = region(*item.stay_back);
    return std::all_of(spans.begin(), spans.end(),
                       [&](const auto& s) { return region_within(outer, region(side_at(item, s[2]))); });
}

// The item's options, next one last (encounter_option pops from the back). H is the face's own side (the side within
// its outward half-plane) and A the axis it faces along: only a move along A crosses the face.
// - Go away (side faces): H's existing rows on every move where the face is at the player's height (both ends of each
//   move); a move whose side the rows so far already prove needs none.
// - Go past one corner at tick k: where tick k's A move starts, the player both in front of the face (H) and past one
//   of its real ends or in a gap (an edge side E), overshooting allowed. The two sides' bounds on that one position,
//   nothing before or after.
// - Over or under, per run of moves clear of the face: in front of it where the run's first A move starts.
// - A top or underside (no H): beside it, one option per side, at its first Y move that crosses it and that the
//   envelope does not already settle.
// Corners and over/under are climbed families on the item's switch window (prepare_encounter). A corner family is one
// direction along the face and one opening in it (the nearest to the hit, the next, ...): at each tick it sits past
// that opening at that tick's height, built where its own rows are reachable. It starts at the window's start, or,
// when it has no corner there, at its first later one, climbing forward only. Over/under holds the in-front row from
// the first tick after the hit where the hit part is below or above the player, climbing forward.
// Order: each family's start first; then the existing priority (the hitting solve's squared violation of the rows),
// fewer sides, a later corner.
std::vector<EncounterOption> build_options(ConstraintVariants& owner, const VariantItem& item,
                                           const Envelopes& envelopes) {
    const std::vector<EncounterPhase>& phases = *item.phases;
    const std::size_t n = phases.size();
    struct Built {
        bool start;
        double cost;
        int sides;
        std::int64_t switch_at;
        std::string key;
        EncounterOption option;
    };
    std::vector<Built> built;
    const bool debug = static_cast<bool>(owner.inputs().debug);
    Object debug_fields;  // the encounter debug event's build-specific fields
    auto add = [&](const std::vector<ConstraintRow>& rows, Spans spans, double cost, int sides, std::int64_t switch_at,
                   const std::optional<WayPastFamily>& family = std::nullopt, bool start = true, bool forward = false,
                   std::vector<ConstraintRow> hit_rows = {}) {
        std::vector<ConstraintRow> canonical = canonical_rows(rows);
        if (canonical.empty()) spans.clear();  // no rows, no passage
        std::string key = owner.effective_key(canonical);
        built.push_back({start, cost, sides, switch_at, std::move(key),
                         {std::move(canonical), std::move(spans), family, switch_at / 3, forward, std::move(hit_rows)}});
        owner.metric("optionsBuilt");
    };
    auto proved = [&](const std::vector<ConstraintRow>& rows, std::size_t i) {
        const auto& offered = phases[i].options.items;
        return std::any_of(offered.begin(), offered.end(),
                           [&](const auto& s) { return rows_entailed(envelopes, rows, s.second); });
    };
    auto joined = [](const std::vector<ConstraintRow>& rows, const std::vector<ConstraintRow>& more) {
        std::vector<ConstraintRow> out = rows;
        out.insert(out.end(), more.begin(), more.end());
        return canonical_rows(out);
    };
    auto reachable = [&](const std::vector<ConstraintRow>& rows) {
        return !interaction_reachability(envelopes, {rows, {}, {}}).ruled_out;
    };
    const std::string& face = item.faces->at(0);
    // A side's bounds on the one position where tick k's move along `axis` starts.
    auto corner_rows = [&](std::int64_t side, std::int64_t tick, MovementPhase move) {
        std::vector<ConstraintRow> rows;
        for (const SideBound& bound : side_at(item, side).bounds) {
            const auto states = phase_states(tick, move, bound.axis);
            rows.push_back(owner.face_row(bound, *std::min_element(states.begin(), states.end()), face));
        }
        return canonical_rows(rows);
    };
    if (!item.stay_back) {
        // A top or underside: beside it at the Y move that hit it (else the first one the envelope does not settle),
        // leaving by the walk-off's faces toward the landing ending the hit's jump; a face whose row is unreachable is
        // blocked.
        const std::int64_t hit = *item.hit_tick;
        std::optional<std::size_t> target;
        for (std::size_t i = 0; i < n && !target; ++i)
            if (phases[i].at == 3 * hit && !proved({}, i)) target = i;
        for (std::size_t i = 0; i < n && !target; ++i) {
            owner.check();
            if (!proved({}, i)) target = i;
        }
        if (!target) {
            add({}, {}, 0., 0, 0);
        } else {
            const std::int64_t a = phases[*target].at;
            const Region& footprint = *item.footprint;
            std::optional<Region> landing;
            for (const ContactEvent& e : owner.profile().contact_events) {
                if (landing || e.role != ContactRole::landing || e.offset < hit || !e.regions) continue;
                landing = Region{kInf, kInf, -kInf, -kInf};
                for (const Region& r : *e.regions)
                    for (std::size_t k = 0; k < 2; ++k) {
                        (*landing)[k] = std::min((*landing)[k], r[k]);
                        (*landing)[k + 2] = std::max((*landing)[k + 2], r[k + 2]);
                    }
            }
            // Overlapping: every face, nearest the move's start first (as the walk-off orders its rows).
            const SpaceBox& state = envelopes.states.at(a / 3);
            const double centre[2] = {(state.x[0] + state.x[1]) / 2, (state.z[0] + state.z[1]) / 2};
            std::vector<std::pair<double, LeaveFace>> near;
            for (std::size_t k = 0; k < 4; ++k)
                near.push_back({std::fabs(centre[k % 2] - footprint[k]), {k % 2 ? Axis::z : Axis::x, k < 2 ? -1 : 1}});
            std::stable_sort(near.begin(), near.end(), [](const auto& x, const auto& y) { return x.first < y.first; });
            std::vector<LeaveFace> overlap;
            for (const auto& [_, face_dir] : near) overlap.push_back(face_dir);
            const OrderedMap<std::int64_t>& leave = *item.leave_sides;
            for (const auto& set : leave_sets(footprint, landing, overlap).sets) {
                bool open = false;
                for (const auto& [axis, direction] : set) {
                    const std::int64_t side =
                        *leave.find(std::string(axis == Axis::x ? "X" : "Z") + (direction < 0 ? "-" : "+"));
                    const std::vector<ConstraintRow> rows = corner_rows(side, a / 3, MovementPhase::y);
                    if (!reachable(rows)) continue;
                    open = true;
                    add(rows, {{a, a, side}}, violation(owner, rows, envelopes), 1, a);
                }
                if (open) break;
            }
        }
    } else {
        const Region half = region(*item.stay_back);
        const bool x_face = (*item.stay_back)[0] || (*item.stay_back)[2];
        const MovementPhase axis = x_face ? MovementPhase::x : MovementPhase::z;
        const std::int64_t along = x_face ? 1 : 2;  // the face's axis as a phase index
        auto own = [&](const EncounterPhase& phase) -> std::optional<std::string> {
            for (const auto& [side, _] : phase.options.items)
                if (region_within(half, region(side_at(item, std::stoll(side))))) return side;
            return std::nullopt;
        };
        // Go away.
        std::vector<ConstraintRow> rows;
        Spans spans;
        std::optional<std::pair<std::int64_t, std::string>> open;  // the current H span's first phase and side
        std::int64_t open_to = 0;
        double paid = 0.;
        bool reached_end = true;
        const auto stopped = [&](std::size_t i, const char* why) {  // where and why go away was not built
            reached_end = false;
            if (debug) debug_fields.emplace_back("goAwayStop", object({{"phase", integer_value(phases[i].at)},
                                                                     {"reason", text(why)}}));
        };
        auto spans_now = [&] {
            Spans out = spans;
            if (open) out.push_back({open->first, open_to, std::stoll(open->second)});
            return out;
        };
        for (std::size_t i = 0; i < n; ++i) {
            owner.check();
            if (phases[i].extra) continue;  // stay back holds the hit's stretch only
            const std::optional<std::string> h = own(phases[i]);
            bool h_phase = h && rows_entailed(envelopes, rows, *phases[i].options.find(*h));
            if (!h_phase && !proved(rows, i)) {
                if (!h) {
                    stopped(i, "no_own_side");
                    break;
                }
                std::vector<ConstraintRow> with_h = joined(rows, *phases[i].options.find(*h));
                if (!reachable(with_h)) {
                    stopped(i, "unreachable");
                    break;
                }
                rows = std::move(with_h);
                paid += *phases[i].costs.find(*h);
                h_phase = true;
            }
            if (h_phase) {
                if (open && open->second != *h) {
                    spans.push_back({open->first, open_to, std::stoll(open->second)});
                    open.reset();
                }
                if (!open) open.emplace(phases[i].at, *h);
                open_to = phases[i].at;
            } else if (open) {
                spans.push_back({open->first, open_to, std::stoll(open->second)});
                open.reset();
            }
        }
        if (reached_end) add(rows, spans_now(), paid, 1, std::numeric_limits<std::int64_t>::max());
        std::optional<std::int64_t> h_side;
        for (std::size_t s = 0; s < item.sides->size(); ++s)
            if (region_within(half, region(side_at(item, static_cast<std::int64_t>(s))))) h_side = static_cast<std::int64_t>(s);
        const std::int64_t lo = (*item.window)[0], hi = (*item.window)[1], start = *item.start;
        const std::int64_t hit = *item.hit_tick;
        const bool forward = *item.forward;
        // Go past one corner. Each candidate: a corner move (prepare_encounter) and an opening of the face's cover on one
        // side of the hit along the face (a side touching the face's half-plane without lying in it).
        const std::size_t t0 = x_face ? 1 : 0;  // a region [x0, z0, x1, z1]'s bounds along the face
        const double u = (*item.hit_position)[x_face ? 2 : 0];
        struct Corner {
            std::int64_t direction, ordinal, at, side;
            std::vector<ConstraintRow> rows, hit_rows;  // its rows, and the hit face's alone
        };
        std::vector<Corner> corners;
        std::vector<Interaction> queries;
        for (const EncounterPhase& move : *item.corner_moves) {
            if (!h_side) break;
            owner.check();
            const std::int64_t a = move.at;
            std::vector<std::pair<double, std::int64_t>> openings[2];  // -/+ along the face: (distance from the hit, side)
            for (const std::int64_t s : move.sides) {
                const Region r = region(side_at(item, s));
                if (region_within(half, r) || !intersects(half, r)) continue;
                if (r[t0] >= u) openings[1].emplace_back(r[t0] - u, s);
                else if (r[t0 + 2] <= u) openings[0].emplace_back(u - r[t0 + 2], s);
            }
            for (int k = 0; k < 2; ++k) {
                std::stable_sort(openings[k].begin(), openings[k].end());
                for (std::size_t o = 0; o < openings[k].size(); ++o) {
                    const std::int64_t s = openings[k][o].second;
                    std::vector<ConstraintRow> hit_rows = corner_rows(*h_side, a / 3, axis);
                    std::vector<ConstraintRow> corner = joined(hit_rows, corner_rows(s, a / 3, axis));
                    queries.push_back({corner, {}, {}});
                    corners.push_back({k ? 1 : -1, static_cast<std::int64_t>(o), a, s, std::move(corner), std::move(hit_rows)});
                }
            }
        }
        const std::vector<ReachVerdict> checks =
            queries.empty() ? std::vector<ReachVerdict>{} : interaction_reachability_many(envelopes, queries);
        std::vector<std::pair<std::int64_t, std::int64_t>> families;  // (direction, ordinal), first seen
        Array ruled_out;
        for (std::size_t c = 0; c < corners.size(); ++c) {
            if (checks[c].ruled_out) {
                owner.metric("optionsRuledOut");
                if (debug)
                    ruled_out.push_back(object({{"tick", integer_value(corners[c].at / 3)},
                                                {"direction", integer_value(corners[c].direction)},
                                                {"ordinal", integer_value(corners[c].ordinal)},
                                                {"rows", codec::encode(corners[c].rows)}}));
                continue;
            }
            const std::pair<std::int64_t, std::int64_t> f{corners[c].direction, corners[c].ordinal};
            if (std::find(families.begin(), families.end(), f) == families.end()) families.push_back(f);
        }
        if (debug) debug_fields.emplace_back("cornersRuledOut", array(std::move(ruled_out)));
        for (const auto& [direction, ordinal] : families) {
            std::vector<const Corner*> ticks;
            for (std::size_t c = 0; c < corners.size(); ++c)
                if (!checks[c].ruled_out && corners[c].direction == direction && corners[c].ordinal == ordinal)
                    ticks.push_back(&corners[c]);
            // No corner at the start: the first later one starts, climbing forward (rule 3b).
            const Corner* first = nullptr;
            for (const Corner* c : ticks)
                if (c->at / 3 >= start && (!first || c->at < first->at)) first = c;
            if (!first) continue;
            const bool ahead = forward || first->at / 3 != start;
            const WayPastFamily family{WayPastKind::corner, side_at(item, *h_side).key, direction, ordinal};
            for (const Corner* c : ticks) {
                if (ahead && c->at < first->at) continue;
                add(c->rows, {{c->at, c->at, *h_side}, {c->at, c->at, c->side}}, violation(owner, c->rows, envelopes),
                    2, c->at, family, c == first, ahead, c->hit_rows);
            }
        }
        // Over or under the hit part: the in-front row from the first tick after the hit (from the start, for a window
        // after the landing) whose move along the face has the hit part below or above the player, on while it stays so.
        if (item.hit_part && h_side) {
            const HitPart& part = *item.hit_part;
            std::int64_t kind = 0, first = 0;
            for (std::int64_t k = std::max(lo, forward ? start : hit + 1); k <= hi; ++k) {
                owner.check();
                const PhaseBoxes& boxes = envelopes.phases.at(k);
                const auto [y_lo, y_hi] = range_of(along == 1 ? boxes.x : boxes.z, ConstraintMode::y);
                const std::int64_t now = (part.closed[1] ? y_lo > part.top : y_lo >= part.top)          ? 1
                                         : (part.closed[0] ? y_hi < part.bottom : y_hi <= part.bottom) ? -1
                                                                                                       : 0;
                if (!kind) {
                    if (!now) continue;
                    kind = now;
                    first = k;
                } else if (now != kind) {
                    break;
                }
                const std::int64_t a = 3 * k + along;
                const std::vector<ConstraintRow> corner = corner_rows(*h_side, k, axis);
                const WayPastFamily family{kind > 0 ? WayPastKind::over : WayPastKind::under,
                                           side_at(item, *h_side).key, std::nullopt, std::nullopt};
                add(corner, {{a, a, *h_side}, {a, a, kind > 0 ? part.over : part.under}},
                    violation(owner, corner, envelopes), 1, a, family, k == first, true, corner);
            }
        }
    }
    std::stable_sort(built.begin(), built.end(), [](const Built& a, const Built& b) {
        return std::tie(a.start, b.cost, b.sides, a.switch_at, b.key) < std::tie(b.start, a.cost, a.sides, b.switch_at, a.key);
    });
    if (debug) {
        Array options;  // in pop order: encounter_option takes the last first
        for (auto b = built.rbegin(); b != built.rend(); ++b) {
            const EncounterOption& o = b->option;
            Object option{{"kind", text(o.family                ? std::string(codec::enum_name(o.family->kind))
                                        : o.rows.empty()        ? "none"
                                        : item.stay_back        ? "go_away"
                                                                : "beside")},
                          {"start", boolean(b->start)},
                          {"cost", real(b->cost)},
                          {"rows", codec::encode(o.rows)}};
            if (o.family) {
                option.emplace_back("tick", integer_value(o.switch_tick));
                if (o.family->direction) option.emplace_back("direction", integer_value(*o.family->direction));
                if (o.family->ordinal) option.emplace_back("ordinal", integer_value(*o.family->ordinal));
            }
            options.push_back(object(std::move(option)));
        }
        Object fields{{"faces", codec::encode(*item.faces)},
                      {"hitTick", codec::encode(item.hit_tick)},
                      {"hitPosition", codec::encode(item.hit_position)},
                      {"stretch", array({codec::encode(item.begin), codec::encode(item.end)})},
                      {"window", codec::encode(item.window)},
                      {"start", codec::encode(item.start)},
                      {"forward", codec::encode(item.forward)},
                      {"favoured", codec::encode(item.favoured)},
                      {"options", array(std::move(options))}};
        if (item.favoured_by) {
            fields.emplace_back("favouredBy", text(item.favoured_by->rule));
            if (item.favoured_by->face) fields.emplace_back("favouredByFace", text(*item.favoured_by->face));
        }
        for (auto& f : debug_fields) fields.push_back(std::move(f));
        owner.inputs().debug("encounter", std::move(fields));
    }
    std::vector<EncounterOption> out;
    for (auto& b : built) out.push_back(std::move(b.option));
    return out;
}

}  // namespace

std::optional<VariantOption> encounter_option(ConstraintVariants& owner, const VariantItem& unprepared,
                                              VariantCursor& cursor, const Envelopes& envelopes) {
    const VariantItem item = prepare_encounter(owner, unprepared, envelopes);
    // Built whole, then published: an interrupted build leaves the cursor unbuilt.
    if (!cursor.pending) cursor.pending = build_options(owner, item, envelopes);
    if (!cursor.completed) cursor.completed.emplace();
    auto& state = owner.mutable_state();
    const auto leaf = [&](const EncounterOption& o, const char* fate, const std::optional<Half>& half = std::nullopt) {
        if (!owner.inputs().debug) return;
        Object fields{{"faces", codec::encode(*item.faces)}, {"rows", codec::encode(o.rows)}, {"fate", text(fate)}};
        if (half) fields.emplace_back("half", codec::encode(*half));
        owner.inputs().debug("option", std::move(fields));
    };
    while (!cursor.pending->empty()) {
        owner.check();
        const EncounterOption next = std::move(cursor.pending->back());
        cursor.pending->pop_back();
        owner.metric("optionLeaves");
        const std::string key = owner.effective_key(next.rows);
        if (std::find(cursor.completed->begin(), cursor.completed->end(), key) != cursor.completed->end()) {
            owner.metric("duplicateOptions");
            state.dropped_options.push_back(
                {*item.faces, {*item.begin, *item.end}, DropReason::duplicate, next.rows});
            leaf(next, "duplicate");
            continue;
        }
        if (interaction_reachability(envelopes, {next.rows, {}, {}}).ruled_out) {
            owner.metric("optionsRuledOut");
            leaf(next, "ruled_out");
            continue;
        }
        cursor.completed->push_back(key);
        VariantOption option;
        option.rows = next.rows;
        if (next.family) {  // a climbed way past
            option.passage = describe(item, next.spans);
            option.family = next.family;
            option.switches = std::vector<std::int64_t>{next.switch_tick};
            option.forward = next.forward;
            option.hit_rows = next.hit_rows;
            // A corner's spans: its face's own side, then the side it turns onto.
            if (next.family->kind == WayPastKind::corner) option.turned = side_at(item, next.spans.back()[2]).key;
            owner.metric("waysPast");
            option.half = Half::go_past;
        } else if (!next.spans.empty()) {
            option.passage = describe(item, next.spans);
            const bool back = stays_back(item, next.spans);
            owner.metric(back ? "stayBack" : "waysPast");
            option.half = back ? Half::stay_back : Half::go_past;
        }
        leaf(next, "offered", option.half);
        return option;
    }
    return std::nullopt;
}

}  // namespace pkc
