// The avoidance options for one face a solve hit, in a selected landing segment: stay back (the face's side on the
// hit's run, its moves at the face's height around the hit) or go past one corner (one position in front of the face
// and in one of its openings).
#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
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
#include "pkc/heuristics/stepping.hpp"
#include "pkc/movement/contact_combinations.hpp"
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

// Whether `bounds` lies wholly on a side, given by its bounding planes.
bool satisfied(const std::vector<SideBound>& side, const SpaceBox& bounds) {
    for (const SideBound& bound : side) {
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

// Whether tick `tick` of the path walks past the ends of an X face (walks_past): all of it at the feet's height is low, and
// nothing hides the rest of it.
bool walks_past_end(const ConstraintVariants& owner, const Face& face, std::int64_t tick) {
    const auto& path = owner.inputs().reference;
    const auto t = static_cast<std::size_t>(tick);
    if (!path || t + 1 >= path->size() || t >= owner.inputs().envelopes.states.size()) return false;
    const double feet = owner.inputs().envelopes.states[t].y[0];
    double top = -kInf;
    for (std::size_t k = 0; k < face.cover.size(); ++k)
        if (at_height(face, k, feet, feet)) top = std::max(top, face.closed.at(k)[2] ? kInf : side_extent(face, k)[1]);
    return walks_past(owner.geometry(), owner.profile(), tick, feet, top, (*path)[t], (*path)[t + 1]);
}

// The states at which tick `tick`'s move at `phase` is held to a side of `face` bounded on `axis`: phase_states, or for
// a floor edge, which nobody runs into, where the tick starts in front of it and where it ends past its end. That is
// a Z face's corner whichever way the edge faces (user, 2026-12-27). So is an X face's that the tick walks past.
std::vector<std::int64_t> held_states(const ConstraintVariants& owner, const Face& face, std::int64_t tick,
                                      MovementPhase phase, Axis axis) {
    if (face.floor_edge) return {static_cast<int>(axis) == face.axis ? tick : tick + 1};
    if (face.axis == 0 && axis == Axis::z && walks_past_end(owner, face, tick)) return {tick + 1};
    return phase_states(tick, phase, axis);
}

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

// A contact that ends a stretch: a landing or a step onto a top.
bool ends_stretch(const ContactEvent& e) {
    return e.axis == Axis::y && e.direction == -1 && (e.role == ContactRole::landing || e.role == ContactRole::step);
}

// A state at which the program stands on a face, the rectangle of it the program's rows hold the player in, and the
// feet height there.
struct Standing {
    std::int64_t state = 0;
    std::string face;
    Region rectangle{};
    double feet{};
};

// Every state by `through` at which the program stands on a face, in state order (a contact's first when two share a
// state), each on the rectangle generation chose for it (its program's rows; the repair only reads it). A landing or
// step contact holds the state after its input on its rectangle (contact_rectangle). A stepping case
// (heuristics/stepping) whose position after is on its higher top stands on that rectangle. One that ends past the
// higher face's corner has no rectangle of its own, so it stands where it landed: a corner blip's or corner blip-up's
// lower landing rectangle. A corner jump cancel (no landing) or grind (under a ceiling) stands on no face of its own.
std::vector<Standing> standings(const VariantProfile& profile, const SceneGeometry& geometry, std::int64_t through) {
    const std::vector<ConstraintRow>& rows = profile.position_constraints;
    std::vector<Standing> out;
    const auto on = [&](std::int64_t at, const std::string& name, const std::optional<Region>& rectangle, double feet) {
        if (at <= through && rectangle) out.push_back({at, name, *rectangle, feet});
    };
    for (const ContactEvent& e : profile.contact_events)
        if (ends_stretch(e))
            on(e.offset + 1, e.face.value_or(""), contact_rectangle(rows, profile.case_events, e), e.plane.value());
    for (const CaseEvent& c : profile.case_events) {
        const Stepping s = stepping(c);
        if (s.after == After::top && s.face)
            on(s.state, *s.face, named_rectangle(rows, s.state, region_rows(After::top)), geometry.face(*s.face).plane);
        else if (s.after == After::corner && s.landing)
            on(s.landing->input, s.landing->face, named_rectangle(rows, s.landing->input, kLandingRows),
               geometry.face(s.landing->face).plane);
    }
    std::stable_sort(out.begin(), out.end(), [](const Standing& a, const Standing& b) { return a.state < b.state; });
    out.erase(std::unique(out.begin(), out.end(), [](const Standing& a, const Standing& b) { return a.state == b.state; }),
              out.end());
    return out;
}

// A stepping case's position after, at the state after its input (heuristics/stepping): its rectangle on the higher
// top (`case:region`), else the region its rows there bound (past a corner, under an underside), its open sides closed
// by the reach there.
std::optional<Region> position_after(const VariantProfile& profile, const Envelopes& envelopes,
                                     const CaseEvent& event) {
    const Stepping s = stepping(event);
    if (s.after == After::top) return named_rectangle(profile.position_constraints, s.state, region_rows(After::top));
    return rows_region(after_rows(event, profile.position_constraints),
                       envelopes.states.at(static_cast<std::size_t>(s.state)));
}

// What a top or underside hit at movement `hit` leaves toward: the first place after it, by `through`, where the
// program holds the player (user: "'the first landing' we can treat this as the upper face/region"): a landing or step
// contact's rectangle, or a stepping case's position after on its higher top or past its corner (a corner case's upper
// region, not a corner blip's lower landing; a grind or ceiling hit ends under its ceiling and is passed over). A tie
// takes the contact. None: nothing to sort toward.
std::optional<Region> sort_region(const VariantProfile& profile, const Envelopes& envelopes, std::int64_t through,
                                  std::int64_t hit) {
    std::optional<std::pair<std::int64_t, Region>> first;
    const auto at = [&](std::int64_t state, const std::optional<Region>& region) {
        if (region && (!first || state < first->first)) first = {state, *region};
    };
    const auto after_hit = [&](std::int64_t state) { return hit < state && state <= through; };
    for (const ContactEvent& e : profile.contact_events)
        if (ends_stretch(e) && after_hit(e.offset + 1))
            at(e.offset + 1, contact_rectangle(profile.position_constraints, profile.case_events, e));
    for (const CaseEvent& c : profile.case_events) {
        const Stepping s = stepping(c);
        if (s.after != After::underside && after_hit(s.state)) at(s.state, position_after(profile, envelopes, c));
    }
    if (!first) return std::nullopt;
    return first->second;
}

// The region holding `at`, else the nearest (the solver's tolerance can leave a region row's position just outside).
const Region& holding(const std::vector<Region>& regions, const std::array<double, 2>& at) {
    const Region* out = nullptr;
    double nearest = kInf;
    for (const Region& r : regions) {
        const double dx = std::max({r[0] - at[0], 0., at[0] - r[2]}), dz = std::max({r[1] - at[1], 0., at[1] - r[3]});
        if (!out || dx * dx + dz * dz < nearest) {
            nearest = dx * dx + dz * dz;
            out = &r;
        }
    }
    return *out;
}

// A side face's span along its horizontal tangent where feet at height `y` meet it: its cover rectangles at that
// height (none: no span).
std::optional<std::array<double, 2>> span_at(const Face& face, double y) {
    std::optional<std::array<double, 2>> out;
    for (std::size_t k = 0; k < face.cover.size(); ++k) {
        if (!at_height(face, k, y, y)) continue;
        const auto [y0, y1, h0, h1] = side_extent(face, k);
        out = out ? std::array<double, 2>{std::min((*out)[0], h0), std::max((*out)[1], h1)}
                  : std::array<double, 2>{h0, h1};
    }
    return out;
}

// Whether a region [x0, z0, x1, z1] lies wholly past either end of a side face's span along it: an edge on the end
// included.
bool past_end(const Face& face, const Region& r, const std::optional<std::array<double, 2>>& span) {
    const std::size_t along = face.axis == 0 ? 1 : 0;  // the region's bounds along the face
    return span && (r[along + 2] <= (*span)[0] || r[along] >= (*span)[1]);
}

enum class Placement { before, beyond, across };

// A region the player is in with feet at `feet`, against a side face: beyond when wholly behind its plane, on its inner
// side (an edge on the plane included), or past an end of its span at that height; before when wholly in front of the
// plane (an edge on it included) and not past an end; else across. The span needs no closed ends: a block that hides
// the face at that height is solid there, so the player is not where it hides it.
Placement placement(const Face& face, const Region& r, double feet) {
    const std::size_t lo = face.axis == 0 ? 0 : 1;  // the region's bounds on the face's axis
    if (past_end(face, r, span_at(face, feet))) return Placement::beyond;
    if (face.sign < 0 ? r[lo + 2] <= face.plane : r[lo] >= face.plane) return Placement::before;
    if (face.sign < 0 ? r[lo] >= face.plane : r[lo + 2] <= face.plane) return Placement::beyond;
    return Placement::across;
}

// The item's stay-back region, the outward half-plane of its face as a side region [x0, z0, x1, z1] (null unbounded).
// A face across Y (a top or underside) has no stay back.
std::optional<std::array<std::optional<double>, 4>> stay_back(const Face& face) {
    if (face.axis == 1) return std::nullopt;
    std::array<std::optional<double>, 4> half{};
    half[static_cast<std::size_t>(face.axis / 2 + (face.sign < 0 ? 2 : 0))] = face.plane;
    return half;
}

// Whether a move's reach lies wholly behind a side face, beside one of its pieces `at_height`, even partly: the player
// cannot stay in front of it there. Behind the plane but beyond the pieces' ends is not beside the face.
bool behind_face(const Face& face, const std::vector<Piece>& pieces, const std::vector<std::size_t>& at_height,
                 const SpaceBox& reach) {
    const bool x_face = face.axis == 0;
    const auto [lo, hi] = range_of(reach, x_face ? ConstraintMode::x : ConstraintMode::z);
    if (!(face.sign < 0 ? lo > face.plane : hi < face.plane)) return false;
    const auto [from, to] = range_of(reach, x_face ? ConstraintMode::z : ConstraintMode::x);
    const std::size_t along = x_face ? 2 : 0;  // a piece's extent along the face, in its box
    return std::any_of(at_height.begin(), at_height.end(), [&, from = from, to = to](std::size_t k) {
        return pieces[k].box[along] < to && from < pieces[k].box[along + 3];
    });
}

// The side above (direction 1) or below (-1) a feet height: it constrains nothing horizontally.
// A side face's own side: in front of its plane (the side face_sides gives it first).
SideBound own_bound(const Face& face) { return {static_cast<Axis>(face.axis), face.sign, face.plane}; }

// Whether two bounds are one side: the same axis and direction, on one line.
bool one_side(const SideBound& a, const SideBound& b) {
    return a.axis == b.axis && a.direction == b.direction && std::fabs(a.plane - b.plane) <= kEdgeTolerance;
}

// Whether `row` holds `bound`'s side: its axis, its comparison facing the bound's way and its rhs on the bound's plane
// (the plane plus or minus a margin; lines closer than kEdgeTolerance are one).
bool on_bound(const ConstraintRow& row, const SideBound& bound) {
    return row.mode == coordinate_mode(bound.axis) &&
           row.cmp == (bound.direction > 0 ? Comparison::greater_equal : Comparison::less_equal) &&
           std::fabs(row.rhs - bound.plane) <= kEdgeTolerance;
}

// The latest state where the path's rows named after face `corner` hold `bound`'s side: the program's kept rows, this
// solve's repair rows, then the node's.
std::optional<std::int64_t> last_held(const ConstraintVariants& owner, const std::string& corner,
                                      const SideBound& bound) {
    const std::string name = "avoidance:" + corner;
    std::optional<std::int64_t> out;
    for (const std::vector<ConstraintRow>* rows :
         {&owner.profile().position_constraints, &owner.inputs().route.constraints, &owner.inputs().fixed})
        for (const ConstraintRow& row : *rows)
            if (row.name == name && row.t1 && on_bound(row, bound) && (!out || *row.t1 > *out)) out = row.t1;
    return out;
}

// A re-hit of a kept corner on the hit face: the path holds a corner of this face that rounded the edge where face
// `onto` turns off it, last holding that side at state `held`, and the hit is before that edge (`position`, where
// the clipped move stopped, not past `onto`'s plane), by a move along the face's axis reading that side's axis at
// `reads`, after `held`. The crossing slipped past the corner. A hit beyond the edge is a fresh hit, and so is one at a
// height where the face has no opening on that edge (feet now below the low wall under a gap): holding the side there
// would only meet the face again.
struct Rehit {
    std::string onto;
    SideBound bound;
    std::int64_t held, reads;
};
std::optional<Rehit> rehit_of(const ConstraintVariants& owner, const Face& face, std::int64_t hit,
                              const std::array<double, 3>& position) {
    const MovementPhase along = face.axis == 0 ? MovementPhase::x : MovementPhase::z;
    const std::vector<FaceSide> open = openings(face, position[1], position[1]);
    std::optional<Rehit> out;
    for (const TurnedSide& t : owner.inputs().turned) {
        if (t.corner != face.name) continue;
        const SideBound bound = own_bound(owner.geometry().face(t.face));
        if (std::none_of(open.begin(), open.end(), [&](const FaceSide& s) {
                return std::any_of(s.bounds.begin(), s.bounds.end(), [&](const SideBound& b) { return one_side(b, bound); });
            }))
            continue;
        const double u = position[bound.axis == Axis::x ? 0 : 2];
        if (static_cast<double>(bound.direction) * (u - bound.plane) > kEdgeTolerance) continue;  // beyond the edge
        const std::optional<std::int64_t> held = last_held(owner, face.name, bound);
        const std::vector<std::int64_t> states = held_states(owner, face, hit, along, bound.axis);
        const std::int64_t reads = *std::min_element(states.begin(), states.end());
        if (held && *held < reads && (!out || *held > out->held)) out = Rehit{t.face, bound, *held, reads};
    }
    return out;
}

// A hit on a face earlier corners on the path turned onto: the latest state the path holds this face's side after one
// of them (`held`, by that corner's face `by`), and every such corner's own side, to go back round.
struct TurnedOnto {
    std::optional<std::int64_t> held;
    std::string by;
    std::vector<SideBound> back;
};
TurnedOnto turned_onto(const ConstraintVariants& owner, const Face& face) {
    TurnedOnto out;
    for (const TurnedSide& t : owner.inputs().turned) {
        if (t.face != face.name) continue;
        const std::optional<std::int64_t> held = last_held(owner, t.corner, own_bound(face));
        if (!held) continue;
        out.back.push_back(own_bound(owner.geometry().face(t.corner)));
        if (!out.held || *held > *out.held) {
            out.held = held;
            out.by = t.corner;
        }
    }
    return out;
}

// The faces a corner of `face` through `opening`, on its move at phase index `at`, turns onto: at each edge it rounds
// (an end, or both walls of a gap), the touching face facing into the opening on that edge's plane, at the player's
// height in that move. None at an edge where nothing faces that way (another solid hides the face there).
std::vector<TurnedSide> turned_faces(const Face& face, const EncounterSide& opening, std::int64_t at,
                                     const Envelopes& envelopes) {
    const PhaseBoxes& boxes = envelopes.phases.at(at / 3);
    const MovementPhase move = kPhases[at % 3];
    const SpaceBox& box = move == MovementPhase::x ? boxes.x : boxes.z;
    const auto [y_lo, y_hi] = range_of(box, ConstraintMode::y);
    std::vector<TurnedSide> out;
    for (const SideBound& edge : opening.bounds)
        for (const Face* f : face.touching)
            if (one_side(own_bound(*f), edge) && !active(*f, pieces_of(*f), move, y_lo, y_hi).empty()) {
                out.push_back({face.name, f->name});
                break;
            }
    return out;
}

// Which way an opening of a side face goes past it: -1 past its low end, 1 past its high end, 0 through a gap.
std::int64_t end_direction(const FaceSide& opening) {
    return opening.bounds.size() == 1 ? opening.bounds[0].direction : 0;
}

// Numbers a side face's gaps from tick to tick, each tick's gaps at its own height: a gap keeps its number while it and
// one gap of the tick before overlap along the face and neither overlaps another; a new gap, a merge or a split gets
// new ones.
class GapNumbers {
public:
    // Each opening's number, in order: a gap's, 0 for an end.
    std::vector<std::int64_t> next(const std::vector<FaceSide>& openings) {
        std::vector<Gap> now;
        for (const FaceSide& s : openings)
            if (end_direction(s) == 0) {
                const auto [lo, hi] = std::minmax(s.bounds[0].plane, s.bounds[1].plane);
                now.push_back({lo, hi, 0});
            }
        const auto only = [](const Gap& gap, std::vector<Gap>& among) -> Gap* {  // the one gap overlapping it
            Gap* found = nullptr;
            for (Gap& other : among)
                if (gap.lo < other.hi && other.lo < gap.hi) {
                    if (found) return nullptr;
                    found = &other;
                }
            return found;
        };
        for (Gap& gap : now) {
            const Gap* was = only(gap, before_);
            gap.number = was && only(*was, now) ? was->number : count_++;
        }
        before_ = std::move(now);
        std::vector<std::int64_t> out;
        std::size_t gap = 0;
        for (const FaceSide& s : openings) out.push_back(end_direction(s) == 0 ? before_[gap++].number : 0);
        return out;
    }

private:
    struct Gap {
        double lo, hi;
        std::int64_t number;
    };
    std::vector<Gap> before_;
    std::int64_t count_ = 0;
};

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

// The finite contact region precedes that input's horizontal movement: entry/exit geometry, never a new position
// pin at tick+1 (post-contact travel envelopes can extend beyond the support's footprint).
SpaceBox support_region(const VariantProfile& profile, const Envelopes& envelopes, std::int64_t tick) {
    for (const ContactEvent& e : profile.contact_events) {
        if (e.axis != Axis::y || e.direction != -1 || e.offset + 1 != tick) continue;
        const std::optional<Region> r = contact_rectangle(profile.position_constraints, profile.case_events, e);
        if (!r) continue;
        const double top = e.plane.value();  // the landing's support height
        return SpaceBox{{(*r)[0], (*r)[2]}, {top, top}, {(*r)[1], (*r)[3]}};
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

std::vector<std::pair<std::int64_t, std::int64_t>> landing_segments(const VariantProfile& profile, std::int64_t through,
                                                                     const std::string& start_face) {
    // A query ending at an airborne head hit does not create a landing boundary.
    std::set<std::int64_t> cuts{0, through};
    // Every way onto a face, by the state after it. A step on the ground cuts like a landing; the other cases that end
    // grounded are cut below. A case that ends above a face, with nothing under the feet, stands on none.
    struct Arrival {
        std::int64_t state;
        std::string face;
        bool lands;
    };
    std::vector<Arrival> arrivals;
    for (const ContactEvent& e : profile.contact_events)
        if (ends_stretch(e)) arrivals.push_back({e.offset + 1, e.face.value_or(""), true});
    for (const CaseEvent& c : profile.case_events) {
        const Stepping s = stepping(c);
        const bool over = c.movement_case == MovementCase::step_over;
        const bool above = over || c.movement_case == MovementCase::blip_up || c.movement_case == MovementCase::corner_blip ||
                           c.movement_case == MovementCase::corner_blip_up;
        if (above) arrivals.push_back({s.state, "", over});
        else if (s.after == After::top && s.face)
            arrivals.push_back({s.state, *s.face, c.movement_case == MovementCase::normal_step});
    }
    std::stable_sort(arrivals.begin(), arrivals.end(), [](const Arrival& a, const Arrival& b) { return a.state < b.state; });
    std::string stood = start_face;  // the face the player stands on
    for (const Arrival& a : arrivals) {
        // A run tick, over a notch too, arrives on the face the player already stands on: it belongs to the jump it runs
        // up to.
        const auto from = static_cast<std::size_t>(a.state - 1);
        const bool run = from < profile.grounded.size() && profile.grounded[from] && !a.face.empty() && a.face == stood;
        stood = a.face;
        if (a.lands && !run && 0 < a.state && a.state < through) cuts.insert(a.state);
    }
    const auto end = std::min<std::int64_t>(through, static_cast<std::int64_t>(profile.grounded.size()));
    for (std::int64_t t = 1; t < end; ++t)
        if (profile.grounded[t] && !profile.grounded[t - 1]) cuts.insert(t);
    std::vector<std::int64_t> sorted(cuts.begin(), cuts.end());
    std::vector<std::pair<std::int64_t, std::int64_t>> out;
    for (std::size_t i = 0; i + 1 < sorted.size(); ++i) out.emplace_back(sorted[i], sorted[i + 1]);
    return out;
}

bool low_corner(const VariantProfile& profile, std::int64_t tick, double feet, double top) {
    const auto input = static_cast<std::size_t>(tick);
    // On the ground it left again, by no case.
    return feet < top && top <= feet + kStepHeight && input < profile.grounded.size() && profile.grounded[input] &&
           std::none_of(profile.case_events.begin(), profile.case_events.end(), [&](const CaseEvent& c) { return c.input == tick; }) &&
           std::any_of(profile.contact_events.begin(), profile.contact_events.end(), [&](const ContactEvent& e) {
               return e.offset == tick && e.axis == Axis::y && e.direction == -1 && e.role == ContactRole::landing && e.plane == feet;
           });
}

const NumBox* no_room_to_step_up(const SceneGeometry& geometry, double feet, double top, const std::array<double, 2>& from,
                                 const std::array<double, 2>& to) {
    // The game rises from everywhere the tick passes over at once. An underside over the block itself counts, which the face
    // table leaves out: it is inside the block's own box.
    const auto over = [&](const NumBox& b, std::size_t axis, std::size_t at) {
        return b[axis] < std::max(from[at], to[at]) && std::min(from[at], to[at]) < b[axis + 3];
    };
    const auto low = std::find_if(geometry.boxes().begin(), geometry.boxes().end(), [&](const NumBox& b) {
        return feet <= b[1] && b[1] < top && over(b, 0, 0) && over(b, 2, 1);
    });
    return low == geometry.boxes().end() ? nullptr : &*low;
}

bool walks_past(const SceneGeometry& geometry, const VariantProfile& profile, std::int64_t tick, double feet, double top,
                const std::array<double, 2>& from, const std::array<double, 2>& to) {
    return low_corner(profile, tick, feet, top) && !no_room_to_step_up(geometry, feet, top, from, to);
}

VariantProfile variant_profile(const Profile& profile) {
    return {profile.grounded, profile.contact_events, profile.case_events, profile.position_constraints};
}

SwitchWindow switch_window(const Face& face, const VariantProfile& profile, const SceneGeometry& geometry,
                           const Envelopes& envelopes, const std::vector<std::array<double, 2>>& positions,
                           std::int64_t through, std::int64_t hit, const std::string& start_face) {
    const std::vector<std::pair<std::int64_t, std::int64_t>> stretches = landing_segments(profile, through, start_face);
    std::size_t k = 0;  // the hit's stretch
    while (k + 1 < stretches.size() && stretches[k].second <= hit) ++k;
    const std::int64_t begin = stretches.at(k).first, end = stretches.at(k).second;
    if (face.axis == 1) return {begin, end - 1, hit, false, false, {}};  // a top or underside: the hit's stretch
    if (face.floor_edge) {  // the ticks on the ground of its top around the hit's, from the hit both ways
        const auto grounded = [&](std::int64_t tick) {
            const Interval& y = envelopes.phases.at(static_cast<std::size_t>(tick)).x.y;
            return at_height(face, 0, y[0], y[1]);
        };
        std::int64_t lo = hit, hi = hit;
        while (lo > 0 && grounded(lo - 1)) --lo;
        while (hi + 1 < through && grounded(hi + 1)) ++hi;
        return {lo, hi, hit, false, false, start_face};
    }
    const auto stretch_end = [&](std::int64_t b) -> std::optional<std::int64_t> {  // of the stretch starting at b
        for (const auto& [sb, se] : stretches)
            if (sb == b) return se;
        return std::nullopt;
    };
    const std::vector<Standing> standing = standings(profile, geometry, through);
    const auto standing_at = [&](std::int64_t state) {
        return std::find_if(standing.begin(), standing.end(), [&](const Standing& s) { return s.state == state; });
    };
    // The stepping case ending the hit's stretch, else a ground case ending the next one (the hit is in its jump
    // before): a normal step, or at a program's end any ground case.
    const CaseEvent* step = nullptr;
    std::size_t own = k;  // the case's stretch
    for (const CaseEvent& e : profile.case_events)
        if (e.movement_case != MovementCase::ceiling_hit && e.input + 1 == end) step = &e;
    for (const CaseEvent& e : profile.case_events)
        if (!step && e.movement_case != MovementCase::ceiling_hit && !stepping(e).landing && k + 1 < stretches.size() &&
            e.input + 1 == stretches[k + 1].second) {
            step = &e;
            own = k + 1;
        }
    const std::int64_t jump_end = step ? step->input + 1 : end;  // where the hit's jump ends
    SwitchWindow w{begin, end - 1, hit, false, false, start_face};
    if (step) {
        w.after = *stepping(*step).face;
    } else {
        for (const Standing& s : standing)
            if (s.state <= jump_end) w.after = s.face;
    }
    if (!step) {
        // A landing: its rectangle beyond the face, the hit's stretch from the hit both ways; before it, the next
        // stretch, from the first move reading the state after the landing, forward only (empty past the horizon);
        // across the plane, the hit's stretch and the next one from the hit both ways. With nothing standing at the
        // end, the hit's stretch.
        const auto at_end = standing_at(end);
        if (at_end == standing.end()) return w;
        const Placement p = placement(face, at_end->rectangle, at_end->feet);
        const std::optional<std::int64_t> next = stretch_end(end);
        w.past_end = p != Placement::beyond && !next;
        if (p == Placement::before) {
            w.start = face.axis == 2 ? end - 1 : end;  // x(L + 1) for a z-facing face; x and z at L + 1 for an x-facing
            w.forward = true;
            w.lo = w.start;
            w.hi = next ? *next - 1 : w.start - 1;
        } else if (p == Placement::across && next) {
            w.hi = *next - 1;
        }
        return w;
    }
    // A stepping case with input L ends the case's stretch [c, L + 1). Its two regions: where it starts (a flight
    // case's lower face at L; a ground case's launch face, the last face stood on by L, else the start face) and its
    // position after at L + 1 (the higher top; the corner its rows bound, a side no row bounds closed by
    // the reach at L + 1). Both beyond the face: this jump (the jump before and the stepping move: a flight case's own
    // stretch, a ground case's stretch with the one before it), from the hit both ways. Both before it: the next jump
    // (the stepping move and the jump after it: from L for a flight case, from c for a ground case, to the end of the
    // stretch after L + 1), forward only. Else both jumps, from the hit both ways.
    const Stepping s = stepping(*step);
    const std::int64_t L = step->input, c = stretches[own].first;
    const bool ground = !s.landing;
    // The program's own rectangles (generation chose them); before any standing, the start face's rectangle holding
    // the position (the start is no choice).
    const std::vector<ConstraintRow>& rows = profile.position_constraints;
    Placement a{};
    if (ground) {
        const Standing* launch = nullptr;
        for (const Standing& st : standing)
            if (st.state <= L) launch = &st;
        if (launch) {
            a = placement(face, launch->rectangle, launch->feet);
        } else {
            const Face& start = geometry.face(start_face);
            a = placement(face, holding(start.regions, positions.at(static_cast<std::size_t>(L))), start.plane);
        }
    } else {
        a = placement(face, named_rectangle(rows, L, kLandingRows).value(), geometry.face(s.landing->face).plane);
    }
    const Placement b = placement(face, position_after(profile, envelopes, *step).value(),
                                  s.after == After::top ? geometry.face(*s.face).plane
                                                        : envelopes.states.at(static_cast<std::size_t>(s.state)).y[0]);
    const std::int64_t this_lo = ground && own > 0 ? stretches[own - 1].first : c;
    const std::optional<std::int64_t> jump_after = stretch_end(L + 1);
    const std::int64_t next_lo = ground ? c : L, next_hi = jump_after ? *jump_after - 1 : L;
    const bool past = !jump_after;  // the next jump is past the program's end
    if (a == Placement::beyond && b == Placement::beyond) return {this_lo, L, hit, false, false, w.after};
    if (a == Placement::before && b == Placement::before) return {next_lo, next_hi, next_lo, true, past, w.after};
    return {this_lo, next_hi, hit, false, past, w.after};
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
    // The switch window, where corners may sit (switch_window). Without a reference path (some tests' generators) it
    // reads none: only a stretch that ends on nothing needs none.
    const std::int64_t begin = *item.begin, end = *item.end, hit = *item.hit_tick;
    const std::vector<std::array<double, 2>> no_path;
    const SwitchWindow window =
        switch_window(face, profile, owner.geometry(), envelopes, owner.inputs().reference.value_or(no_path),
                      owner.through(), hit, owner.inputs().start_face);
    const std::int64_t lo = window.lo, hi = window.hi, start = window.start;
    const bool forward = window.forward;
    const int along = face.axis == 0 ? 1 : 2;  // the move crossing a side face, as a phase index
    // Every scanned move, in order, for stay back's run: at the face's height, able to reach it, and wholly behind it
    // (behind_face).
    struct Scanned {
        std::int64_t at;
        bool at_height, reachable, past;
    };
    std::vector<Scanned> scanned;
    std::set<std::int64_t> required_x, required_z;
    for (std::int64_t tick = std::min(begin, lo); tick <= std::max(end - 1, hi); ++tick) {
        const bool extra = tick < begin || tick >= end;  // a window move outside the stretch: along the face's axis only
        for (int p = 0; p < 3; ++p) {
            const MovementPhase phase = kPhases[p];
            if (face.axis == 1 && p != 0) continue;  // only a Y move crosses a top or underside
            if (face.floor_edge && p == 0) continue;  // a jump's rise leaves the top before it moves over the edge
            if (extra && (p != along || tick < lo || tick > hi)) continue;
            owner.check();
            owner.metric("phaseChecks");
            const std::int64_t at_phase = 3 * tick + p;
            const PhaseBoxes& boxes = envelopes.phases.at(tick);
            const SpaceBox& moved = phase == MovementPhase::y ? boxes.y : phase == MovementPhase::x ? boxes.x : boxes.z;
            // A floor edge is met where the tick starts, as floor is needed there (missing_floor), not where it moves to.
            const SpaceBox bounds = face.floor_edge ? SpaceBox{boxes.y.x, moved.y, boxes.y.z} : moved;
            const auto [y_lo, y_hi] = range_of(bounds, ConstraintMode::y);
            const auto at_height = active(face, pieces, phase, y_lo, y_hi);
            if (at_height.empty()) scanned.push_back({at_phase, false, false, false});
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
                queries.push_back(region_query(tick, face.floor_edge ? MovementPhase::y : phase, reach.box));
                reachable.push_back(std::move(reach));
            }
            const std::vector<ReachVerdict> checks = interaction_reachability_many(envelopes, queries);
            for (std::size_t n = reachable.size(); n-- > 0;)
                if (checks[n].ruled_out) reachable.erase(reachable.begin() + static_cast<std::ptrdiff_t>(n));
            scanned.push_back({at_phase, true, !reachable.empty(),
                               reachable.empty() && behind_face(face, pieces, at_height, bounds)});
            if (reachable.empty() && extra) continue;
            if (reachable.empty()) {
                std::vector<std::int64_t> certain;
                for (auto i : sides_of(cover_of(at_height)))
                    if (satisfied(sides[i].bounds, bounds)) certain.push_back(i);
                covered.emplace_back(at_phase, certain);
                owner.metric("excludedPhases");
                continue;
            }
            // Beside a floor edge's end counts where the tick starts too; only a corner's row there is one tick on.
            const std::vector<std::int64_t> start{tick};
            const auto states_x = face.floor_edge ? start : held_states(owner, face, tick, phase, Axis::x),
                       states_z = face.floor_edge ? start : held_states(owner, face, tick, phase, Axis::z);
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
    // Stay back's run (a side face): the unbroken scanned moves at the face's height holding the hit's move, from the
    // first that can reach the face. Only it carries stay back's rows and drop: between runs the player is above or below
    // the face, where crossing its plane is going over or under, and within the run any way past is a corner. The drop
    // (`past_at`) is the run's first move wholly behind the face (behind_face).
    std::optional<std::array<std::int64_t, 2>> run;
    std::optional<std::int64_t> past_at;
    const auto hit_move = std::find_if(scanned.begin(), scanned.end(),
                                       [&](const Scanned& m) { return m.at == 3 * hit + along; });
    if (face.axis != 1 && hit_move != scanned.end() && hit_move->at_height) {
        auto first = hit_move, last = std::next(hit_move);
        while (first != scanned.begin() && std::prev(first)->at_height) --first;
        while (last != scanned.end() && last->at_height) ++last;
        const auto from = std::find_if(first, last, [](const Scanned& m) { return m.reachable; });
        if (from != last) {
            run = std::array<std::int64_t, 2>{from->at, std::prev(last)->at};
            const auto past = std::find_if(from, last, [](const Scanned& m) { return m.past; });
            if (past != last) past_at = past->at;
        }
    }
    // The moves a corner may sit on: each window move along the face's axis that can cross its plane, with the face's
    // openings at that move's height. They are the openings of the whole face, not of the part the move can reach, so
    // overshooting an end counts as past it. A move is offered them also when the player was already beside the face's end
    // on the move before: being beside it there does not keep the player beside it here.
    std::vector<CornerMove> corner_moves;
    if (face.axis != 1) {
        const auto along_move = [&](std::int64_t tick) -> const SpaceBox& {
            return along == 1 ? envelopes.phases.at(tick).x : envelopes.phases.at(tick).z;
        };
        const auto openings_at = [&](std::int64_t tick) {
            const auto [y_lo, y_hi] = range_of(along_move(tick), ConstraintMode::y);
            return openings(face, y_lo, y_hi);
        };
        GapNumbers numbers;
        for (std::int64_t tick = lo; tick <= hi; ++tick) {
            owner.check();
            if (face.floor_edge) {  // feet off the top don't meet it
                const auto [y_lo, y_hi] = range_of(along_move(tick), ConstraintMode::y);
                if (active(face, pieces, kPhases[along], y_lo, y_hi).empty()) continue;
            }
            const std::vector<FaceSide> now = openings_at(tick);
            const std::vector<std::int64_t> ordinals = numbers.next(now);
            const auto [a_lo, a_hi] = range_of(along_move(tick), face.axis == 0 ? ConstraintMode::x : ConstraintMode::z);
            if (a_lo <= face.plane && face.plane <= a_hi) {
                CornerMove move{3 * tick + along, {}};
                for (std::size_t n = 0; n < now.size(); ++n)
                    move.openings.push_back({index(encounter_side(now[n])), end_direction(now[n]), ordinals[n]});
                corner_moves.push_back(std::move(move));
            }
        }
    }
    std::vector<std::tuple<std::int64_t, MovementPhase>> possible;
    for (const EncounterPhase& p : phases)
        if (!p.extra) possible.emplace_back(p.at / 3, kPhases[p.at % 3]);
    VariantItem result = item;
    if (face.axis != 1) result.corner_moves = std::move(corner_moves);
    // A top or underside's ways off it, as the walk-off leaves its launch face.
    if (face.axis == 1) {
        std::vector<std::int64_t> leave;
        for (const FaceSide& way : face.ways) leave.push_back(index(encounter_side(way)));
        result.leave_sides = std::move(leave);
    }
    result.sides = sides;
    result.phases = phases;
    result.vertical_clear = vertical_clear;
    result.covered_phases = covered;
    result.excluded_faces = excluded_faces;
    result.entry_faces = entry;
    result.exit_faces = exit;
    result.required = RequiredStates{{required_x.begin(), required_x.end()}, {required_z.begin(), required_z.end()}};
    result.possible_phases = possible;
    result.window = std::array<std::int64_t, 2>{lo, hi};
    result.start = start;
    result.forward = forward;
    result.stay_back = stay_back(face);
    result.run = run;
    result.past_at = past_at;
    auto& state = owner.mutable_state();
    const std::array<std::int64_t, 2> segment{begin, end};
    state.encounter_log.push_back({*item.faces, *item.owner, hit, {lo, hi}, start, forward, segment, sides,
                                   possible, covered, excluded_faces, vertical_clear});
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
        if (!first) timeline.emplace_back(a, f);  // a corner may sit on a move outside the item's phases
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

// The item's options, next one last (encounter_option pops from the back). H is the face's own side (the side within
// its outward half-plane) and A the axis it faces along: only a move along A crosses the face.
// - Stay back (side faces): H's existing rows (both ends of each move) on every move of the hit's run
//   (prepare_encounter: the unbroken moves of the hit's stretch and the switch window at the face's height around the
//   hit) where the player can reach the face at that move's height; a move whose side the rows so far already prove
//   needs none. Moves outside the run need none: around it the player is wholly above or below the face, and going
//   over or under is staying back. None when the player must be behind the face, beside it, on one of the run's moves
//   (`past_at`, or H unreachable or not offered).
// - Go past one corner at tick k: where tick k's A move starts, the player both in front of the face (H) and in one of
//   its openings at that move's height (an edge side E: past an end or in a gap), overshooting an end allowed. The two
//   sides' bounds on that one position, nothing before or after. E's alone when tick k-1's A move was above or below
//   the face, where nothing kept the player in front.
// - A top or underside (no H): beside it, one option per side, at its first Y move that crosses it and that the
//   envelope does not already settle.
// Corners are climbed families on the item's switch window (prepare_encounter). A corner family is one opening of the
// face: past its low end, past its high end, or one gap, wherever the hit is; at each tick it sits in that opening at
// that tick's height, built where its own rows are reachable. It starts at the window's start; with no corner there,
// at its first later one, climbing forward only; with none later, at its latest earlier one, climbing back.
// The path's kept corners (`turned`, with their rows in the program's kept rows, the solve's repair rows or the node's):
// - A re-hit: the hit face is a kept corner's own face, hit before an edge the corner rounded by a move that reads
//   the turned-onto side's axis after the corner's last row on it (the crossing slipped later), at a height where the
//   face still has an opening on that edge. The one option holds that side on every state from that row to the one the
//   hit's move reads; no stay back, no corners.
// - A hit on a face a kept corner turned onto: every option also holds H from the state after that corner's last row
//   on H up to its own first H row, at both ends of each A move made at the face's height; no corner family goes back
//   round that corner (an opening on the corner face's own side).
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
    std::vector<DroppedOption> dropped;  // logged once the build is whole: an interrupted one runs again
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
    const Face& hit_face = owner.geometry().face(face);
    // A side's bounds on the one position where tick k's move along `axis` starts.
    auto corner_rows = [&](std::int64_t side, std::int64_t tick, MovementPhase move) {
        std::vector<ConstraintRow> rows;
        for (const SideBound& bound : side_at(item, side).bounds) {
            const auto states = held_states(owner, hit_face, tick, move, bound.axis);
            rows.push_back(owner.face_row(bound, *std::min_element(states.begin(), states.end()), face));
        }
        return canonical_rows(rows);
    };
    const std::optional<Rehit> rehit =
        item.stay_back ? rehit_of(owner, hit_face, *item.hit_tick, *item.hit_position) : std::nullopt;
    if (!item.stay_back) {
        // A top or underside: beside it at the Y move the hit was found on (user, 2026-12-23: the take-off check's
        // tick, whether or not the scan sees the face there; else, when the envelope proves that move settled, the
        // first one it does not settle), leaving by its ways off toward the first place after the hit the program holds
        // the player (sort_region), as the walk-off does; a way whose rows are unreachable is blocked.
        const std::int64_t hit = *item.hit_tick;
        std::optional<std::int64_t> target;
        const auto own = std::find_if(phases.begin(), phases.end(),
                                      [&](const EncounterPhase& p) { return p.at == 3 * hit; });
        if (own == phases.end() || !proved({}, static_cast<std::size_t>(own - phases.begin()))) target = 3 * hit;
        for (std::size_t i = 0; i < n && !target; ++i) {
            owner.check();
            if (!proved({}, i)) target = phases[i].at;
        }
        if (!target) {
            add({}, {}, 0., 0, 0);
        } else {
            const std::int64_t a = *target;
            const std::optional<Region> landing = sort_region(owner.profile(), envelopes, owner.through(), hit);
            const std::vector<std::int64_t>& leave = *item.leave_sides;
            std::vector<FaceSide> ways;
            for (std::int64_t side : leave) ways.push_back({side_at(item, side).bounds, region(side_at(item, side))});
            const SpaceBox& state = envelopes.states.at(a / 3);
            const std::array<double, 2> midpoint{(0. + state.x[0] + state.x[1]) / 2, (0. + state.z[0] + state.z[1]) / 2};
            for (std::size_t i : open_ways(leave_sets(hit_face, ways, landing, midpoint), [&](std::size_t way) {
                     return reachable(corner_rows(leave.at(way), a / 3, MovementPhase::y));
                 })) {
                const std::vector<ConstraintRow> rows = corner_rows(leave.at(i), a / 3, MovementPhase::y);
                add(rows, {{a, a, leave.at(i)}}, violation(owner, rows, envelopes), 1, a);
            }
        }
    } else if (rehit) {
        // A re-hit of a kept corner: its turned-onto side held on through the state the hit's move reads, the one
        // option (no stay back, no corners). Its span is the item's side on that bound, over the moves along the face's
        // axis whose starts read those states.
        std::vector<ConstraintRow> rows;
        for (std::int64_t s = rehit->held + 1; s <= rehit->reads; ++s)
            rows.push_back(owner.face_row(rehit->bound, s, face));
        const MovementPhase along = hit_face.axis == 0 ? MovementPhase::x : MovementPhase::z;
        const std::int64_t offset = rehit->reads - *item.hit_tick;
        const std::int64_t p = hit_face.axis == 0 ? 1 : 2;
        Spans spans;
        for (std::size_t s = 0; s < item.sides->size(); ++s) {
            const std::vector<SideBound>& bounds = side_at(item, static_cast<std::int64_t>(s)).bounds;
            if (bounds.size() == 1 && bounds[0].axis == rehit->bound.axis &&
                bounds[0].direction == rehit->bound.direction &&
                std::fabs(bounds[0].plane - rehit->bound.plane) <= kEdgeTolerance)
                spans = {{3 * (rehit->held + 1 - offset) + p, 3 * (rehit->reads - offset) + p, static_cast<std::int64_t>(s)}};
        }
        add(rows, spans, violation(owner, rows, envelopes), 1, std::numeric_limits<std::int64_t>::max());
        if (debug)
            debug_fields.emplace_back("rehit", object({{"onto", text(rehit->onto)}, {"held", integer_value(rehit->held)}}));
    } else {
        const Region half = region(*item.stay_back);
        const bool x_face = (*item.stay_back)[0] || (*item.stay_back)[2];
        const MovementPhase axis = x_face ? MovementPhase::x : MovementPhase::z;
        // A hit on a face an earlier corner on the path turned onto: an option also holds this face's side from the
        // state after that corner's last row on it up to the option's own first row on it (`own`, its rows on this
        // face's side), at both ends of each move along its axis made at the face's height.
        const TurnedOnto onto = turned_onto(owner, hit_face);
        const std::vector<Piece> pieces = pieces_of(hit_face);
        const auto beside = [&](std::int64_t tick) {
            const SpaceBox& box = axis == MovementPhase::x ? envelopes.phases.at(tick).x : envelopes.phases.at(tick).z;
            const auto [y_lo, y_hi] = range_of(box, ConstraintMode::y);
            return !active(hit_face, pieces, axis, y_lo, y_hi).empty();
        };
        auto extension = [&](const std::vector<ConstraintRow>& own) {
            std::vector<ConstraintRow> out;
            if (!onto.held || own.empty()) return out;
            std::int64_t first = *own.front().t1;
            for (const ConstraintRow& r : own) first = std::min(first, *r.t1);
            for (std::int64_t s = *onto.held + 1; s < first; ++s)  // the move ending at state s, or the one starting there
                if ((!hit_face.floor_edge && beside(s - 1)) || beside(s)) out.push_back(owner.face_row(own_bound(hit_face), s, face));
            return out;
        };
        if (debug && onto.held)
            debug_fields.emplace_back("turnedOnto", object({{"corner", text(onto.by)}, {"held", integer_value(*onto.held)}}));
        auto own = [&](const EncounterPhase& phase) -> std::optional<std::string> {
            for (const auto& [side, _] : phase.options.items)
                if (region_within(half, region(side_at(item, std::stoll(side))))) return side;
            return std::nullopt;
        };
        // Stay back.
        std::vector<ConstraintRow> rows;
        Spans spans;
        std::optional<std::pair<std::int64_t, std::string>> open;  // the current H span's first phase and side
        std::int64_t open_to = 0;
        double paid = 0.;
        bool reached_end = true;
        const auto stopped = [&](std::int64_t at, const char* why) {  // where and why stay back was not built
            reached_end = false;
            if (debug)
                debug_fields.emplace_back("stayBackStop",
                                          object({{"phase", integer_value(at)}, {"reason", text(why)}}));
        };
        auto spans_now = [&] {
            Spans out = spans;
            if (open) out.push_back({open->first, open_to, std::stoll(open->second)});
            return out;
        };
        if (item.past_at) stopped(*item.past_at, "past");
        for (std::size_t i = 0; i < n && reached_end; ++i) {
            if (!item.run || phases[i].at < (*item.run)[0] || phases[i].at > (*item.run)[1]) continue;
            owner.check();
            const std::optional<std::string> h = own(phases[i]);
            bool h_phase = h && rows_entailed(envelopes, rows, *phases[i].options.find(*h));
            if (!h_phase && !proved(rows, i)) {
                if (!h) {
                    stopped(phases[i].at, "no_own_side");
                    break;
                }
                // Each row bounds its own state (interaction_reachability): unreachable, the player must be past.
                std::vector<ConstraintRow> with_h = joined(rows, *phases[i].options.find(*h));
                if (!reachable(with_h)) {
                    stopped(phases[i].at, "past");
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
        if (reached_end) {
            const std::vector<ConstraintRow> more = extension(rows);
            if (!more.empty()) paid += violation(owner, more, envelopes);
            add(joined(rows, more), spans_now(), paid, 1, std::numeric_limits<std::int64_t>::max());
        }
        // Already behind the wall when the stretch begins, and still at the hit: only a start that is open may be there.
        if (owner.inputs().open_start && !hit_face.floor_edge) {
            const SideBound own_side = own_bound(hit_face);
            const auto [lo, hi] = range_of(envelopes.states.at(*item.begin), coordinate_mode(own_side.axis));
            if (own_side.direction > 0 ? lo < own_side.plane : hi > own_side.plane) {
                std::vector<ConstraintRow> behind;
                for (std::int64_t t = *item.begin; t <= *item.hit_tick; ++t)
                    behind.push_back(owner.face_row({own_side.axis, -own_side.direction, own_side.plane}, t, face));
                add(behind, {}, violation(owner, behind, envelopes), 3, -1);  // tried last
            }
        }
        std::optional<std::int64_t> h_side;
        for (std::size_t s = 0; s < item.sides->size(); ++s)
            if (region_within(half, region(side_at(item, static_cast<std::int64_t>(s))))) h_side = static_cast<std::int64_t>(s);
        const std::int64_t start = *item.start;
        const bool forward = *item.forward;
        // Go past one corner. Each candidate: a corner move (prepare_encounter) and one of the face's openings there.
        struct Corner {
            std::int64_t direction, ordinal, at, side;
            std::vector<ConstraintRow> rows, hit_rows;  // its rows, and the hit face's alone
        };
        std::vector<Corner> corners;
        std::vector<Interaction> queries;
        for (const CornerMove& move : *item.corner_moves) {
            if (!h_side) break;
            owner.check();
            const std::int64_t tick = move.at / 3;
            // In front of the face is where the move before ended. Made above or below it, that move could cross the
            // plane, and no earlier corner stands for that: past the end is all this one asks (user, 2026-12-28).
            const bool in_front = tick == 0 || hit_face.floor_edge || beside(tick - 1);
            for (const CornerOpening& o : move.openings) {
                // Not back round a corner that turned onto this face.
                const std::vector<SideBound>& bounds = side_at(item, o.side).bounds;
                if (std::any_of(bounds.begin(), bounds.end(), [&](const SideBound& b) {
                        return std::any_of(onto.back.begin(), onto.back.end(),
                                           [&](const SideBound& g) { return one_side(g, b); });
                    }))
                    continue;
                std::vector<ConstraintRow> hit_rows = corner_rows(*h_side, tick, axis);
                const std::vector<ConstraintRow> held = extension(hit_rows);  // from an earlier corner up to this one
                if (!in_front) hit_rows.clear();
                std::vector<ConstraintRow> corner = joined(joined(hit_rows, corner_rows(o.side, tick, axis)), held);
                queries.push_back({corner, {}, {}});
                corners.push_back({o.direction, o.ordinal, move.at, o.side, std::move(corner), std::move(hit_rows)});
            }
        }
        const std::vector<ReachVerdict> checks =
            queries.empty() ? std::vector<ReachVerdict>{} : interaction_reachability_many(envelopes, queries);
        std::vector<std::pair<std::int64_t, std::int64_t>> families;  // (direction, ordinal), first seen
        Array ruled_out;
        for (std::size_t c = 0; c < corners.size(); ++c) {
            if (checks[c].ruled_out) {
                owner.metric("optionsRuledOut");
                dropped.push_back({*item.faces, {*item.begin, *item.end}, DropReason::ruled_out, corners[c].rows});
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
            std::vector<const Corner*> ticks;  // in tick order
            for (std::size_t c = 0; c < corners.size(); ++c)
                if (!checks[c].ruled_out && corners[c].direction == direction && corners[c].ordinal == ordinal)
                    ticks.push_back(&corners[c]);
            // No corner at the start: the first later one starts, climbing forward; none later either, the latest
            // earlier one, climbing back.
            const auto later = std::find_if(ticks.begin(), ticks.end(), [&](const Corner* c) { return c->at / 3 >= start; });
            const Corner* first = later != ticks.end() ? *later : ticks.back();
            const bool ahead = forward || first->at / 3 > start;
            const WayPastFamily family{WayPastKind::corner, side_at(item, *h_side).key, direction, ordinal};
            for (const Corner* c : ticks) {
                if (ahead && c->at < first->at) continue;
                Spans spans{{c->at, c->at, c->side}};
                if (!c->hit_rows.empty()) spans.insert(spans.begin(), {c->at, c->at, *h_side});
                add(c->rows, std::move(spans), violation(owner, c->rows, envelopes), 2, c->at, family, c == first,
                    ahead, c->hit_rows);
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
                                        : rehit                 ? "extend"
                                        : item.stay_back        ? "stay_back"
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
                      {"options", array(std::move(options))}};
        if (item.run) fields.emplace_back("run", codec::encode(*item.run));
        for (auto& f : debug_fields) fields.push_back(std::move(f));
        owner.inputs().debug("encounter", std::move(fields));
    }
    auto& log = owner.mutable_state().dropped_options;
    log.insert(log.end(), std::make_move_iterator(dropped.begin()), std::make_move_iterator(dropped.end()));
    std::vector<EncounterOption> out;
    for (auto& b : built) out.push_back(std::move(b.option));
    return out;
}

}  // namespace

bool rehits_corner(const ConstraintVariants& owner, const Obstacle& hit) {
    const Face& face = owner.geometry().face(hit.face);
    return face.axis != 1 && rehit_of(owner, face, hit.tick, hit.position).has_value();
}

std::optional<VariantOption> encounter_option(ConstraintVariants& owner, const VariantItem& unprepared,
                                              VariantCursor& cursor, const Envelopes& envelopes) {
    const VariantItem item = prepare_encounter(owner, unprepared, envelopes);
    // Built whole, then published: an interrupted build leaves the cursor unbuilt.
    if (!cursor.pending) cursor.pending = build_options(owner, item, envelopes);
    if (!cursor.completed) cursor.completed.emplace();
    auto& state = owner.mutable_state();
    const auto leaf = [&](const EncounterOption& o, const char* fate) {
        if (!owner.inputs().debug) return;
        Object fields{{"faces", codec::encode(*item.faces)}, {"rows", codec::encode(o.rows)}, {"fate", text(fate)}};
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
            state.dropped_options.push_back(
                {*item.faces, {*item.begin, *item.end}, DropReason::ruled_out, next.rows});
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
            // A corner's spans: its face's own side where it holds it, then the side it turns onto.
            const std::array<std::int64_t, 3>& onto = next.spans.back();
            option.turned =
                turned_faces(owner.geometry().face(item.faces->at(0)), side_at(item, onto[2]), onto[0], envelopes);
            owner.metric("waysPast");
        } else if (!next.spans.empty()) {
            option.passage = describe(item, next.spans);
            owner.metric(item.stay_back ? "stayBack" : "waysPast");  // a top or underside's side is a way past
        }
        leaf(next, "offered");
        return option;
    }
    return std::nullopt;
}

}  // namespace pkc
