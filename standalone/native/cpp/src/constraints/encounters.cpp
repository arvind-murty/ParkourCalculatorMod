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

constexpr const char* kPhases[3] = {"Y", "X", "Z"};
constexpr double kInf = std::numeric_limits<double>::infinity();

double d(const Value& v) {
    double out = 0.;
    if (!numeric(v, out)) fail("expected a number");
    return out;
}

Num any_num(const Value& v) {  // a number of either kind, infinities included
    if (auto* integer = std::get_if<std::int64_t>(&v.data)) return {static_cast<double>(*integer), true};
    return {d(v), false};
}

std::int64_t i64(const Value& v) {
    auto* held = std::get_if<std::int64_t>(&v.data);
    if (!held) fail("expected an integer");
    return *held;
}

Value ints(const std::vector<std::int64_t>& values) {
    Array out;
    for (auto v : values) out.push_back(integer_value(v));
    return array(std::move(out));
}

using Region = std::array<double, 4>;

Region region(const Object& side) {
    const Array& values = items(at(side, "region"));
    Region out;
    for (int i = 0; i < 4; ++i) out[i] = is_null(values[i]) ? (i < 2 ? -kInf : kInf) : d(values[i]);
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

const Object& side_at(const Object& item, std::int64_t i) { return fields(items(at(item, "sides")).at(i)); }

// Sides of different active sets describe one place when their regions nest.
bool same(const Object& item, std::int64_t a, std::int64_t b) {
    if (a == b) return true;
    const Object &first = side_at(item, a), &second = side_at(item, b);
    return as_text(at(first, "axis")) != "Y" && as_text(at(second, "axis")) != "Y" && nested(region(first), region(second));
}

// The axis bounds [lo, hi] of an envelope state or phase box.
std::pair<double, double> range_of(const Object& bounds, const std::string& axis) {
    const Array& r = items(at(bounds, axis));
    return {d(r[0]), d(r[1])};
}

bool satisfied(const Object& side, const Object& bounds) {
    for (const auto& b : items(at(side, "bounds"))) {
        const Object& bound = fields(b);
        const auto [lo, hi] = range_of(bounds, as_text(at(bound, "axis")));
        const double plane = d(at(bound, "plane"));
        if (!(d(at(bound, "direction")) > 0 ? lo >= plane : hi <= plane)) return false;
    }
    return true;
}

bool reaches(const Object& side, const Object& bounds) {
    for (const auto& b : items(at(side, "bounds"))) {
        const Object& bound = fields(b);
        const auto [lo, hi] = range_of(bounds, as_text(at(bound, "axis")));
        const double plane = d(at(bound, "plane"));
        if (!(d(at(bound, "direction")) > 0 ? hi >= plane : lo <= plane)) return false;
    }
    return true;
}

// side_object for a face_sides row [bounds, region].
Object side_object(const Value& side) {
    const Array& row = items(side);
    const Array &bounds = items(row[0]), &region_values = items(row[1]);
    Array key, bound_values;
    std::set<std::string> axes;
    for (const auto& b_value : bounds) {
        const Array& b = items(b_value);
        key.push_back(array({b[0], b[1], b[2]}));
        bound_values.push_back(object({{"axis", b[0]}, {"direction", b[1]}, {"plane", b[2]}}));
        axes.insert(as_text(b[0]));
    }
    Array region_out;
    for (const auto& v : region_values) region_out.push_back(std::isinf(d(v)) ? Value{nullptr} : v);
    const bool single = bounds.size() == 1;
    return {{"key", array(std::move(key))},
            {"bounds", array(bound_values)},
            {"region", array(std::move(region_out))},
            {"axis", text(axes.size() == 1 ? *axes.begin() : "XZ")},
            {"direction", single ? at(fields(bound_values[0]), "direction") : integer_value(0)},
            {"plane", single ? at(fields(bound_values[0]), "plane") : Value{nullptr}}};
}

// One cover rectangle of the hit face in world axes: its player-space height [y0, y1] and its horizontal extent
// [x0, z0, x1, z1] (a side face's is the line along its plane).
struct Piece {
    Value rect;  // the cover rectangle as the face table holds it
    Num y0, y1;
    NumBox box;                         // the piece as a flat player-space box at the face's plane
    std::array<bool, 2> closed{};       // a side face's: whether its lower and upper height edges are closed
};

std::vector<Piece> pieces_of(const Face& face) {
    const Num plane = any_num(face.plane);
    std::vector<Piece> out;
    for (std::size_t k = 0; k < face.cover.size(); ++k) {
        const Value& r_value = face.cover[k];
        const Array& r = items(r_value);
        const Num u0 = any_num(r[0]), v0 = any_num(r[1]), u1 = any_num(r[2]), v1 = any_num(r[3]);
        if (face.axis == 0) out.push_back({r_value, u0, u1, {plane, u0, v0, plane, u1, v1}, face.closed.at(k)});  // Y, Z
        else if (face.axis == 1) out.push_back({r_value, plane, plane, {u0, plane, v0, u1, plane, v1}});  // X, Z
        else out.push_back({r_value, v0, v1, {u0, v0, plane, u1, v1, plane}, face.closed.at(k)});  // tangents X, Y
    }
    return out;
}

// Whether feet in [y_lo, y_hi] are at a side piece's height: a closed edge counts (where another block hides the face,
// feet exactly at the edge are at its height: a player on b5 moving into b6 above it), an open one does not (feet on
// a block's top are not at its sides' height).
bool at_height(const Piece& p, double y_lo, double y_hi) {
    return (p.closed[0] ? p.y0.value <= y_hi : p.y0.value < y_hi) && (p.closed[1] ? y_lo <= p.y1.value : y_lo < p.y1.value);
}

// The pieces at the player's height during a move with feet in [y_lo, y_hi]: a side face's pieces whose height overlaps
// it (at_height); a top or underside's only during a Y move that crosses its plane (no other move crosses a horizontal
// face).
std::vector<std::size_t> active(const Face& face, const std::vector<Piece>& pieces, const char* phase, double y_lo,
                                double y_hi) {
    std::vector<std::size_t> out;
    for (std::size_t k = 0; k < pieces.size(); ++k)
        if (face.axis == 1 ? std::string(phase) == "Y" && y_lo < pieces[k].y0.value && pieces[k].y0.value < y_hi
                           : at_height(pieces[k], y_lo, y_hi))
            out.push_back(k);
    return out;
}

// The horizontal direction [x, z] an objective maximizes, as the disk relaxation's cost reads it.
std::array<double, 2> objective_direction(const Object& objective) {
    const double sense = as_text(at(objective, "sense")) == "MAX" ? 1. : -1.;
    const Value& custom = get_or_null(objective, "customYaw");
    if (!is_null(custom)) {
        const double angle = d(custom) * M_PI / 180.;
        return {-std::sin(angle) * sense, std::cos(angle) * sense};
    }
    return as_text(at(objective, "axis")) == "X" ? std::array<double, 2>{sense, 0.} : std::array<double, 2>{0., sense};
}

// The item's stay-back region, the outward half-plane of its face as a side region [x0, z0, x1, z1] (null
// unbounded), and the favoured half: stay back only when the guide point (else the objective direction) lies on the
// face's outward side, else go past. A face across Y (a top or underside) has no stay back.
std::pair<Value, std::string> stay_back(const Face& face, const VariantInputs& inputs) {
    if (face.axis == 1) return {Value{nullptr}, "go_past"};
    const double plane = d(face.plane);
    bool back = false;
    if (!is_null(inputs.guide_point))
        back = face.sign * (d(items(inputs.guide_point).at(static_cast<std::size_t>(face.axis))) - plane) >= 0;
    else if (!is_null(inputs.objective))
        back = face.sign * objective_direction(fields(inputs.objective))[face.axis / 2] >= 0;
    const bool past = !back;
    Array region{kNull, kNull, kNull, kNull};
    region[static_cast<std::size_t>(face.axis / 2 + (face.sign < 0 ? 2 : 0))] = face.plane;
    return {array(std::move(region)), past ? "go_past" : "stay_back"};
}

// The side above (direction 1) or below (-1) a feet height: it constrains nothing horizontally.
Object y_side(const Num& plane, std::int64_t direction) {
    return {{"key", array({array({text("Y"), integer_value(direction), value(plane)})})},
            {"bounds", array({})},
            {"region", array({kNull, kNull, kNull, kNull})},
            {"axis", text("Y")},
            {"direction", integer_value(direction)},
            {"plane", value(plane)}};
}

// Above the face's highest piece the player is below its feet, else below its lowest.
Object vertical_side(const std::vector<Piece>& pieces, double y_lo) {
    std::optional<Num> below;
    for (const auto& p : pieces)
        if (p.y1.value <= y_lo) below = below ? num_max(*below, p.y1) : p.y1;
    if (below) return y_side(*below, 1);
    Num plane = pieces.front().y0;
    for (const auto& p : pieces) plane = num_min(plane, p.y0);
    return y_side(plane, -1);
}

// The hit part of a side face: the pieces holding the hit's horizontal coordinate, joined along y into the run that
// holds the hit height, as one piece spanning that run (its edges' flags are the run's ends'). Null when no piece
// holds the hit (a hit position outside the cover).
std::optional<Piece> hit_part(const Face& face, const std::vector<Piece>& pieces, const std::array<double, 3>& hit) {
    const std::size_t h0 = face.axis == 0 ? 2 : 0;  // the piece box's horizontal tangent: Z for an X face, X for a Z face
    const double u = hit[h0], y = hit[1];
    std::vector<const Piece*> column;
    for (const auto& p : pieces)
        if (p.box[h0].value <= u && u <= p.box[h0 + 3].value) column.push_back(&p);
    std::optional<Piece> run;
    for (bool grew = true; grew;) {
        grew = false;
        for (const Piece* p : column) {
            const bool joins = run ? p->y0.value <= run->y1.value && run->y0.value <= p->y1.value
                                   : p->y0.value <= y && y <= p->y1.value;
            if (!joins || (run && run->y0.value <= p->y0.value && p->y1.value <= run->y1.value)) continue;
            if (!run) {
                run = *p;
            } else {
                if (p->y0.value < run->y0.value) run->y0 = p->y0, run->closed[0] = p->closed[0];
                if (p->y1.value > run->y1.value) run->y1 = p->y1, run->closed[1] = p->closed[1];
            }
            grew = true;
        }
    }
    return run;
}

// The landing ending a stretch against a side face's plane: "before" when all its regions lie in front of the face,
// "beyond" when all lie behind it, else (straddling, or no landing ends the stretch) "ambiguous".
std::string landing_side(const Object& profile, const Face& face, std::int64_t landing) {
    const Value* events = get(profile, "contactEvents");
    if (!events) return "ambiguous";
    const double plane = d(face.plane);
    const std::size_t lo = face.axis == 0 ? 0 : 1;  // a region [x0, z0, x1, z1]'s bounds on the face's axis
    for (const auto& e_value : items(*events)) {
        const Object& e = fields(e_value);
        if (!json_equal(get_or_null(e, "role"), text("landing")) || i64(at(e, "offset")) != landing || !get(e, "regions"))
            continue;
        bool before = true, beyond = true;
        for (const auto& r_value : items(at(e, "regions"))) {
            const Array& r = items(r_value);
            const double r0 = d(r[lo]), r1 = d(r[lo + 2]);
            before = before && (face.sign < 0 ? r1 <= plane : r0 >= plane);
            beyond = beyond && (face.sign < 0 ? r0 >= plane : r1 <= plane);
        }
        return before ? "before" : beyond ? "beyond" : "ambiguous";
    }
    return "ambiguous";
}

// The finite contact region precedes that input's horizontal movement: entry/exit geometry, never a new position
// pin at tick+1 (post-contact travel envelopes can extend beyond the support's footprint).
Value support_region(const Object& profile, const Value& envelopes, std::int64_t tick) {
    if (const Value* events = get(profile, "contactEvents")) {
        for (const auto& e_value : items(*events)) {
            const Object& e = fields(e_value);
            if (!json_equal(get_or_null(e, "axis"), text("Y")) || !json_equal(get_or_null(e, "direction"), integer_value(-1)) ||
                i64(at(e, "offset")) + 1 != tick || !get(e, "regions"))
                continue;
            const Array& regions = items(at(e, "regions"));
            Num x0 = any_num(items(regions[0])[0]), z0 = any_num(items(regions[0])[1]);
            Num x1 = any_num(items(regions[0])[2]), z1 = any_num(items(regions[0])[3]);
            for (const auto& r : regions) {
                const Array& rect = items(r);
                x0 = num_min(x0, any_num(rect[0]));
                z0 = num_min(z0, any_num(rect[1]));
                x1 = num_max(x1, any_num(rect[2]));
                z1 = num_max(z1, any_num(rect[3]));
            }
            const Array& boxes = items(at(e, "boxes"));
            Num top = any_num(items(boxes.at(0))[4]);
            for (const auto& b : boxes) top = num_max(top, any_num(items(b)[4]));
            return object({{"X", array({value(x0), value(x1)})},
                           {"Z", array({value(z0), value(z1)})},
                           {"Y", array({value(top), value(top)})}});
        }
    }
    return items(at(fields(envelopes), "states")).at(tick);
}

// Whether the player can reach a piece of the face during a move: its plane inside the piece (closed bounds).
Value region_query(std::int64_t tick, const char* phase, const NumBox& box) {
    Array bounds;
    for (const auto& v : box) bounds.push_back(value(v));
    return object({{"alternatives", array({object({{"regions", array({object({{"tick", integer_value(tick)},
                                                                               {"phase", text(phase)},
                                                                               {"bounds", array(std::move(bounds))},
                                                                               {"interior", boolean(false)}})})}})})}});
}

bool ruled_out(const Value& proof) { return is_truthy(at(fields(proof), "ruledOut")); }

// The existing priority of a row set: the hitting solve's squared violation of each row, summed.
double violation(const ConstraintVariants& owner, const Array& rows, const Value& envelopes) {
    double total = 0.;
    for (const auto& r : rows) {
        const Object& row = fields(r);
        const double sign = as_text(at(row, "cmp")) == "GE" ? 1 : -1;
        const double gap =
            sign * (d(at(row, "rhs")) - owner.coordinate(as_text(at(row, "mode")), i64(at(row, "t1")), envelopes).value);
        total += std::max(0., gap) * std::max(0., gap);
    }
    return total;
}

}  // namespace

std::vector<std::pair<std::int64_t, std::int64_t>> landing_segments(const Object& profile, std::int64_t through) {
    // A query ending at an airborne head hit does not create a landing boundary.
    std::set<std::int64_t> cuts{0, through};
    if (const Value* events = get(profile, "contactEvents")) {
        for (const auto& e_value : items(*events)) {
            const Object& e = fields(e_value);
            const Value& role = get_or_null(e, "role");
            if (!json_equal(get_or_null(e, "axis"), text("Y")) || !json_equal(get_or_null(e, "direction"), integer_value(-1)) ||
                !(json_equal(role, text("landing")) || json_equal(role, text("step"))))
                continue;
            const std::int64_t cut = i64(at(e, "offset")) + 1;
            if (0 < cut && cut < through) cuts.insert(cut);
        }
    }
    if (const Value* ground_value = get(profile, "grounded")) {
        const Array& ground = items(*ground_value);
        const auto end = std::min<std::int64_t>(through, static_cast<std::int64_t>(ground.size()));
        for (std::int64_t t = 1; t < end; ++t)
            if (is_truthy(ground[t]) && !is_truthy(ground[t - 1])) cuts.insert(t);
    }
    std::vector<std::int64_t> sorted(cuts.begin(), cuts.end());
    std::vector<std::pair<std::int64_t, std::int64_t>> out;
    for (std::size_t i = 0; i + 1 < sorted.size(); ++i) out.emplace_back(sorted[i], sorted[i + 1]);
    return out;
}

std::int64_t settled_through(const Object& profile, std::int64_t through) {
    // `through` when the prefix ends grounded, else the start of its last (airborne) segment.
    if (const Value* ground = get(profile, "grounded"))
        if (through < static_cast<std::int64_t>(items(*ground).size()) && is_truthy(items(*ground)[through])) return through;
    const auto segments = landing_segments(profile, through);
    return segments.empty() ? 0 : segments.back().first;
}

Array canonical_rows(const Array& rows) {
    using Key = std::tuple<std::int64_t, std::string, std::string>;
    std::vector<std::pair<Key, Object>> bounds;
    for (const auto& r : rows) {
        const Object& row = fields(r);
        const std::string& cmp = as_text(at(row, "cmp"));
        const Key key{i64(at(row, "t1")), as_text(at(row, "mode")), cmp};
        auto found = std::find_if(bounds.begin(), bounds.end(), [&](const auto& b) { return b.first == key; });
        const double rhs = d(at(row, "rhs"));
        if (found == bounds.end() ||
            (cmp == "GE" ? rhs > d(at(found->second, "rhs")) : rhs < d(at(found->second, "rhs")))) {
            if (found == bounds.end())
                bounds.emplace_back(key, row);
            else
                found->second = row;
        }
    }
    std::stable_sort(bounds.begin(), bounds.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    Array out;
    for (auto& [_, row] : bounds) out.push_back(object(std::move(row)));
    return out;
}

bool rows_entailed(const Value& envelopes, const Array& selected, const Array& required) {
    const Array& states = items(at(fields(envelopes), "states"));
    std::vector<std::pair<std::pair<std::int64_t, std::string>, std::pair<double, double>>> bounds;
    auto lookup = [&](std::int64_t t, const std::string& axis) -> std::pair<double, double>& {
        for (auto& [key, value] : bounds)
            if (key.first == t && key.second == axis) return value;
        bounds.push_back({{t, axis}, range_of(fields(states.at(t)), axis)});
        return bounds.back().second;
    };
    for (const auto& r : selected) {
        const Object& row = fields(r);
        auto& [lo, hi] = lookup(i64(at(row, "t1")), as_text(at(row, "mode")));
        const double rhs = d(at(row, "rhs"));
        const std::string& cmp = as_text(at(row, "cmp"));
        if (cmp == "GE") lo = std::max(lo, rhs);
        if (cmp == "LE") hi = std::min(hi, rhs);
    }
    for (const auto& r : required) {
        const Object& row = fields(r);
        const auto [lo, hi] = lookup(i64(at(row, "t1")), as_text(at(row, "mode")));
        const double rhs = d(at(row, "rhs"));
        const std::string& cmp = as_text(at(row, "cmp"));
        // A range bound taken from a row sits kRowWidening outside it: within twice that, the row is implied.
        if ((cmp == "GE" && lo < rhs - 2 * kRowWidening) || (cmp == "LE" && hi > rhs + 2 * kRowWidening)) return false;
    }
    return true;
}

Value prepare_encounter(ConstraintVariants& owner, const Value& item_value, const Value& envelopes) {
    // Prepared atomically: a raised check leaves the unprocessed item resumable.
    const Object& item = fields(item_value);
    if (get(item, "phases")) return item_value;
    const std::string& name = as_text(items(at(item, "faces")).at(0));
    const Face& face = owner.geometry().face(name);
    const std::vector<Piece> pieces = pieces_of(face);
    const Object& profile = owner.profile();
    std::vector<Object> sides;
    Array phases, vertical_clear, covered, uncertain_at, excluded_faces;

    auto index = [&](Object side) -> std::int64_t {
        for (std::size_t i = 0; i < sides.size(); ++i)
            if (json_equal(at(sides[i], "key"), at(side, "key"))) return static_cast<std::int64_t>(i);
        sides.push_back(std::move(side));
        return static_cast<std::int64_t>(sides.size()) - 1;
    };
    auto cover_of = [&](const std::vector<std::size_t>& subset) {
        Array cover;
        for (auto k : subset) cover.push_back(pieces[k].rect);
        return cover;
    };
    auto sides_of = [&](const Array& cover) {
        std::vector<std::int64_t> out;
        const Value found = face_sides(face, cover);
        for (const auto& s : items(found)) out.push_back(index(side_object(s)));
        return out;
    };
    auto boundary = [&](std::int64_t tick) {
        const Value bounds_value = support_region(profile, envelopes, tick);
        const Object& bounds = fields(bounds_value);
        const auto [y_lo, y_hi] = range_of(bounds, "Y");
        const auto at_height = active(face, pieces, "Y", y_lo, y_hi);
        if (at_height.empty()) return std::vector<std::int64_t>{index(vertical_side(pieces, y_lo))};
        std::vector<std::int64_t> out;
        for (auto i : sides_of(cover_of(at_height)))
            if (reaches(sides[i], bounds)) out.push_back(i);
        return out;
    };
    const auto entry = boundary(i64(at(item, "begin")));
    const auto exit = boundary(i64(at(item, "end")));
    std::set<std::int64_t> uncertain;
    if (const Value* cases = get(profile, "caseEvents"))
        for (const auto& e : items(*cases)) {
            const Value* input = get(fields(e), "input");
            uncertain.insert(i64(input ? *input : at(fields(e), "offset")));
        }
    if (const Value* model = get(fields(envelopes), "model"); model && !is_null(*model))
        if (const Value* vertical = get(fields(*model), "vertical"))
            if (const Value* contacts = get(fields(*vertical), "contacts"))
                for (const auto& c : items(*contacts))
                    if (is_truthy(get_or_null(fields(c), "case"))) uncertain.insert(i64(at(fields(c), "state")) - 1);
    // The switch window, where corners and over/under may sit (a side face): the hit's stretch when the landing ending
    // it lies beyond the face; the next stretch, from the first position after the landing, when it lies before the
    // face; else the generator's whole horizon. Corners start at `start` and climb both ways, or forward only.
    const std::int64_t begin = i64(at(item, "begin")), end = i64(at(item, "end")), hit = i64(at(item, "hitTick"));
    std::int64_t lo = begin, hi = end - 1, start = hit;
    bool forward = false;
    const int along = face.axis == 0 ? 1 : 2;  // the move crossing a side face, as a phase index
    if (face.axis != 1) {
        const std::string side = landing_side(profile, face, end - 1);
        if (side == "before") {
            start = face.axis == 2 ? end - 1 : end;  // x(L + 1) for a z-facing face; x and z at L + 1 for an x-facing
            forward = true;
            lo = start;
            hi = start - 1;  // empty unless the next stretch is within the horizon
            for (const auto& [b, e] : landing_segments(profile, owner.through()))
                if (b == end) hi = e - 1;
        } else if (side == "ambiguous") {
            lo = owner.inputs().settled;
            hi = owner.through() - 1;
        }
    }
    const Array& hit_value = items(at(item, "hitPosition"));
    const std::optional<Piece> part =
        face.axis == 1 ? std::nullopt : hit_part(face, pieces, {d(hit_value[0]), d(hit_value[1]), d(hit_value[2])});
    std::set<std::int64_t> required_x, required_z;
    const Array& envelope_phases = items(at(fields(envelopes), "phases"));
    for (std::int64_t tick = std::min(begin, lo); tick <= std::max(end - 1, hi); ++tick) {
        const bool extra = tick < begin || tick >= end;  // a window move outside the stretch: for corners only
        for (int p = 0; p < 3; ++p) {
            const std::string phase = kPhases[p];
            if (face.axis == 1 && p != 0) continue;  // only a Y move crosses a top or underside
            if (extra && (p != along || tick < lo || tick > hi)) continue;
            owner.check();
            owner.metric("phaseChecks");
            const std::int64_t at_phase = 3 * tick + p;
            const Object& bounds = fields(at(fields(envelope_phases.at(tick)), phase));
            const auto [y_lo, y_hi] = range_of(bounds, "Y");
            const auto at_height = active(face, pieces, kPhases[p], y_lo, y_hi);
            if (at_height.empty() && extra) continue;
            if (at_height.empty()) {
                const std::int64_t vertical = index(vertical_side(pieces, y_lo));
                vertical_clear.push_back(array({integer_value(at_phase), integer_value(vertical)}));
                covered.push_back(array({integer_value(at_phase), ints({vertical})}));
                owner.metric("excludedPhases");
                continue;
            }
            // The part of each piece the player can reach during this move: the piece clipped to the move's horizontal
            // reach, then proved reachable by the envelope. The sides are built around those parts only.
            std::vector<Piece> reachable;
            Array queries;
            for (auto k : at_height) {
                Piece part = pieces[k];
                const auto [x_lo, x_hi] = range_of(bounds, "X");
                const auto [z_lo, z_hi] = range_of(bounds, "Z");
                part.box[0] = num_max(part.box[0], flt(x_lo));
                part.box[3] = num_min(part.box[3], flt(x_hi));
                part.box[2] = num_max(part.box[2], flt(z_lo));
                part.box[5] = num_min(part.box[5], flt(z_hi));
                if (part.box[0].value > part.box[3].value || part.box[2].value > part.box[5].value) continue;
                const NumBox& b = part.box;
                part.rect = face.axis == 0   ? array({value(b[1]), value(b[2]), value(b[4]), value(b[5])})
                            : face.axis == 1 ? array({value(b[0]), value(b[2]), value(b[3]), value(b[5])})
                                             : array({value(b[0]), value(b[1]), value(b[3]), value(b[4])});
                queries.push_back(region_query(tick, kPhases[p], part.box));
                reachable.push_back(std::move(part));
            }
            const Value checks = interaction_reachability_many(envelopes, array(std::move(queries)));
            for (std::size_t n = reachable.size(); n-- > 0;)
                if (ruled_out(items(checks)[n])) reachable.erase(reachable.begin() + static_cast<std::ptrdiff_t>(n));
            if (reachable.empty() && extra) continue;
            if (reachable.empty()) {
                std::vector<std::int64_t> certain;
                for (auto i : sides_of(cover_of(at_height)))
                    if (satisfied(sides[i], bounds)) certain.push_back(i);
                covered.push_back(array({integer_value(at_phase), ints(certain)}));
                owner.metric("excludedPhases");
                continue;
            }
            if (uncertain.count(tick)) {
                // Named cases have extra internal probes that neither realized endpoints nor sweep rows specify:
                // keep the unknown for the named-case scene replay to judge.
                if (extra) continue;
                uncertain_at.push_back(integer_value(at_phase));
                owner.metric("uncertainPhases");
                continue;
            }
            const auto states_x = phase_states(tick, phase, "X"), states_z = phase_states(tick, phase, "Z");
            std::vector<std::pair<std::int64_t, Array>> faces;
            Array reachable_cover;
            for (const auto& part : reachable) reachable_cover.push_back(part.rect);
            for (auto i : sides_of(reachable_cover)) {
                Array rows;
                for (const auto& b : items(at(sides[i], "bounds"))) {
                    const Object& bound = fields(b);
                    for (auto t : as_text(at(bound, "axis")) == "X" ? states_x : states_z)
                        rows.push_back(owner.face_row(bound, t, name));
                }
                faces.emplace_back(i, std::move(rows));
            }
            Array face_queries;
            for (const auto& [_, rows] : faces) face_queries.push_back(array(rows));
            const Value face_checks = interaction_reachability_many(envelopes, array(std::move(face_queries)));
            Object options, costs;
            Array all;  // every side of the move, offered or not: a corner's own rows decide its availability
            for (std::size_t n = 0; n < faces.size(); ++n) {
                const auto& [i, rows] = faces[n];
                all.push_back(integer_value(i));
                if (ruled_out(items(face_checks)[n])) {
                    owner.metric("excludedFaces");
                    excluded_faces.push_back(array({integer_value(at_phase), integer_value(i)}));
                    continue;
                }
                options.emplace_back(std::to_string(i), array(rows));
                costs.emplace_back(std::to_string(i), rows.empty() ? integer_value(0) : real(violation(owner, rows, envelopes)));
            }
            if (!extra) {
                required_x.insert(states_x.begin(), states_x.end());
                required_z.insert(states_z.begin(), states_z.end());
            }
            phases.push_back(object({{"at", integer_value(at_phase)}, {"options", object(std::move(options))},
                                     {"costs", object(std::move(costs))}, {"sides", array(std::move(all))},
                                     {"extra", boolean(extra)}}));
        }
    }
    Array possible;
    for (const auto& p : phases) {
        if (is_truthy(at(fields(p), "extra"))) continue;
        const std::int64_t a = i64(at(fields(p), "at"));
        possible.push_back(array({integer_value(a / 3), text(kPhases[a % 3])}));
    }
    // Over or under the hit part: the sides above its top and below its bottom.
    Value over{nullptr}, under{nullptr};
    if (part) {
        over = integer_value(index(y_side(part->y1, 1)));
        under = integer_value(index(y_side(part->y0, -1)));
    }
    // A top or underside's ways off it, as the walk-off leaves a footprint: past each edge of its cover's bounding box.
    Object leave;
    Array footprint;
    if (face.axis == 1) {
        Value edge[4] = {Value{nullptr}, Value{nullptr}, Value{nullptr}, Value{nullptr}};  // x0, z0, x1, z1, kinds kept
        for (const auto& r_value : face.cover)
            for (std::size_t k = 0; k < 4; ++k) {
                const Value& v = items(r_value)[k];
                if (is_null(edge[k]) || (k < 2 ? d(v) < d(edge[k]) : d(v) > d(edge[k]))) edge[k] = v;
            }
        for (const auto& [axis, direction, k] : {std::tuple<const char*, int, std::size_t>{"X", -1, 0}, {"X", 1, 2},
                                                 {"Z", -1, 1}, {"Z", 1, 3}}) {
            Array region{real(-kInf), real(-kInf), real(kInf), real(kInf)};
            region[axis[0] == 'X' ? (direction < 0 ? 2 : 0) : (direction < 0 ? 3 : 1)] = edge[k];
            const Value row = array({array({array({text(axis), integer_value(direction), edge[k]})}), array(region)});
            leave.emplace_back(std::string(axis) + (direction < 0 ? "-" : "+"), integer_value(index(side_object(row))));
        }
        footprint = Array(edge, edge + 4);
    }
    Array side_values;
    for (auto& s : sides) side_values.push_back(object(std::move(s)));
    const Value side_list = array(std::move(side_values));
    Object result = item;
    put(result, "sides", side_list);
    put(result, "phases", array(phases));
    put(result, "verticalClear", array(vertical_clear));
    put(result, "coveredPhases", array(covered));
    put(result, "uncertain", array(uncertain_at));
    put(result, "excludedFaces", array(excluded_faces));
    put(result, "entryFaces", ints(entry));
    put(result, "exitFaces", ints(exit));
    put(result, "required", object({{"X", ints({required_x.begin(), required_x.end()})},
                                    {"Z", ints({required_z.begin(), required_z.end()})}}));
    put(result, "possiblePhases", array(possible));
    if (face.axis == 1) {
        put(result, "leaveSides", object(std::move(leave)));
        put(result, "footprint", array(std::move(footprint)));
    }
    put(result, "window", array({integer_value(lo), integer_value(hi)}));
    put(result, "start", integer_value(start));
    put(result, "forward", boolean(forward));
    if (part)
        put(result, "hitPart", object({{"bottom", value(part->y0)}, {"top", value(part->y1)},
                                       {"closed", array({boolean(part->closed[0]), boolean(part->closed[1])})},
                                       {"over", over}, {"under", under}}));
    const auto [stay, favoured] = stay_back(face, owner.inputs());
    put(result, "stayBack", stay);
    put(result, "favoured", text(favoured));
    auto& state = owner.mutable_state();
    const Value segment = array({at(item, "begin"), at(item, "end")});
    if (!uncertain_at.empty()) {
        const Value record = object({{"faces", at(item, "faces")}, {"segment", segment}, {"phases", array(uncertain_at)}});
        if (!contains(state.uncertain_interactions, record)) state.uncertain_interactions.push_back(record);
    }
    state.encounter_log.push_back(object({{"faces", at(item, "faces")}, {"owner", at(item, "owner")},
                                          {"favoured", text(favoured)}, {"hitTick", at(item, "hitTick")},
                                          {"window", array({integer_value(lo), integer_value(hi)})},
                                          {"start", integer_value(start)}, {"forward", boolean(forward)},
                                          {"segment", segment}, {"sides", side_list},
                                          {"possiblePhases", array(possible)}, {"coveredPhases", array(covered)},
                                          {"excludedFaces", array(excluded_faces)},
                                          {"verticalClear", array(vertical_clear)}, {"uncertain", array(uncertain_at)}}));
    owner.metric("preparedEncounters");
    return object(std::move(result));
}

namespace {

Value describe(const Object& item, const Array& spans) {
    // Exact phase spans are diagnostic truth; integer gates remain convenient labels for consumers that display a
    // tick. Generated rows are never rebuilt from these labels.
    std::vector<std::pair<std::int64_t, std::int64_t>> timeline;
    const Array& phases = items(at(item, "phases"));
    for (const auto& s : spans) {
        const Array& span = items(s);
        const std::int64_t a = i64(span[0]), b = i64(span[1]), f = i64(span[2]);
        bool first = false;
        for (const auto& p : phases) {
            const std::int64_t at_phase = i64(at(fields(p), "at"));
            if (a <= at_phase && at_phase <= b) timeline.emplace_back(at_phase, f);
            first = first || at_phase == a;
        }
        if (!first) timeline.emplace_back(a, f);  // an over/under corner sits on a clear phase
    }
    const Array& entry = items(at(item, "entryFaces"));
    if (!spans.empty() && entry.size() == 1 && !same(item, i64(entry[0]), i64(items(spans[0])[2])))
        // Geometric entry is already covered before the first emitted row; its phase is the selected landing.
        timeline.insert(timeline.begin(), {std::max<std::int64_t>(0, 3 * i64(at(item, "begin")) - 1), i64(entry[0])});
    const std::int64_t last = spans.empty() ? 0 : i64(items(spans.back())[1]);
    for (const auto& c : items(at(item, "coveredPhases"))) {
        const Array& entry_c = items(c);
        const std::int64_t at_phase = i64(entry_c[0]);
        const Array& certain = items(entry_c[1]);
        if (!spans.empty() && timeline[0].first < at_phase && at_phase < last && certain.size() == 1)
            timeline.emplace_back(at_phase, i64(certain[0]));
    }
    for (const auto& v : items(at(item, "verticalClear"))) {
        const std::int64_t a = i64(items(v)[0]), f = i64(items(v)[1]);
        if (!spans.empty() && timeline[0].first < a && a <= last) timeline.emplace_back(a, f);
    }
    for (const auto& v : items(at(item, "verticalClear"))) {
        const std::int64_t a = i64(items(v)[0]), f = i64(items(v)[1]);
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
    const Array& sides = items(at(item, "sides"));
    Array fs, gates, switch_phases, phase_spans, entry_faces, exit_faces;
    for (auto i : chosen) fs.push_back(sides.at(i));
    for (std::size_t n = 1; n < switches.size(); ++n) {
        gates.push_back(integer_value(switches[n] / 3));
        switch_phases.push_back(integer_value(switches[n]));
    }
    for (const auto& s : spans) {
        const Array& span = items(s);
        phase_spans.push_back(array({span[0], span[1], at(fields(sides.at(i64(span[2]))), "key")}));
    }
    for (const auto& i : entry) entry_faces.push_back(sides.at(i64(i)));
    for (const auto& i : items(at(item, "exitFaces"))) exit_faces.push_back(sides.at(i64(i)));
    const auto count = static_cast<std::int64_t>(fs.size());
    return object({{"owner", at(item, "owner")},
                   {"segment", array({at(item, "begin"), at(item, "end")})},
                   {"faces", array(fs)},
                   {"gates", array(std::move(gates))},
                   {"switchPhases", array(std::move(switch_phases))},
                   {"phaseSpans", array(std::move(phase_spans))},
                   {"entryFaces", array(std::move(entry_faces))},
                   {"exitFaces", array(std::move(exit_faces))},
                   {"kind", text(passage_kind(fs))},
                   {"blockageCounts", blockage_counts(fs)},
                   {"blockageCount", integer_value(std::max<std::int64_t>(0, count - 1))}});
}

// Stay back: every chosen side lies within the face's outward half-plane, and the face is still at the player's height
// after the last row (a face clear to the end of the stretch is gone past, over or under it).
bool stays_back(const Object& item, const Array& spans) {
    const Value& stay = at(item, "stayBack");
    if (is_null(stay)) return false;
    const std::int64_t last = i64(items(spans.back())[1]);
    for (const auto& v : items(at(item, "verticalClear")))
        if (i64(items(v)[0]) > last) return false;
    const Region outer = region(Object{{"region", stay}});
    return std::all_of(spans.begin(), spans.end(),
                       [&](const Value& s) { return region_within(outer, region(side_at(item, i64(items(s)[2])))); });
}

// The item's options, next one last (encounter_option pops from the back). H is the face's own side (the side within
// its outward half-plane) and A the axis it faces along: only a move along A crosses the face.
// - Go away (side faces): H's existing rows on every move where the face is at the player's height (both ends of each
//   move); a move whose side the rows so far already prove needs none.
// - Go past one corner at tick k: where tick k's A move starts, the player both in front of the face (H) and past one
//   of its ends or in a gap (an edge side E). The two sides' bounds on that one position, nothing before or after.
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
std::vector<EncounterOption> build_options(ConstraintVariants& owner, const Object& item, const Value& envelopes) {
    const Array& phases = items(at(item, "phases"));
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
    auto add = [&](const Array& rows, Array spans, double cost, int sides, std::int64_t switch_at,
                   const Value& family = Value{nullptr}, bool start = true, bool forward = false) {
        Array canonical = canonical_rows(rows);
        if (canonical.empty()) spans = Array{};  // no rows, no passage
        std::string key = owner.effective_key(canonical);
        built.push_back({start, cost, sides, switch_at, std::move(key),
                         {std::move(canonical), std::move(spans), family, switch_at / 3, forward}});
        owner.metric("optionsBuilt");
    };
    auto at_of = [&](std::size_t i) { return i64(at(fields(phases[i]), "at")); };
    auto offered = [&](std::size_t i) -> const Object& { return fields(at(fields(phases[i]), "options")); };
    auto cost_of = [&](std::size_t i, const std::string& side) { return d(at(fields(at(fields(phases[i]), "costs")), side)); };
    auto proved = [&](const Array& rows, std::size_t i) {
        const Object& sides = offered(i);
        return std::any_of(sides.begin(), sides.end(),
                           [&](const auto& s) { return rows_entailed(envelopes, rows, items(s.second)); });
    };
    auto span = [](std::int64_t a, std::int64_t b, std::int64_t side) {
        return array({integer_value(a), integer_value(b), integer_value(side)});
    };
    auto joined = [](const Array& rows, const Array& more) {
        Array out = rows;
        for (const auto& r : more) out.push_back(r);
        return canonical_rows(out);
    };
    const std::string& face = as_text(items(at(item, "faces")).at(0));
    // A side's bounds on the one position where tick k's move along `axis` starts.
    auto corner_rows = [&](std::int64_t side, std::int64_t tick, const std::string& axis) {
        Array rows;
        for (const auto& b : items(at(side_at(item, side), "bounds"))) {
            const Object& bound = fields(b);
            const auto states = phase_states(tick, axis, as_text(at(bound, "axis")));
            rows.push_back(owner.face_row(bound, *std::min_element(states.begin(), states.end()), face));
        }
        return canonical_rows(rows);
    };
    const Value& stay = at(item, "stayBack");
    if (is_null(stay)) {
        // A top or underside: beside it at the Y move that hit it (else the first one the envelope does not settle),
        // leaving by the walk-off's faces toward the landing ending the hit's jump; a face whose row is unreachable is
        // blocked.
        const std::int64_t hit = i64(at(item, "hitTick"));
        std::optional<std::size_t> target;
        for (std::size_t i = 0; i < n && !target; ++i)
            if (at_of(i) == 3 * hit && !proved({}, i)) target = i;
        for (std::size_t i = 0; i < n && !target; ++i) {
            owner.check();
            if (!proved({}, i)) target = i;
        }
        if (!target) {
            add({}, {}, 0., 0, 0);
        } else {
            const std::int64_t a = at_of(*target);
            const Array& f = items(at(item, "footprint"));
            const std::array<double, 4> footprint{d(f[0]), d(f[1]), d(f[2]), d(f[3])};
            std::optional<std::array<double, 4>> landing;
            if (const Value* events = get(owner.profile(), "contactEvents"))
                for (const auto& e_value : items(*events)) {
                    const Object& e = fields(e_value);
                    if (landing || !json_equal(get_or_null(e, "role"), text("landing")) || i64(at(e, "offset")) < hit ||
                        !get(e, "regions"))
                        continue;
                    landing = std::array<double, 4>{kInf, kInf, -kInf, -kInf};
                    for (const auto& r_value : items(at(e, "regions"))) {
                        const Array& r = items(r_value);
                        for (std::size_t k = 0; k < 2; ++k) {
                            (*landing)[k] = std::min((*landing)[k], d(r[k]));
                            (*landing)[k + 2] = std::max((*landing)[k + 2], d(r[k + 2]));
                        }
                    }
                }
            // Overlapping: every face, nearest the move's start first (as the walk-off orders its rows).
            const Object& state = fields(items(at(fields(envelopes), "states")).at(a / 3));
            const auto [x_lo, x_hi] = range_of(state, "X");
            const auto [z_lo, z_hi] = range_of(state, "Z");
            const double centre[2] = {(x_lo + x_hi) / 2, (z_lo + z_hi) / 2};
            std::vector<std::pair<double, LeaveFace>> near;
            for (std::size_t k = 0; k < 4; ++k)
                near.push_back({std::fabs(centre[k % 2] - footprint[k]), {k % 2 ? "Z" : "X", k < 2 ? -1 : 1}});
            std::stable_sort(near.begin(), near.end(), [](const auto& x, const auto& y) { return x.first < y.first; });
            std::vector<LeaveFace> overlap;
            for (const auto& [_, face_dir] : near) overlap.push_back(face_dir);
            const Object& leave = fields(at(item, "leaveSides"));
            for (const auto& set : leave_sets(footprint, landing, overlap).sets) {
                bool open = false;
                for (const auto& [axis, direction] : set) {
                    const std::int64_t side = i64(at(leave, axis + (direction < 0 ? "-" : "+")));
                    const Array rows = corner_rows(side, a / 3, "Y");
                    if (ruled_out(interaction_reachability(envelopes, array(rows)))) continue;
                    open = true;
                    add(rows, {span(a, a, side)}, violation(owner, rows, envelopes), 1, a);
                }
                if (open) break;
            }
        }
    } else {
        const Region half = region(Object{{"region", stay}});
        const bool x_face = !is_null(items(stay)[0]) || !is_null(items(stay)[2]);
        const std::string axis = x_face ? "X" : "Z";
        const std::int64_t along = x_face ? 1 : 2;  // the face's axis as a phase index
        auto own = [&](const Object& sides) -> std::optional<std::string> {
            for (const auto& [side, _] : sides)
                if (region_within(half, region(side_at(item, std::stoll(side))))) return side;
            return std::nullopt;
        };
        // Go away.
        Array rows, spans;
        std::optional<std::pair<std::int64_t, std::string>> open;  // the current H span's first phase and side
        std::int64_t open_to = 0;
        double paid = 0.;
        bool reached_end = true;
        auto spans_now = [&] {
            Array out = spans;
            if (open) out.push_back(span(open->first, open_to, std::stoll(open->second)));
            return out;
        };
        for (std::size_t i = 0; i < n; ++i) {
            owner.check();
            if (is_truthy(at(fields(phases[i]), "extra"))) continue;  // stay back holds the hit's stretch only
            const Object& sides = offered(i);
            const std::optional<std::string> h = own(sides);
            bool h_phase = h && rows_entailed(envelopes, rows, items(at(sides, *h)));
            if (!h_phase && !proved(rows, i)) {
                if (!h) {
                    reached_end = false;
                    break;
                }
                Array with_h = joined(rows, items(at(sides, *h)));
                if (ruled_out(interaction_reachability(envelopes, array(with_h)))) {
                    reached_end = false;
                    break;
                }
                rows = std::move(with_h);
                paid += cost_of(i, *h);
                h_phase = true;
            }
            if (h_phase) {
                if (open && open->second != *h) {
                    spans.push_back(span(open->first, open_to, std::stoll(open->second)));
                    open.reset();
                }
                if (!open) open.emplace(at_of(i), *h);
                open_to = at_of(i);
            } else if (open) {
                spans.push_back(span(open->first, open_to, std::stoll(open->second)));
                open.reset();
            }
        }
        if (reached_end) add(rows, spans_now(), paid, 1, std::numeric_limits<std::int64_t>::max());
        std::optional<std::int64_t> h_side;
        for (std::size_t s = 0; s < items(at(item, "sides")).size(); ++s)
            if (region_within(half, region(side_at(item, static_cast<std::int64_t>(s))))) h_side = static_cast<std::int64_t>(s);
        const Array& window = items(at(item, "window"));
        const std::int64_t lo = i64(window[0]), hi = i64(window[1]), start = i64(at(item, "start"));
        const std::int64_t hit = i64(at(item, "hitTick"));
        const bool forward = is_truthy(at(item, "forward"));
        // Go past one corner. Each candidate: a window tick's move along the face's axis and an opening of it on one
        // side of the hit along the face (a side touching the face's half-plane without lying in it).
        const std::size_t t0 = x_face ? 1 : 0;  // a region [x0, z0, x1, z1]'s bounds along the face
        const double u = d(items(at(item, "hitPosition")).at(x_face ? 2 : 0));
        struct Corner {
            std::int64_t direction, ordinal, at, side;
            Array rows;
        };
        std::vector<Corner> corners;
        Array queries;
        for (std::size_t i = 0; i < n && h_side; ++i) {
            owner.check();
            const std::int64_t a = at_of(i);
            if (a % 3 != along || a / 3 < lo || a / 3 > hi) continue;
            std::vector<std::pair<double, std::int64_t>> openings[2];  // -/+ along the face: (distance from the hit, side)
            for (const auto& s_value : items(at(fields(phases[i]), "sides"))) {
                const std::int64_t s = i64(s_value);
                const Region r = region(side_at(item, s));
                if (region_within(half, r) || !intersects(half, r)) continue;
                if (r[t0] >= u) openings[1].emplace_back(r[t0] - u, s);
                else if (r[t0 + 2] <= u) openings[0].emplace_back(u - r[t0 + 2], s);
            }
            for (int k = 0; k < 2; ++k) {
                std::stable_sort(openings[k].begin(), openings[k].end());
                for (std::size_t o = 0; o < openings[k].size(); ++o) {
                    const std::int64_t s = openings[k][o].second;
                    Array rows = joined(corner_rows(*h_side, a / 3, axis), corner_rows(s, a / 3, axis));
                    queries.push_back(array(rows));
                    corners.push_back({k ? 1 : -1, static_cast<std::int64_t>(o), a, s, std::move(rows)});
                }
            }
        }
        const Value checks = queries.empty() ? array({}) : interaction_reachability_many(envelopes, array(std::move(queries)));
        std::vector<std::pair<std::int64_t, std::int64_t>> families;  // (direction, ordinal), first seen
        for (std::size_t c = 0; c < corners.size(); ++c) {
            if (ruled_out(items(checks)[c])) {
                owner.metric("optionsRuledOut");
                continue;
            }
            const std::pair<std::int64_t, std::int64_t> f{corners[c].direction, corners[c].ordinal};
            if (std::find(families.begin(), families.end(), f) == families.end()) families.push_back(f);
        }
        for (const auto& [direction, ordinal] : families) {
            std::vector<const Corner*> ticks;
            for (std::size_t c = 0; c < corners.size(); ++c)
                if (!ruled_out(items(checks)[c]) && corners[c].direction == direction && corners[c].ordinal == ordinal)
                    ticks.push_back(&corners[c]);
            // No corner at the start: the first later one starts, climbing forward (rule 3b).
            const Corner* first = nullptr;
            for (const Corner* c : ticks)
                if (c->at / 3 >= start && (!first || c->at < first->at)) first = c;
            if (!first) continue;
            const bool ahead = forward || first->at / 3 != start;
            const Value family = array({text("corner"), at(side_at(item, *h_side), "key"), integer_value(direction),
                                        integer_value(ordinal)});
            for (const Corner* c : ticks) {
                if (ahead && c->at < first->at) continue;
                add(c->rows, {span(c->at, c->at, *h_side), span(c->at, c->at, c->side)},
                    violation(owner, c->rows, envelopes), 2, c->at, family, c == first, ahead);
            }
        }
        // Over or under the hit part: the in-front row from the first tick after the hit (from the start, for a window
        // after the landing) whose move along the face has the hit part below or above the player, on while it stays so.
        if (const Value* part_value = get(item, "hitPart"); part_value && h_side) {
            const Object& part = fields(*part_value);
            const double bottom = d(at(part, "bottom")), top = d(at(part, "top"));
            const bool closed_bottom = is_truthy(items(at(part, "closed"))[0]), closed_top = is_truthy(items(at(part, "closed"))[1]);
            const Array& envelope_phases = items(at(fields(envelopes), "phases"));
            std::int64_t kind = 0, first = 0;
            for (std::int64_t k = std::max(lo, forward ? start : hit + 1); k <= hi; ++k) {
                owner.check();
                const auto [y_lo, y_hi] = range_of(fields(at(fields(envelope_phases.at(k)), kPhases[along])), "Y");
                const std::int64_t now = (closed_top ? y_lo > top : y_lo >= top)            ? 1
                                         : (closed_bottom ? y_hi < bottom : y_hi <= bottom) ? -1
                                                                                            : 0;
                if (!kind) {
                    if (!now) continue;
                    kind = now;
                    first = k;
                } else if (now != kind) {
                    break;
                }
                const std::int64_t a = 3 * k + along;
                const Array rows = corner_rows(*h_side, k, axis);
                const Value family = array({text(kind > 0 ? "over" : "under"), at(side_at(item, *h_side), "key")});
                add(rows, {span(a, a, *h_side), span(a, a, i64(at(part, kind > 0 ? "over" : "under")))},
                    violation(owner, rows, envelopes), 1, a, family, k == first, true);
            }
        }
    }
    std::stable_sort(built.begin(), built.end(), [](const Built& a, const Built& b) {
        return std::tie(a.start, b.cost, b.sides, a.switch_at, b.key) < std::tie(b.start, a.cost, a.sides, b.switch_at, a.key);
    });
    std::vector<EncounterOption> out;
    for (auto& b : built) out.push_back(std::move(b.option));
    return out;
}

}  // namespace

std::optional<Value> encounter_option(ConstraintVariants& owner, const Value& item_value, VariantCursor& cursor,
                                      const Value& envelopes) {
    const Value prepared = prepare_encounter(owner, item_value, envelopes);
    const Object& item = fields(prepared);
    // Built whole, then published: an interrupted build leaves the cursor unbuilt.
    if (!cursor.pending) cursor.pending = build_options(owner, item, envelopes);
    if (!cursor.completed) cursor.completed.emplace();
    auto& state = owner.mutable_state();
    auto dropped = [&](const char* reason, const Array& rows) {
        state.dropped_options.push_back(object({{"faces", at(item, "faces")},
                                                {"segment", array({at(item, "begin"), at(item, "end")})},
                                                {"reason", text(reason)}, {"rows", array(rows)}}));
    };
    while (!cursor.pending->empty()) {
        owner.check();
        const EncounterOption next = std::move(cursor.pending->back());
        cursor.pending->pop_back();
        owner.metric("optionLeaves");
        const std::string key = owner.effective_key(next.rows);
        if (std::find(cursor.completed->begin(), cursor.completed->end(), key) != cursor.completed->end()) {
            owner.metric("duplicateOptions");
            dropped("duplicate", next.rows);
            continue;
        }
        if (ruled_out(interaction_reachability(envelopes, array(next.rows)))) {
            owner.metric("optionsRuledOut");
            continue;
        }
        cursor.completed->push_back(key);
        Object option{{"rows", array(next.rows)}};
        if (!is_null(next.family)) {  // a climbed way past
            option.emplace_back("passage", describe(item, next.spans));
            option.emplace_back("family", next.family);
            option.emplace_back("switches", array({integer_value(next.switch_tick)}));
            option.emplace_back("forward", boolean(next.forward));
            owner.metric("waysPast");
            option.emplace_back("half", text("go_past"));
        } else if (!next.spans.empty()) {
            option.emplace_back("passage", describe(item, next.spans));
            const bool back = stays_back(item, next.spans);
            owner.metric(back ? "stayBack" : "waysPast");
            option.emplace_back("half", text(back ? "stay_back" : "go_past"));
        }
        return object(std::move(option));
    }
    return std::nullopt;
}

}  // namespace pkc
