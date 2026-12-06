// Finite-scene collision replay on the face table: the player's feet point against the faces' player-space covers, one
// sweep per tick, Y then X then Z clipping at the nearest face, sneak edge reduction, the two step-up alternatives and
// ladder carry, all in doubles.
#include "pkc/scene/static_collision.hpp"
#include "static_collision_internal.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <map>
#include <set>
#include <string>
#include <tuple>
#include <vector>

#include "../value_ops.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

const double kHalfWidth = f32(0.6) / 2;  // half the player's width
const double kBodyHeight = f32(1.8);     // the player's height
constexpr double kReplayTolerance = 1e-4;  // the slack of a replay comparison
const char* const kSceneFields[] = {"version", "profile", "bounds", "solids", "ladders", "surfaces", "stepHeight",
                                    "metadata"};
const int kTangentAxes[3][2] = {{1, 2}, {0, 2}, {0, 1}};

double scene_number(const Value& value) {  // _number
    if (auto* i = std::get_if<std::int64_t>(&value.data)) return static_cast<double>(*i);
    if (auto* d = std::get_if<double>(&value.data))
        if (std::isfinite(*d)) return *d;
    fail("Nonfinite scene number");
}

Aabb box_of(const Value* value) {  // _box
    if (!value || !is_list(*value) || items(*value).size() != 6) fail("A box needs six finite bounds");
    Aabb box{};
    for (int i = 0; i < 6; ++i) box[i] = scene_number(items(*value)[i]);
    if (!(box[0] < box[3] && box[1] < box[4] && box[2] < box[5])) fail("A box must have positive volume");
    return box;
}

Cell cell_of(const Value* value) {  // _cell
    if (!value || !is_list(*value) || items(*value).size() != 3) fail("A cell needs three integer coordinates");
    Cell cell{};
    for (int i = 0; i < 3; ++i) {
        double v = scene_number(items(*value)[i]);
        if (v != std::floor(v)) fail("A cell coordinate must be an integer");
        cell[i] = static_cast<std::int64_t>(v);
    }
    return cell;
}

bool contains_box(const Aabb& outer, const Aabb& inner) {
    return inner[0] >= outer[0] && inner[3] <= outer[3] && inner[1] >= outer[1] && inner[4] <= outer[4] &&
           inner[2] >= outer[2] && inner[5] <= outer[5];
}

Aabb point_region(const Vector& p) { return {p[0], p[1], p[2], p[0], p[1], p[2]}; }

// The player's body over a region of feet points.
Aabb body(const Aabb& r) {
    return {r[0] - kHalfWidth, r[1], r[2] - kHalfWidth, r[3] + kHalfWidth, r[4] + kBodyHeight, r[5] + kHalfWidth};
}

Aabb offset(const Aabb& b, double x, double y, double z) {
    return {b[0] + x, b[1] + y, b[2] + z, b[3] + x, b[4] + y, b[5] + z};
}

// min(0., v) / max(0., v) keep 0. on ties.
double lower(double v) { return v < 0. ? v : 0.; }
double upper(double v) { return v > 0. ? v : 0.; }

Aabb sweep(const Aabb& b, double x, double y, double z) {
    return {b[0] + lower(x), b[1] + lower(y), b[2] + lower(z), b[3] + upper(x), b[4] + upper(y), b[5] + upper(z)};
}

Vector center(const Aabb& b) { return {(b[0] + b[3]) / 2, b[1], (b[2] + b[5]) / 2}; }

double edge_step(double value) {
    if (-0.05 <= value && value < 0.05) return 0.;
    return value > 0 ? value - 0.05 : value + 0.05;
}

double num(const Value& value) {
    double out;
    if (!numeric(value, out)) fail("expected a number");
    return out;
}

std::size_t direction(int axis, std::int64_t sign) { return static_cast<std::size_t>(2 * axis + (sign > 0)); }

}  // namespace

StaticScene::StaticScene(const SceneGeometry& geometry, const Value* value, const Value* modeled) : geometry_(geometry) {
    if (!value || !is_object(*value)) fail("Expected a collision scene object");
    const Object& scene = fields(*value);
    for (const auto& entry : scene)
        if (std::none_of(std::begin(kSceneFields), std::end(kSceneFields),
                         [&](const char* k) { return entry.first == k; }))
            fail("Unsupported scene field: " + entry.first);
    if (!json_equal(get_or_null(scene, "version"), integer_value(1)) ||
        !json_equal(get_or_null(scene, "profile"), text("minecraft-1.8.9")))
        fail("Expected scene version 1, minecraft-1.8.9");
    bounds_ = box_of(get(scene, "bounds"));
    step_height_ = kStepHeight;
    if (const Value* step = get(scene, "stepHeight")) step_height_ = f32(scene_number(*step));
    if (step_height_ != 0. && step_height_ != kStepHeight) fail("stepHeight must be 0 or the widened float 0.6F");
    // The solids are scene input: validated here, collided with through the face table built from them.
    const Value* solids = get(scene, "solids");
    if (!solids || !is_list(*solids)) fail("A scene needs a solids list");
    for (const auto& solid : items(*solids))
        if (!contains_box(bounds_, box_of(&solid))) fail("Solid outside scene bounds");
    if (const Value* ladders = get(scene, "ladders"); ladders && is_truthy(*ladders))
        for (const auto& cell : items(*ladders)) ladders_.insert(cell_of(&cell));
    if (const Value* surfaces = get(scene, "surfaces"); surfaces && is_truthy(*surfaces))
        for (const auto& surface : items(*surfaces)) {
            double slip = scene_number(is_object(surface) ? get_or_null(fields(surface), "slipperiness") : kNull);
            if (!(0 < slip && slip <= 1)) fail("Invalid slipperiness");
            cell_of(get(fields(surface), "cell"));
        }
    std::set<std::string> names;
    if (modeled)
        for (const auto& name : items(*modeled)) names.insert(as_text(name));
    for (int axis = 0; axis < 3; ++axis)
        for (std::int64_t sign : {-1, 1})
            for (const Face& face : geometry.faces(axis, sign))
                if (!modeled || names.count(face.name)) faces_[direction(axis, sign)].push_back(&face);
}

bool StaticScene::ladder(const Vector& position) const {
    if (ladders_.empty()) return false;
    return ladders_.count({static_cast<std::int64_t>(std::floor(position[0])),
                           static_cast<std::int64_t>(std::floor(position[1])),
                           static_cast<std::int64_t>(std::floor(position[2]))}) > 0;
}

void StaticScene::check_bounds(const Aabb& region) const {
    if (!contains_box(bounds_, body(region))) fail("Replay collision query leaves the supplied scene bounds");
}

bool StaticScene::inside(const Vector& p) const {
    const std::array<double, 4> at{p[0], p[2], p[0], p[2]};
    double nearest = INFINITY;
    bool top = false;
    for (std::int64_t sign : {-1, 1})  // undersides first: a top at the same plane wins
        for (const Face* face : faces_[direction(1, sign)]) {
            const double plane = num(face->plane);
            if (plane < p[1] || plane > nearest || !overlaps(*face, at)) continue;
            if (plane == p[1]) return false;
            nearest = plane;
            top = sign > 0;
        }
    return top;
}

bool StaticScene::occupied(const Aabb& point) const {
    check_bounds(point);
    return inside(center(point));
}

Vector StaticScene::start(const Vector& p) const {
    if (!contains_box(bounds_, body(point_region(p)))) fail("Player starts outside scene bounds");
    if (inside(p)) fail("Player starts inside a solid");
    return p;
}

double StaticScene::clip(Aabb& region, double value, int axis, std::vector<Clip>* clips) const {
    if (value == 0) return value;
    const int u = kTangentAxes[axis][0], v = kTangentAxes[axis][1];
    const std::array<double, 4> tangent{region[u], region[v], region[u + 3], region[v + 3]};
    const double requested = value;
    const Face* hit = nullptr;
    // The faces meeting the move: facing against it, at or ahead of the region.
    for (const Face* face : faces_[direction(axis, value > 0 ? -1 : 1)]) {
        const double plane = num(face->plane);
        double gap;
        if (value > 0) {
            if (region[axis + 3] > plane || (gap = plane - region[axis + 3]) >= value) continue;
        } else {
            if (region[axis] < plane || (gap = plane - region[axis]) <= value) continue;
        }
        if (!overlaps(*face, tangent)) continue;
        value = gap;
        hit = face;
    }
    if (hit) {
        region[axis] = region[axis + 3] = num(hit->plane);
        if (clips) clips->push_back({hit, axis, requested, value, center(region)});
    } else {
        region[axis] += value;
        region[axis + 3] += value;
    }
    return value;
}

Motion StaticScene::move(const Vector& point, const Vector& velocity, bool grounded, bool sneak) const {
    const Aabb original = point_region(point);
    double x = velocity[0], y = velocity[1], z = velocity[2];
    double ex = x, ey = y, ez = z;
    if (grounded && sneak) {
        while (x != 0 && !occupied(offset(original, x, -1., 0.))) ex = x = edge_step(x);
        while (z != 0 && !occupied(offset(original, 0., -1., z))) ez = z = edge_step(z);
        while (x != 0 && z != 0 && !occupied(offset(original, x, -1., z))) {
            ex = x = edge_step(x);
            ez = z = edge_step(z);
        }
    }
    check_bounds(sweep(original, x, y, z));
    std::vector<Clip> clips, triggers;
    Aabb moved = original;
    y = clip(moved, y, 1, &clips);
    bool can_step = grounded || (ey != y && ey < 0);
    x = clip(moved, x, 0, &clips);
    z = clip(moved, z, 2, &clips);
    bool stepped = false;
    if (step_height_ > 0 && can_step && (ex != x || ez != z)) {
        check_bounds(sweep(original, ex, step_height_, ez));
        std::vector<Clip> clips_a, clips_b;
        // A rises from the region of the whole horizontal move, B from the start point.
        Aabb swept = sweep(original, ex, 0., ez);
        double rise_a = clip(swept, step_height_, 1, nullptr);
        Aabb a = original;
        a[1] = a[4] = swept[1];
        double ax = clip(a, ex, 0, &clips_a);
        double az = clip(a, ez, 2, &clips_a);
        Aabb b = original;
        double rise_b = clip(b, step_height_, 1, nullptr);
        double bx = clip(b, ex, 0, &clips_b);
        double bz = clip(b, ez, 2, &clips_b);
        bool use_a = ax * ax + az * az > bx * bx + bz * bz;
        Aabb step_point = use_a ? a : b;
        double sx = use_a ? ax : bx, sz = use_a ? az : bz;
        std::vector<Clip>& step_clips = use_a ? clips_a : clips_b;
        double sy = clip(step_point, -(use_a ? rise_a : rise_b), 1, &step_clips);
        if (x * x + z * z < sx * sx + sz * sz) {
            moved = step_point;
            x = sx;
            y = sy;
            z = sz;
            stepped = true;
            triggers = std::move(clips);
            clips = std::move(step_clips);
        }
    }
    bool blocked_x = ex != x, blocked_z = ez != z, vertical = ey != y;
    Vector carry{blocked_x ? 0. : velocity[0], vertical ? 0. : velocity[1], blocked_z ? 0. : velocity[2]};
    if ((blocked_x || blocked_z) && ladder(center(moved))) carry[1] = 0.2;
    return {center(moved), carry, vertical && ey < 0, blocked_x, blocked_z, vertical, stepped,
            std::move(clips), std::move(triggers)};
}

namespace {

Vector vector_of(const Value& value) {  // _vector
    if (!is_list(value) || items(value).size() != 3) fail("Expected X/Y/Z");
    Vector v{};
    for (int i = 0; i < 3; ++i) {
        const Value& item = items(value)[i];
        if (std::holds_alternative<bool>(item.data) || !numeric(item, v[i]) || !std::isfinite(v[i]))
            fail("Nonfinite scene check");
    }
    return v;
}

double field(const Object& event, const char* key, double fallback) {  // `fallback` when absent
    const Value* value = get(event, key);
    return value ? num(*value) : fallback;
}

int axis_of(const Object& event) { return static_cast<int>(field(event, "axis", 0)); }

bool has(const Object& event, const char* key) {  // present and not null
    const Value* value = get(event, key);
    return value && !is_null(*value);
}

bool truthy(const Object& event, const char* key) {  // false when absent
    const Value* value = get(event, key);
    return value && is_truthy(*value);
}

// The contact's face of the table; null for a contact naming none (ladder geometry names a surface id, legacy inputs
// name no face), which is matched by axis, direction and plane only.
const Face* face_of(const StaticScene& scene, const Object& event) {
    const Value* name = get(event, "face");
    const auto* text = name ? std::get_if<std::string>(&name->data) : nullptr;
    return text ? scene.geometry().find_face(*text) : nullptr;
}

// Ladder geometry has no face table: its contacts carry their blocks' collision boxes. The point at a clip is on such a
// contact when one of its boxes, expanded to player space, has its face toward the move on the contact's plane and
// strictly holds the point on that face's tangent axes (the blocks' own check: the clip met a member box or one
// coplanar with it that the player overlaps).
bool on_boxes(const Object& contact, int axis, const Vector& at) {
    const Value* boxes = get(contact, "boxes");
    if (!boxes || !is_list(*boxes)) return false;
    const double plane = field(contact, "plane", 0.), direction = field(contact, "direction", 0);
    for (const Value& value : items(*boxes)) {
        if (!is_list(value) || items(value).size() != 6) continue;
        Aabb b{};
        for (int i = 0; i < 6; ++i) b[i] = num(items(value)[i]);
        const Aabb e{b[0] - kHalfWidth, b[1] - kBodyHeight, b[2] - kHalfWidth, b[3] + kHalfWidth, b[4], b[5] + kHalfWidth};
        bool holds = (direction > 0 ? e[axis] : e[axis + 3]) == plane;
        for (int t : kTangentAxes[axis]) holds = holds && e[t] < at[t] && at[t] < e[t + 3];
        if (holds) return true;
    }
    return false;
}

// Whether a horizontal clip that triggered the step was on the side along an edge of the case's face, at that edge:
// a case's existing "the step was triggered by one of its blocks", on faces.
bool triggered_by(const StaticScene& scene, const Face& face, const std::vector<Clip>& triggers) {
    const std::vector<Edge> all = edges(face);
    for (const Clip& c : triggers) {
        if (c.axis == 1) continue;
        const std::int64_t sign = c.requested > 0 ? -1 : 1;  // the side's outward normal, against the move
        const double along = c.axis == 0 ? c.at[2] : c.at[0];
        for (const Edge& edge : all) {
            if (edge.axis != c.axis || edge.sign != sign || along < edge.lo.value - kEdgeTolerance ||
                along > edge.hi.value + kEdgeTolerance)
                continue;
            for (const Face* side : scene.geometry().sides(face, edge))
                if (side == c.face) return true;
        }
    }
    return false;
}

bool contact_mismatch(const StaticScene& scene, const std::vector<const Object*>& events, double move_y,
                      const Motion& hit) {
    if (hit.stepped && std::none_of(events.begin(), events.end(), [](const Object* e) {
            return truthy(*e, "step") || has(*e, "movementCase");
        }))
        return true;
    if (!hit.stepped && hit.vertical && move_y > 0 &&
        std::none_of(events.begin(), events.end(), [](const Object* e) { return field(*e, "axis", 0) == 1; }))
        return true;
    bool axis_x = false, axis_z = false;
    for (const Object* e : events) {
        axis_x = axis_x || field(*e, "axis", 0) == 0;
        axis_z = axis_z || field(*e, "axis", 0) == 2;
    }
    if (hit.blocked_x != axis_x || hit.blocked_z != axis_z) return true;
    for (const Object* e : events) {
        const Object& event = *e;
        int axis = axis_of(event);
        double plane = field(event, "plane", 0.);
        const Face* face = face_of(scene, event);
        if (has(event, "movementCase")) {
            if (!hit.stepped || (face && !triggered_by(scene, *face, hit.step_triggers)) || axis != 1 ||
                std::abs(hit.position[1] - plane) > kReplayTolerance)
                return true;
            continue;
        }
        if (truthy(event, "step")) {
            const bool supported = face && overlaps(*face, {hit.position[0], hit.position[2], hit.position[0],
                                                            hit.position[2]});
            if (!hit.stepped || axis != 1 || field(event, "direction", 0) != -1 || (face && !supported) ||
                std::abs(hit.position[1] - plane) > kReplayTolerance)
                return true;
            continue;
        }
        const Clip* last = nullptr;
        for (const auto& c : hit.clips)
            if (c.axis == axis) last = &c;
        if (!last || last->requested == last->value || last->requested * field(event, "direction", 0) <= 0 ||
            std::abs(hit.position.at(axis) - plane) > kReplayTolerance)
            return true;
        if (face ? last->face != face : has(event, "boxes") && !on_boxes(event, axis, last->at)) return true;
    }
    return false;
}

Value vector_value(const Vector& v) { return array({real(v[0]), real(v[1]), real(v[2])}); }

}  // namespace

Value check_scene(const SceneGeometry& geometry, const Value& request_value, std::optional<double> seconds) {
    using Clock = std::chrono::steady_clock;
    const auto started = Clock::now();
    const Object& request = fields(request_value);
    const Value* modeled = get(request, "modeledFaces");
    StaticScene scene(geometry, get(request, "scene"), modeled && !is_null(*modeled) ? modeled : nullptr);
    const Value* positions = get(request, "positions");
    const Value* movement = get(request, "movement");
    const Value* ground = get(request, "expectedGround");
    if (!movement || !is_list(*movement) || !positions || !is_list(*positions) || !ground || !is_list(*ground))
        fail("Scene check needs positions, movement and expectedGround");
    const std::size_t n = items(*movement).size();
    if (items(*positions).size() != n + 1 || items(*ground).size() != n + 1)
        fail("Scene check arrays have inconsistent lengths");
    auto optional_list = [&](const char* key) -> const Array* {
        const Value* value = get(request, key);
        return value && !is_null(*value) ? &items(*value) : nullptr;
    };
    const Array *sneak = optional_list("sneak"), *ladder = optional_list("ladderTicks");
    const Array *velocities = optional_list("velocities"), *friction = optional_list("friction");
    std::map<double, std::vector<const Object*>> contacts;
    if (const Value* events = get(request, "contacts"); events && is_truthy(*events))
        for (const auto& event_value : items(*events)) {
            const Object& event = fields(event_value);
            // A contact's face is where it touches: its axis, the side facing its move and its plane. A case's plane
            // is its feet height after the step instead (a grind's face is the low underside).
            if (const Face* face = face_of(scene, event); face && !has(event, "movementCase"))
                if (face->axis != axis_of(event) || face->sign != -field(event, "direction", 0) ||
                    std::abs(num(face->plane) - field(event, "plane", 0.)) > kReplayTolerance)
                    fail("Contact face does not match the scene");
            contacts[field(event, "state", 0)].push_back(&event);
        }
    const Array& expected_ground = items(*ground);
    Vector point = scene.start(vector_of(items(*positions)[0]));
    if (ladder && (ladder->size() != n + 1 ||
                   !json_equal(boolean(scene.ladder(vector_of(items(*positions)[0]))), (*ladder)[0])))
        return object({{"feasible", boolean(false)}, {"reason", text("initial_ladder_membership")}});
    for (std::size_t t = 0; t < n; ++t) {
        if (seconds && std::chrono::duration<double>(Clock::now() - started).count() > *seconds)
            throw Timeout("Scene check exceeded the budget");
        const Value& move = items(*movement)[t];
        bool sneaking = sneak && is_truthy((*sneak)[t]);
        const auto tick = integer_value(static_cast<std::int64_t>(t));
        if (scene.ladder(point)) {
            const Array& m = items(move);
            if (std::abs(num(m[0])) > kCap || std::abs(num(m[2])) > kCap || num(m[1]) < -.15 ||
                (sneaking && num(m[1]) < 0))
                return object({{"feasible", boolean(false)}, {"tick", tick}, {"reason", text("ladder_cap_contract")}});
        }
        Motion hit;
        try {
            hit = scene.move(point, vector_of(move), is_truthy(expected_ground[t]), sneaking);
        } catch (const std::invalid_argument& error) {
            return object({{"feasible", boolean(false)}, {"tick", tick}, {"reason", text("scene_query")},
                           {"message", text(error.what())}});
        }
        Vector expected = vector_of(items(*positions)[t + 1]);
        const Vector& position = hit.position;
        double error = std::max({std::abs(position[0] - expected[0]), std::abs(position[1] - expected[1]),
                                 std::abs(position[2] - expected[2])});
        bool occupancy = ladder && !json_equal(boolean(scene.ladder(position)), (*ladder)[t + 1]);
        double velocity_error = 0.;
        if (velocities) {
            Vector target = vector_of((*velocities)[t + 1]);
            double f = num((*friction)[t]);
            velocity_error = std::max({std::abs(hit.velocity[0] * f - target[0]),
                                       std::abs((hit.velocity[1] - kGravity) * kYDrag - target[1]),
                                       std::abs(hit.velocity[2] * f - target[2])});
        }
        static const std::vector<const Object*> kEmpty;
        auto found = contacts.find(static_cast<double>(t + 1));
        bool mismatch = contact_mismatch(scene, found == contacts.end() ? kEmpty : found->second,
                                         num(items(move)[1]), hit);
        bool ground_differs = !json_equal(boolean(hit.on_ground), expected_ground[t + 1]);
        if (mismatch || occupancy || velocity_error > kReplayTolerance || error > kReplayTolerance || ground_differs) {
            const std::vector<Clip>& diagnostics = hit.stepped ? hit.step_triggers : hit.clips;
            std::map<int, std::size_t> last;
            for (std::size_t i = 0; i < diagnostics.size(); ++i) last[diagnostics[i].axis] = i;
            Array clips;
            for (std::size_t i = 0; i < diagnostics.size(); ++i) {
                const Clip& c = diagnostics[i];
                if (i != last[c.axis] || (hit.stepped && c.axis == 1)) continue;
                if (c.axis == 1 && std::abs(position[1] - expected[1]) <= kReplayTolerance && !ground_differs) continue;
                const std::size_t rectangle =
                    cover_rectangle(*c.face, c.at[kTangentAxes[c.axis][0]], c.at[kTangentAxes[c.axis][1]]);
                clips.push_back(object({{"face", text(c.face->name)},
                                        {"rectangle", integer_value(static_cast<std::int64_t>(rectangle))},
                                        {"axis", integer_value(c.axis)},
                                        {"direction", integer_value(c.requested > 0 ? 1 : -1)},
                                        {"position", vector_value(c.at)}}));
            }
            return object({{"feasible", boolean(false)},
                           {"tick", tick},
                           {"reason", text(hit.stepped ? "unplanned_step" : "scene_collision")},
                           {"positionError", real(error)},
                           {"contactMismatch", boolean(mismatch)},
                           {"occupancyMismatch", boolean(occupancy)},
                           {"velocityError", real(velocity_error)},
                           {"actualPosition", vector_value(position)},
                           {"clips", array(std::move(clips))}});
        }
        point = hit.position;
    }
    return object({{"feasible", boolean(true)}, {"ticks", integer_value(static_cast<std::int64_t>(n))}});
}

}  // namespace pkc
