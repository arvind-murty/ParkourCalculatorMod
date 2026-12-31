// Finite-scene collision replay on the face table: the player's feet point against the faces' player-space covers, one
// sweep per tick, Y then X then Z clipping at the nearest face, sneak edge reduction, the two step-up alternatives and
// ladder carry, all in doubles.
#include "pkc/scene/static_collision.hpp"
#include "static_collision_internal.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <iterator>
#include <map>
#include <set>
#include <string>
#include <tuple>
#include <vector>

#include "../value_ops.hpp"
#include "records.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

const double kHalfWidth = f32(0.6) / 2;  // half the player's width
const double kBodyHeight = f32(1.8);     // the player's height
constexpr double kReplayTolerance = 1e-4;  // the slack of a replay comparison
const char* const kSceneFields[] = {"version", "profile", "bounds", "solids", "ladders", "surfaces", "stepHeight",
                                    "metadata"};
const int kTangentAxes[3][2] = {{1, 2}, {0, 2}, {0, 1}};

double scene_number(const Value& value) {
    if (auto* i = std::get_if<std::int64_t>(&value.data)) return static_cast<double>(*i);
    if (auto* d = std::get_if<double>(&value.data))
        if (std::isfinite(*d)) return *d;
    fail("Nonfinite scene number");
}

Aabb checked_box(const Aabb& box) {
    for (double v : box)
        if (!std::isfinite(v)) fail("Nonfinite scene number");
    if (!(box[0] < box[3] && box[1] < box[4] && box[2] < box[5])) fail("A box must have positive volume");
    return box;
}

Aabb box_of(const Value* value) {
    if (!value || !is_list(*value) || items(*value).size() != 6) fail("A box needs six finite bounds");
    Aabb box{};
    for (int i = 0; i < 6; ++i) box[i] = scene_number(items(*value)[i]);
    return checked_box(box);
}

Aabb box_of(const Box& box) { return checked_box({box[0], box[1], box[2], box[3], box[4], box[5]}); }

Cell cell_of(const Value* value) {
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

std::size_t direction(int axis, std::int64_t sign) { return static_cast<std::size_t>(2 * axis + (sign > 0)); }

}  // namespace

StaticScene::StaticScene(const SceneGeometry& geometry, const Value* value) : geometry_(geometry) {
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
    const Value* solids = get(scene, "solids");
    if (!solids || !is_list(*solids)) fail("A scene needs a solids list");
    std::vector<Aabb> boxes;
    for (const auto& solid : items(*solids)) boxes.push_back(box_of(&solid));
    if (const Value* ladders = get(scene, "ladders"); ladders && is_truthy(*ladders))
        for (const auto& cell : items(*ladders)) ladders_.insert(cell_of(&cell));
    if (const Value* surfaces = get(scene, "surfaces"); surfaces && is_truthy(*surfaces))
        for (const auto& surface : items(*surfaces)) {
            double slip = scene_number(is_object(surface) ? get_or_null(fields(surface), "slipperiness") : kNull);
            if (!(0 < slip && slip <= 1)) fail("Invalid slipperiness");
            cell_of(get(fields(surface), "cell"));
        }
    check();
    // A message's solids are its input: validated here, collided with through the face table built from them.
    for (const Aabb& box : boxes)
        if (!contains_box(bounds_, box)) fail("Solid outside scene bounds");
}

// A prepared scene's solids were validated once, when its face table was built (build_scene_geometry).
StaticScene::StaticScene(const SceneGeometry& geometry, const CollisionScene& scene) : geometry_(geometry) {
    if (scene.version != 1 || scene.profile != "minecraft-1.8.9") fail("Expected scene version 1, minecraft-1.8.9");
    bounds_ = box_of(scene.bounds);
    step_height_ = f32(scene.step_height);
    if (scene.ladders) ladders_.insert(scene.ladders->begin(), scene.ladders->end());
    check();
}

void StaticScene::check() {
    if (step_height_ != 0. && step_height_ != kStepHeight) fail("stepHeight must be 0 or the widened float 0.6F");
    for (int axis = 0; axis < 3; ++axis)
        for (std::int64_t sign : {-1, 1})
            for (const Face& face : geometry_.faces(axis, sign)) faces_[direction(axis, sign)].push_back(&face);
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

bool StaticScene::inside(const Vector& p, const FaceLists& faces) const {
    const std::array<double, 4> at{p[0], p[2], p[0], p[2]};
    double nearest = -INFINITY;
    bool under = false;
    for (std::int64_t sign : {1, -1})  // tops first: an underside on the same plane wins (the point is in the block above)
        for (const Face* face : faces[direction(1, sign)]) {
            const double plane = face->plane;
            if (plane > p[1] || plane < nearest || !overlaps(*face, at)) continue;
            if (plane == p[1]) return false;
            nearest = plane;
            under = sign < 0;
        }
    return under;
}

bool StaticScene::occupied(const Aabb& point, const FaceLists& faces) const {
    check_bounds(point);
    return inside(center(point), faces);
}

Vector StaticScene::start(const Vector& p, const FaceLists& faces) const {
    if (!contains_box(bounds_, body(point_region(p)))) fail("Player starts outside scene bounds");
    if (inside(p, faces)) throw StartHasNoPlace("Player starts inside a solid");
    return p;
}

const Face* StaticScene::top_under(const Vector& p) const {
    for (const Face* face : faces_[direction(1, 1)]) {
        if (std::abs(face->plane - p[1]) > kReplayTolerance) continue;
        for (const Rect& r : face->cover)
            if (r[0] <= p[0] && p[0] <= r[2] && r[1] <= p[2] && p[2] <= r[3]) return face;
    }
    return nullptr;
}

double StaticScene::clip(Aabb& region, double value, int axis, const FaceLists& faces,
                         std::vector<Clip>* clips) const {
    if (value == 0) return value;
    const int u = kTangentAxes[axis][0], v = kTangentAxes[axis][1];
    const std::array<double, 4> tangent{region[u], region[v], region[u + 3], region[v + 3]};
    const double requested = value;
    const Face* hit = nullptr;
    // The faces meeting the move: facing against it, at or ahead of the region.
    for (const Face* face : faces[direction(axis, value > 0 ? -1 : 1)]) {
        const double plane = face->plane;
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
        region[axis] = region[axis + 3] = hit->plane;
        if (clips) clips->push_back({hit, axis, requested, value, center(region)});
    } else {
        region[axis] += value;
        region[axis + 3] += value;
    }
    return value;
}

Motion StaticScene::move(const Vector& point, const Vector& velocity, bool grounded, bool sneak,
                         const FaceLists& faces) const {
    const Aabb original = point_region(point);
    double x = velocity[0], y = velocity[1], z = velocity[2];
    double ex = x, ey = y, ez = z;
    if (grounded && sneak) {
        while (x != 0 && !occupied(offset(original, x, -1., 0.), faces)) ex = x = edge_step(x);
        while (z != 0 && !occupied(offset(original, 0., -1., z), faces)) ez = z = edge_step(z);
        while (x != 0 && z != 0 && !occupied(offset(original, x, -1., z), faces)) {
            ex = x = edge_step(x);
            ez = z = edge_step(z);
        }
    }
    check_bounds(sweep(original, x, y, z));
    std::vector<Clip> clips, triggers;
    Aabb moved = original;
    y = clip(moved, y, 1, faces, &clips);
    bool can_step = grounded || (ey != y && ey < 0);
    x = clip(moved, x, 0, faces, &clips);
    z = clip(moved, z, 2, faces, &clips);
    bool stepped = false;
    if (step_height_ > 0 && can_step && (ex != x || ez != z)) {
        check_bounds(sweep(original, ex, step_height_, ez));
        std::vector<Clip> clips_a, clips_b;
        // A rises from the region of the whole horizontal move, B from the start point.
        const NumBox* over = geometry_.lowest_over(original[1], original[1] + step_height_, {original[0], original[2]}, {original[0] + ex, original[2] + ez});
        Aabb a = original;
        a[1] = a[4] = over ? (*over)[1] : original[1] + step_height_;
        const double rise_a = a[1] - original[1];
        double ax = clip(a, ex, 0, faces, &clips_a);
        double az = clip(a, ez, 2, faces, &clips_a);
        Aabb b = original;
        double rise_b = clip(b, step_height_, 1, faces, nullptr);
        double bx = clip(b, ex, 0, faces, &clips_b);
        double bz = clip(b, ez, 2, faces, &clips_b);
        bool use_a = ax * ax + az * az > bx * bx + bz * bz;
        Aabb step_point = use_a ? a : b;
        double sx = use_a ? ax : bx, sz = use_a ? az : bz;
        std::vector<Clip>& step_clips = use_a ? clips_a : clips_b;
        double sy = clip(step_point, -(use_a ? rise_a : rise_b), 1, faces, &step_clips);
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

Vector vector_of(const Value& value) {  // the replay checks finiteness where it reads each vector
    if (!is_list(value) || items(value).size() != 3) fail("Expected X/Y/Z");
    Vector v{};
    for (int i = 0; i < 3; ++i) {
        const Value& item = items(value)[i];
        if (std::holds_alternative<bool>(item.data) || !numeric(item, v[i])) fail("Nonfinite scene check");
    }
    return v;
}

const Vector& finite(const Vector& v) {
    if (!std::isfinite(v[0]) || !std::isfinite(v[1]) || !std::isfinite(v[2])) fail("Nonfinite scene check");
    return v;
}

double num(const Value& value) {
    double out;
    if (!numeric(value, out)) fail("expected a number");
    return out;
}

// The contact's face of the table; null for a contact naming none (ladder geometry and legacy inputs carry boxes),
// which is matched by axis, direction and plane only.
const Face* face_of(const StaticScene& scene, const SceneContact& contact) {
    return contact.face ? scene.geometry().find_face(*contact.face) : nullptr;
}

// Ladder geometry has no face table: its contacts carry their blocks' collision boxes. The point at a clip is on such a
// contact when one of its boxes, expanded to player space, has its face toward the move on the contact's plane and
// strictly holds the point on that face's tangent axes (the blocks' own check: the clip met a member box or one
// coplanar with it that the player overlaps).
bool on_boxes(const SceneContact& contact, int axis, const Vector& at) {
    for (const Box& b : contact.boxes.value_or(std::vector<Box>{})) {
        const Aabb e{b[0] - kHalfWidth, b[1] - kBodyHeight, b[2] - kHalfWidth, b[3] + kHalfWidth, b[4], b[5] + kHalfWidth};
        bool holds = (contact.direction > 0 ? e[axis] : e[axis + 3]) == contact.plane;
        for (int t : kTangentAxes[axis]) holds = holds && e[t] < at[t] && at[t] < e[t + 3];
        if (holds) return true;
    }
    return false;
}

// Whether a horizontal clip that triggered the step was on the side along an edge of the case's face, at that edge:
// a case's existing "the step was triggered by one of its blocks", on faces.
bool triggered_by(const Face& face, const std::vector<Clip>& triggers) {
    for (const Clip& c : triggers) {
        if (c.axis == 1) continue;
        const std::int64_t sign = c.requested > 0 ? -1 : 1;  // the side's outward normal, against the move
        const double along = c.axis == 0 ? c.at[2] : c.at[0];
        for (const Edge& edge : face.edges) {
            if (edge.axis != c.axis || edge.sign != sign || along < edge.lo - kEdgeTolerance ||
                along > edge.hi + kEdgeTolerance)
                continue;
            for (const Face* side : edge.sides)
                if (side == c.face) return true;
        }
    }
    return false;
}

bool plans_step(const std::vector<const SceneContact*>& events) {
    return std::any_of(events.begin(), events.end(), [](const SceneContact* e) { return e->step.value_or(false) || e->movement_case; });
}

// A walk past a low corner whose X move meets the side before its Z move clears it: the step rises from the floor under
// the tick's start and comes down to that height again, at full speed. That is a tick on that floor like any other.
void forget_walked_past(Motion& hit) {
    if (!hit.stepped || hit.blocked_x || hit.blocked_z) return;
    const auto floor = std::find_if(hit.step_triggers.begin(), hit.step_triggers.end(), [&](const Clip& c) {
        return c.axis == 1 && c.requested < 0 && std::abs(hit.position[1] - c.at[1]) <= kReplayTolerance;
    });
    if (floor == hit.step_triggers.end()) return;
    hit.stepped = false;
    hit.clips = {*floor};
    hit.step_triggers.clear();
}

bool contact_mismatch(const StaticScene& scene, const std::vector<const SceneContact*>& events, double move_y,
                      const Motion& hit) {
    if (hit.stepped && !plans_step(events)) return true;
    if (!hit.stepped && hit.vertical && move_y > 0 &&
        std::none_of(events.begin(), events.end(), [](const SceneContact* e) { return e->axis == 1; }))
        return true;
    bool axis_x = false, axis_z = false;
    for (const SceneContact* e : events) {
        axis_x = axis_x || e->axis == 0;
        axis_z = axis_z || e->axis == 2;
    }
    if (hit.blocked_x != axis_x || hit.blocked_z != axis_z) return true;
    for (const SceneContact* e : events) {
        const SceneContact& event = *e;
        const auto axis = static_cast<int>(event.axis);
        const double plane = event.plane;
        const Face* face = face_of(scene, event);
        const bool supported = face && overlaps(*face, {hit.position[0], hit.position[2], hit.position[0], hit.position[2]});
        if (event.movement_case) {
            // Any side a move meets makes the game step, also a lower block's in front of the top. A normal step and a slab boost
            // are what they are by the top they end on, the other cases by the side they meet.
            const bool by_its_end = *event.movement_case == MovementCase::normal_step || *event.movement_case == MovementCase::slab_boost;
            if (!hit.stepped || (face && !(by_its_end ? supported : triggered_by(*face, hit.step_triggers))) || axis != 1 ||
                std::abs(hit.position[1] - plane) > kReplayTolerance)
                return true;
            continue;
        }
        if (event.step.value_or(false)) {
            if (!hit.stepped || axis != 1 || event.direction != -1 || (face && !supported) ||
                std::abs(hit.position[1] - plane) > kReplayTolerance)
                return true;
            continue;
        }
        const Clip* last = nullptr;
        for (const auto& c : hit.clips)
            if (c.axis == axis) last = &c;
        if (!last || last->requested == last->value || last->requested * static_cast<double>(event.direction) <= 0 ||
            std::abs(hit.position.at(axis) - plane) > kReplayTolerance)
            return true;
        if (face ? last->face != face : event.boxes && !on_boxes(event, axis, last->at)) return true;
    }
    return false;
}

SceneCheck failed(std::optional<std::int64_t> tick, SceneCheckReason reason) {
    SceneCheck out;
    out.tick = tick;
    out.reason = reason;
    return out;
}

// The top a move's own Y move clipped down onto, before any step; null when none.
const Face* landed_on(const Motion& hit) {
    for (const Clip& c : hit.stepped ? hit.step_triggers : hit.clips)
        if (c.axis == 1) return c.requested < 0 ? c.face : nullptr;
    return nullptr;
}

// The top a move ends on: its last downward Y clip (a step's own); null when none.
const Face* ended_on(const Motion& hit) {
    const Face* out = nullptr;
    for (const Clip& c : hit.clips)
        if (c.axis == 1 && c.requested < 0) out = c.face;
    return out;
}

// Both lists' faces of each direction, in table order (a direction's faces lie in one array).
FaceLists merged(const FaceLists& a, const FaceLists& b) {
    FaceLists out;
    for (std::size_t d = 0; d < out.size(); ++d)
        std::set_union(a[d].begin(), a[d].end(), b[d].begin(), b[d].end(), std::back_inserter(out[d]),
                       std::less<const Face*>());
    return out;
}

SceneCheck replay(const StaticScene& scene, const SceneCheckRequest& request, std::optional<double> seconds) {
    using Clock = std::chrono::steady_clock;
    const auto started = Clock::now();
    const std::size_t n = request.movement.size();
    if (request.positions.size() != n + 1 || request.expected_ground.size() != n + 1)
        fail("Scene check arrays have inconsistent lengths");
    std::map<std::int64_t, std::vector<const SceneContact*>> contacts;
    for (const SceneContact& c : request.contacts) {
        // A contact's face is where it touches: its axis, the side facing its move and its plane. A case's plane is its
        // feet height after the step instead (a grind's face is the low underside).
        if (const Face* face = face_of(scene, c); face && !c.movement_case)
            if (face->axis != c.axis || face->sign != -c.direction || std::abs(face->plane - c.plane) > kReplayTolerance)
                fail("Contact face does not match the scene");
        contacts[c.state].push_back(&c);
    }
    const std::vector<bool>& expected_ground = request.expected_ground;
    const std::optional<std::vector<bool>>& ladder = request.ladder_ticks;
    // Each tick collides with the reachable faces of the top the current flight left (docs/design/SCENE_SURFACES.md
    // #collision-on-faces): the top under a grounded start (one off a ladder must stand on a top), then each top a move
    // ends on. Without one (an airborne start, or since a ladder tick) a tick collides with every face.
    const SceneGeometry& geometry = scene.geometry();
    const Vector& first = finite(request.positions[0]);
    const Face* launch = expected_ground[0] ? scene.top_under(first) : nullptr;
    Vector point = scene.start(first, launch ? geometry.reachable(launch->name).reach_faces : scene.every_face());
    if (ladder && (ladder->size() != n + 1 || scene.ladder(request.positions[0]) != (*ladder)[0]))
        return failed(std::nullopt, SceneCheckReason::initial_ladder_membership);
    if (expected_ground[0] && !scene.ladder(point) && !launch) throw StartHasNoPlace("Scene check: no top under the start point");
    // Set while the flight leaves a pretend face (a retained-height step's, from its case contact): `launch` is then
    // that face and its table is the one from the retained height.
    std::optional<Launch> pretend;
    std::int64_t airborne = 0;  // moves since the last grounded state
    for (std::size_t t = 0; t < n; ++t) {
        if (seconds && std::chrono::duration<double>(Clock::now() - started).count() > *seconds)
            throw Timeout(Termination::deadline, "Scene check exceeded the budget");
        const Vector& move = request.movement[t];
        const bool sneaking = request.sneak && request.sneak->at(t);
        const auto tick = static_cast<std::int64_t>(t);
        if (scene.ladder(point)) {
            launch = nullptr;
            pretend.reset();
            if (std::abs(move[0]) > kCap || std::abs(move[2]) > kCap || move[1] < -.15 || (sneaking && move[1] < 0))
                return failed(tick, SceneCheckReason::ladder_cap_contract);
        }
        const FaceTable* table =
            launch ? &(pretend ? geometry.reachable(*pretend) : geometry.reachable(launch->name)) : nullptr;
        if (table && airborne >= table->flight)
            fail("Scene check: tick " + std::to_string(t) + " is past the reach of the flight from " + launch->name);
        Motion hit;
        try {
            hit = scene.move(point, finite(move), expected_ground[t], sneaking,
                             table ? table->reach_faces : scene.every_face());
            // A move landing on another top may step up from it in the same move (an air step): its feet rise at most
            // a step above the landing tick's start, which that top's reachable faces cover with the launch face's.
            if (const Face* lower = table ? landed_on(hit) : nullptr; lower && lower != launch)
                hit = scene.move(point, move, expected_ground[t], sneaking,
                                 merged(table->reach_faces, geometry.reachable(lower->name).reach_faces));
        } catch (const std::invalid_argument& error) {
            SceneCheck out = failed(tick, SceneCheckReason::scene_query);
            out.message = error.what();
            return out;
        }
        static const std::vector<const SceneContact*> kEmpty;
        const auto found = contacts.find(tick + 1);
        const std::vector<const SceneContact*>& events = found == contacts.end() ? kEmpty : found->second;
        if (!plans_step(events)) forget_walked_past(hit);
        const Vector& expected = finite(request.positions[t + 1]);
        const Vector& position = hit.position;
        double error = std::max({std::abs(position[0] - expected[0]), std::abs(position[1] - expected[1]),
                                 std::abs(position[2] - expected[2])});
        bool occupancy = ladder && scene.ladder(position) != (*ladder)[t + 1];
        double velocity_error = 0.;
        if (request.velocities) {
            const Vector& target = finite(request.velocities->at(t + 1));
            const double f = request.friction.value().at(t);
            velocity_error = std::max({std::abs(hit.velocity[0] * f - target[0]),
                                       std::abs((hit.velocity[1] - kGravity) * kYDrag - target[1]),
                                       std::abs(hit.velocity[2] * f - target[2])});
        }
        bool mismatch = contact_mismatch(scene, events, move[1], hit);
        bool ground_differs = hit.on_ground != expected_ground[t + 1];
        if (mismatch || occupancy || velocity_error > kReplayTolerance || error > kReplayTolerance || ground_differs) {
            const std::vector<Clip>& diagnostics = hit.stepped ? hit.step_triggers : hit.clips;
            std::map<int, std::size_t> last;
            for (std::size_t i = 0; i < diagnostics.size(); ++i) last[diagnostics[i].axis] = i;
            SceneCheck out =
                failed(tick, hit.stepped ? SceneCheckReason::unplanned_step : SceneCheckReason::scene_collision);
            std::vector<SceneClip>& clips = out.clips.emplace();
            for (std::size_t i = 0; i < diagnostics.size(); ++i) {
                const Clip& c = diagnostics[i];
                if (i != last[c.axis] || (hit.stepped && c.axis == 1)) continue;
                // A planned wall hit is no obstacle, whatever else went wrong on its tick.
                if (c.axis != 1 && found != contacts.end() &&
                    std::any_of(found->second.begin(), found->second.end(), [&](const SceneContact* e) { return e->axis == c.axis && face_of(scene, *e) == c.face; }))
                    continue;
                if (c.axis == 1 && std::abs(position[1] - expected[1]) <= kReplayTolerance && !ground_differs) continue;
                const std::size_t rectangle =
                    cover_rectangle(*c.face, c.at[kTangentAxes[c.axis][0]], c.at[kTangentAxes[c.axis][1]]);
                clips.push_back({c.face->name, static_cast<std::int64_t>(rectangle), c.axis,
                                 c.requested > 0 ? 1 : -1, c.at});
            }
            // Up from a floor the player was to have left, over the planned wall: that floor is what is in the way.
            if (hit.stepped && clips.empty() && !expected_ground[t + 1])
                if (const auto floor = last.find(1); floor != last.end() && diagnostics[floor->second].requested < 0) {
                    const Clip& c = diagnostics[floor->second];
                    const std::size_t rectangle = cover_rectangle(*c.face, c.at[kTangentAxes[1][0]], c.at[kTangentAxes[1][1]]);
                    clips.push_back({c.face->name, static_cast<std::int64_t>(rectangle), 1, -1, c.at});
                }
            out.position_error = error;
            out.contact_mismatch = mismatch;
            out.occupancy_mismatch = occupancy;
            out.velocity_error = velocity_error;
            out.actual_position = position;
            return out;
        }
        point = hit.position;
        if (hit.on_ground) {
            airborne = 0;
            pretend.reset();
            if (found != contacts.end())
                for (const SceneContact* c : found->second)
                    if (c->movement_case)
                        if (std::optional<Launch> left =
                                retained_launch(*c->movement_case, c->face, c->lower_face, c->plane))
                            pretend = left;
            if (pretend) launch = &geometry.face(pretend->face);
            else if (const Face* top = ended_on(hit)) launch = top;
        } else {
            ++airborne;
        }
    }
    SceneCheck out;
    out.feasible = true;
    out.ticks = static_cast<std::int64_t>(n);
    return out;
}

}  // namespace

SceneCheck check_scene(const SceneGeometry& geometry, const CollisionScene& scene, const SceneCheckRequest& request,
                       std::optional<double> seconds) {
    return replay(StaticScene(geometry, scene), request, seconds);
}

Value to_value(const SceneCheck& check) { return codec::encode(check); }

Value check_scene(const SceneGeometry& geometry, const Value& request_value, std::optional<double> seconds) {
    const Object& message = fields(request_value);
    const StaticScene scene(geometry, get(message, "scene"));
    const Value* positions = get(message, "positions");
    const Value* movement = get(message, "movement");
    const Value* ground = get(message, "expectedGround");
    if (!movement || !is_list(*movement) || !positions || !is_list(*positions) || !ground || !is_list(*ground))
        fail("Scene check needs positions, movement and expectedGround");
    if (items(*positions).size() != items(*movement).size() + 1 || items(*ground).size() != items(*movement).size() + 1)
        fail("Scene check arrays have inconsistent lengths");
    SceneCheckRequest request;
    const auto vectors = [](const Array& values) {
        std::vector<Vector> out;
        for (const Value& v : values) out.push_back(vector_of(v));
        return out;
    };
    const auto flags = [](const Array& values) {
        std::vector<bool> out;
        for (const Value& v : values) out.push_back(is_truthy(v));
        return out;
    };
    const auto listed = [&](const char* key) -> const Array* {
        const Value* value = get(message, key);
        return value && !is_null(*value) ? &items(*value) : nullptr;
    };
    request.positions = vectors(items(*positions));
    request.movement = vectors(items(*movement));
    request.expected_ground = flags(items(*ground));
    if (const Array* sneak = listed("sneak")) request.sneak = flags(*sneak);
    if (const Array* ladder = listed("ladderTicks")) request.ladder_ticks = flags(*ladder);
    if (const Array* velocities = listed("velocities")) request.velocities = vectors(*velocities);
    if (const Array* friction = listed("friction")) {
        request.friction.emplace();
        for (const Value& f : *friction) request.friction->push_back(num(f));
    }
    if (const Value* events = get(message, "contacts"); events && is_truthy(*events))
        request.contacts = codec::from_value<std::vector<SceneContact>>(*events, "contacts");
    return to_value(replay(scene, request, seconds));
}

}  // namespace pkc
