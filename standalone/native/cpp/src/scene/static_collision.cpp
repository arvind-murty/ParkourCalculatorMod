// Finite-scene collision replay: one sweep per tick, Y then X then Z clipping in solid order, sneak edge reduction, the
// two step-up alternatives and ladder carry, all in doubles.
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
#include "records.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

const double kHalfWidth = f32(0.6) / 2;  // half the player's width
const double kBodyHeight = f32(1.8);     // the player's height
constexpr double kReplayTolerance = 1e-4;  // the slack of a replay comparison
const char* const kSceneFields[] = {"version", "profile", "bounds", "solids", "ladders", "surfaces", "stepHeight",
                                    "metadata"};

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

Aabb box_of(const Box& box) { return checked_box({box[0].value, box[1].value, box[2].value, box[3].value,
                                                  box[4].value, box[5].value}); }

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

Aabb offset(const Aabb& b, double x, double y, double z) {
    return {b[0] + x, b[1] + y, b[2] + z, b[3] + x, b[4] + y, b[5] + z};
}

// Clamp to <= 0 / >= 0 while preserving 0 on ties.
double lower(double v) { return v < 0. ? v : 0.; }
double upper(double v) { return v > 0. ? v : 0.; }

Aabb sweep(const Aabb& b, double x, double y, double z) {
    return {b[0] + lower(x), b[1] + lower(y), b[2] + lower(z), b[3] + upper(x), b[4] + upper(y), b[5] + upper(z)};
}

Vector center(const Aabb& b) { return {(b[0] + b[3]) / 2, b[1], (b[2] + b[5]) / 2}; }

double clip(const std::vector<Aabb>& obstacles, const Aabb& body, double value, int axis, std::vector<Clip>* clips) {
    int first = (axis + 1) % 3, second = (axis + 2) % 3;
    for (const auto& obstacle : obstacles) {
        if (body[first + 3] <= obstacle[first] || body[first] >= obstacle[first + 3] ||
            body[second + 3] <= obstacle[second] || body[second] >= obstacle[second + 3])
            continue;
        double requested = value;
        if (value > 0 && body[axis + 3] <= obstacle[axis]) {
            double gap = obstacle[axis] - body[axis + 3];
            if (gap < value) value = gap;
        } else if (value < 0 && body[axis] >= obstacle[axis + 3]) {
            double gap = obstacle[axis + 3] - body[axis];
            if (gap > value) value = gap;
        }
        if (clips && value != requested) clips->push_back({obstacle, axis, requested, value});
    }
    return value;
}

double edge_step(double value) {
    if (-0.05 <= value && value < 0.05) return 0.;
    return value > 0 ? value - 0.05 : value + 0.05;
}

}  // namespace

StaticScene::StaticScene(const Value* value) {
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
    for (const auto& solid : items(*solids)) solids_.push_back(box_of(&solid));
    if (const Value* ladders = get(scene, "ladders"); ladders && is_truthy(*ladders))
        for (const auto& cell : items(*ladders)) ladders_.insert(cell_of(&cell));
    if (const Value* surfaces = get(scene, "surfaces"); surfaces && is_truthy(*surfaces))
        for (const auto& surface : items(*surfaces)) {
            double slip = scene_number(is_object(surface) ? get_or_null(fields(surface), "slipperiness") : kNull);
            if (!(0 < slip && slip <= 1)) fail("Invalid slipperiness");
            cell_of(get(fields(surface), "cell"));
        }
    check();
}

StaticScene::StaticScene(const CollisionScene& scene) {
    if (scene.version != 1 || scene.profile != "minecraft-1.8.9") fail("Expected scene version 1, minecraft-1.8.9");
    bounds_ = box_of(scene.bounds);
    step_height_ = f32(scene.step_height.value);
    for (const Box& solid : scene.solids) solids_.push_back(box_of(solid));
    if (scene.ladders) ladders_.insert(scene.ladders->begin(), scene.ladders->end());
    check();
}

void StaticScene::check() {
    if (step_height_ != 0. && step_height_ != kStepHeight) fail("stepHeight must be 0 or the widened float 0.6F");
    for (const Aabb& box : solids_)
        if (!contains_box(bounds_, box)) fail("Solid outside scene bounds");
    solid_set_.insert(solids_.begin(), solids_.end());
}

bool StaticScene::ladder(const Vector& position) const {
    if (ladders_.empty()) return false;
    return ladders_.count({static_cast<std::int64_t>(std::floor(position[0])),
                           static_cast<std::int64_t>(std::floor(position[1])),
                           static_cast<std::int64_t>(std::floor(position[2]))}) > 0;
}

std::vector<Aabb> StaticScene::collisions(const Aabb& area) const {
    if (!contains_box(bounds_, area)) fail("Replay collision query leaves the supplied scene bounds");
    std::vector<Aabb> found;
    for (const auto& s : solids_)
        if (s[0] < area[3] && s[3] > area[0] && s[1] < area[4] && s[4] > area[1] && s[2] < area[5] &&
            s[5] > area[2])
            found.push_back(s);
    return found;
}

Aabb StaticScene::start_box(const Vector& p) const {
    Aabb box{p[0] - kHalfWidth, p[1], p[2] - kHalfWidth, p[0] + kHalfWidth, p[1] + kBodyHeight, p[2] + kHalfWidth};
    if (!contains_box(bounds_, box)) fail("Player starts outside scene bounds");
    if (!collisions(box).empty()) fail("Player starts inside a solid");
    return box;
}

const Aabb* StaticScene::member(const Box& box) const {
    auto found = solid_set_.find({box[0].value, box[1].value, box[2].value, box[3].value, box[4].value, box[5].value});
    return found == solid_set_.end() ? nullptr : &*found;
}

Motion StaticScene::move(const Aabb& original, const Vector& velocity, bool grounded, bool sneak) const {
    double x = velocity[0], y = velocity[1], z = velocity[2];
    double ex = x, ey = y, ez = z;
    if (grounded && sneak) {
        while (x != 0 && collisions(offset(original, x, -1., 0.)).empty()) ex = x = edge_step(x);
        while (z != 0 && collisions(offset(original, 0., -1., z)).empty()) ez = z = edge_step(z);
        while (x != 0 && z != 0 && collisions(offset(original, x, -1., z)).empty()) {
            ex = x = edge_step(x);
            ez = z = edge_step(z);
        }
    }
    std::vector<Aabb> obstacles = collisions(sweep(original, x, y, z));
    std::vector<Clip> clips, triggers;
    y = clip(obstacles, original, y, 1, &clips);
    Aabb moved = offset(original, 0., y, 0.);
    bool can_step = grounded || (ey != y && ey < 0);
    x = clip(obstacles, moved, x, 0, &clips);
    moved = offset(moved, x, 0., 0.);
    z = clip(obstacles, moved, z, 2, &clips);
    moved = offset(moved, 0., 0., z);
    bool stepped = false;
    if (step_height_ > 0 && can_step && (ex != x || ez != z)) {
        std::vector<Aabb> steps = collisions(sweep(original, ex, step_height_, ez));
        std::vector<Clip> clips_a, clips_b;
        double rise_a = clip(steps, sweep(original, ex, 0., ez), step_height_, 1, nullptr);
        Aabb a = offset(original, 0., rise_a, 0.);
        double ax = clip(steps, a, ex, 0, &clips_a);
        a = offset(a, ax, 0., 0.);
        double az = clip(steps, a, ez, 2, &clips_a);
        a = offset(a, 0., 0., az);
        double rise_b = clip(steps, original, step_height_, 1, nullptr);
        Aabb b = offset(original, 0., rise_b, 0.);
        double bx = clip(steps, b, ex, 0, &clips_b);
        b = offset(b, bx, 0., 0.);
        double bz = clip(steps, b, ez, 2, &clips_b);
        b = offset(b, 0., 0., bz);
        bool use_a = ax * ax + az * az > bx * bx + bz * bz;
        Aabb step_box = use_a ? a : b;
        double sx = use_a ? ax : bx, sz = use_a ? az : bz;
        std::vector<Clip>& step_clips = use_a ? clips_a : clips_b;
        double sy = clip(steps, step_box, -(use_a ? rise_a : rise_b), 1, &step_clips);
        step_box = offset(step_box, 0., sy, 0.);
        if (x * x + z * z < sx * sx + sz * sz) {
            moved = step_box;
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
    return {moved, center(moved), carry, vertical && ey < 0, blocked_x, blocked_z, vertical, stepped,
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

bool same_face(const Aabb& box, const SceneContact& contact, const Aabb& expected, const Aabb& before,
               const Motion& hit) {
    const auto axis = static_cast<int>(contact.axis);
    const double direction = static_cast<double>(contact.direction), plane = contact.plane.value;
    double width = axis == 1 ? kBodyHeight : kHalfWidth;
    double lo = axis == 0 ? box[0] : axis == 2 ? box[2] : box[1];
    double hi = axis == 0 ? box[3] : axis == 2 ? box[5] : box[4];
    double actual = direction > 0 ? lo - width : hi + (axis == 1 ? 0 : width);
    double x = axis == 2 ? hit.position[0] : (before[0] + before[3]) / 2;
    double y = hit.position[1];
    double z = (before[2] + before[5]) / 2;
    double expected_plane =
        direction > 0 ? expected.at(axis) - width : expected.at(axis + 3) + (axis == 1 ? 0 : width);
    bool overlap_x = x + kHalfWidth > expected[0] && x - kHalfWidth < expected[3];
    bool overlap_y = y + kBodyHeight > expected[1] && y < expected[4];
    bool overlap_z = z + kHalfWidth > expected[2] && z - kHalfWidth < expected[5];
    return actual == plane && expected_plane == plane &&
           (axis == 0 ? overlap_y && overlap_z : axis == 2 ? overlap_x && overlap_y : overlap_x && overlap_z);
}

bool matches_face(const StaticScene& scene, const Aabb& box, const SceneContact& contact, const Aabb& before,
                  const Motion& hit) {
    for (const Box& listed : contact.boxes) {
        const Aabb* m = scene.member(listed);
        if (m && (*m == box || same_face(box, contact, *m, before, hit))) return true;
    }
    return false;
}

bool contact_mismatch(const StaticScene& scene, const std::vector<const SceneContact*>& events, double move_y,
                      const Aabb& before, const Motion& hit) {
    if (hit.stepped && std::none_of(events.begin(), events.end(), [](const SceneContact* e) {
            return e->step.value_or(false) || e->movement_case;
        }))
        return true;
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
        const double plane = event.plane.value;
        if (event.movement_case) {
            bool trigger = false;
            for (const Box& listed : event.boxes)
                if (const Aabb* m = scene.member(listed))
                    for (const auto& c : hit.step_triggers) trigger = trigger || (c.axis != 1 && c.obstacle == *m);
            if (!hit.stepped || !trigger || axis != 1 || std::abs(hit.position[1] - plane) > kReplayTolerance)
                return true;
            continue;
        }
        if (event.step.value_or(false)) {
            const Aabb& box = hit.box;
            bool supported = false;
            for (const Box& listed : event.boxes) {
                const Aabb* m = scene.member(listed);
                supported = supported || (m && (*m)[4] == plane && box[3] > (*m)[0] && box[0] < (*m)[3] &&
                                          box[5] > (*m)[2] && box[2] < (*m)[5]);
            }
            if (!hit.stepped || axis != 1 || event.direction != -1 || !supported ||
                std::abs(hit.position[1] - plane) > kReplayTolerance)
                return true;
            continue;
        }
        const Clip* last = nullptr;
        for (const auto& c : hit.clips)
            if (c.axis == axis) last = &c;
        if (!last || last->requested == last->value || last->requested * static_cast<double>(event.direction) <= 0 ||
            std::abs(hit.position.at(axis) - plane) > kReplayTolerance ||
            !matches_face(scene, last->obstacle, event, before, hit))
            return true;
    }
    return false;
}

Box box_value(const Aabb& box) {
    Box out;
    for (int i = 0; i < 6; ++i) out[i] = Num{box[i], false};
    return out;
}

SceneCheck failed(std::optional<std::int64_t> tick, SceneCheckReason reason) {
    SceneCheck out;
    out.tick = tick;
    out.reason = reason;
    return out;
}

SceneCheck replay(const StaticScene& scene, const SceneCheckRequest& request, std::optional<double> seconds) {
    using Clock = std::chrono::steady_clock;
    const auto started = Clock::now();
    const std::size_t n = request.movement.size();
    if (request.positions.size() != n + 1 || request.expected_ground.size() != n + 1)
        fail("Scene check arrays have inconsistent lengths");
    std::map<std::int64_t, std::vector<const SceneContact*>> contacts;
    for (const SceneContact& c : request.contacts) contacts[c.state].push_back(&c);
    const std::vector<bool>& expected_ground = request.expected_ground;
    const std::optional<std::vector<bool>>& ladder = request.ladder_ticks;
    Aabb body = scene.start_box(finite(request.positions[0]));
    if (ladder && (ladder->size() != n + 1 || scene.ladder(request.positions[0]) != (*ladder)[0]))
        return failed(std::nullopt, SceneCheckReason::initial_ladder_membership);
    for (std::size_t t = 0; t < n; ++t) {
        if (seconds && std::chrono::duration<double>(Clock::now() - started).count() > *seconds)
            throw Timeout(Termination::deadline, "Scene check exceeded the budget");
        const Vector& move = request.movement[t];
        const bool sneaking = request.sneak && request.sneak->at(t);
        const auto tick = static_cast<std::int64_t>(t);
        if (scene.ladder(center(body))) {
            if (std::abs(move[0]) > kCap || std::abs(move[2]) > kCap || move[1] < -.15 || (sneaking && move[1] < 0))
                return failed(tick, SceneCheckReason::ladder_cap_contract);
        }
        Motion hit;
        try {
            hit = scene.move(body, finite(move), expected_ground[t], sneaking);
        } catch (const std::invalid_argument& error) {
            SceneCheck out = failed(tick, SceneCheckReason::scene_query);
            out.message = error.what();
            return out;
        }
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
        static const std::vector<const SceneContact*> kEmpty;
        auto found = contacts.find(tick + 1);
        bool mismatch = contact_mismatch(scene, found == contacts.end() ? kEmpty : found->second, move[1], body, hit);
        bool ground_differs = hit.on_ground != expected_ground[t + 1];
        if (mismatch || occupancy || velocity_error > kReplayTolerance || error > kReplayTolerance || ground_differs) {
            const std::vector<Clip>& diagnostics = hit.stepped ? hit.step_triggers : hit.clips;
            std::map<int, std::size_t> last;
            for (std::size_t i = 0; i < diagnostics.size(); ++i) last[diagnostics[i].axis] = i;
            SceneCheck out =
                failed(tick, hit.stepped ? SceneCheckReason::unplanned_step : SceneCheckReason::scene_collision);
            std::vector<SceneClip>& clips = out.clips.emplace();
            for (std::size_t i = 0; i < diagnostics.size(); ++i) {
                int axis = diagnostics[i].axis;
                if (i != last[axis] || (hit.stepped && axis == 1)) continue;
                if (axis == 1 && std::abs(position[1] - expected[1]) <= kReplayTolerance && !ground_differs) continue;
                clips.push_back({box_value(diagnostics[i].obstacle), axis});
            }
            out.position_error = Num{error, false};
            out.contact_mismatch = mismatch;
            out.occupancy_mismatch = occupancy;
            out.velocity_error = Num{velocity_error, false};
            out.actual_position = {Num{position[0], false}, Num{position[1], false}, Num{position[2], false}};
            return out;
        }
        body = hit.box;
    }
    SceneCheck out;
    out.feasible = true;
    out.ticks = static_cast<std::int64_t>(n);
    return out;
}

}  // namespace

SceneCheck check_scene(const CollisionScene& scene, const SceneCheckRequest& request, std::optional<double> seconds) {
    return replay(StaticScene(scene), request, seconds);
}

Value to_value(const SceneCheck& check) { return codec::encode(check); }

Value check_scene(const Value& request_value, std::optional<double> seconds) {
    const Object& message = fields(request_value);
    const StaticScene scene(get(message, "scene"));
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
