// The anchor policy's program readers.
#include "pkc/search/anchors/policy.hpp"
#include "policy_internal.hpp"

#include <algorithm>
#include <cmath>
#include <tuple>

#include "../../angles.hpp"
#include "../../schema.hpp"
#include "pkc/canonical.hpp"
#include "pkc/search/comparison.hpp"

namespace pkc {
namespace {

std::vector<double> key_of(const Box& box) {
    std::vector<double> out;
    for (const Num& n : box) out.push_back(n.value);
    return out;
}

std::vector<double> key_of(const Value& box) {
    std::vector<double> out;
    for (const auto& n : items(box)) out.push_back(num(n).value);
    return out;
}

std::string joined(const std::set<std::string>& names) {
    std::string out;
    for (const auto& n : names) out += (out.empty() ? "" : "+") + n;
    return out;
}

const std::set<std::string> kFeetCases{"normal_step", "slab_boost", "blip", "blip_up", "corner_jump_cancel",
                                       "corner_blip", "corner_blip_up"};
const std::set<std::string> kAdvantageCases{"grind", "slab_boost", "corner_jump_cancel"};

// A top face's cover as flat boxes [x0, plane, z0, x1, plane, z1] (player space).
Array cover_boxes(const Face& top) {
    Array out;
    for (const Value& r : top.cover) {
        const Array& c = items(r);
        out.push_back(array({c[0], top.plane, c[1], c[2], top.plane, c[3]}));
    }
    return out;
}

// The bounding box of a top face's cover, as a flat box.
Value cover_bounds(const Face& top) {
    const Array boxes = cover_boxes(top);
    Array out = items(boxes.at(0));
    for (const Value& b : boxes)
        for (std::size_t k = 0; k < 3; ++k) {
            if (num(items(b)[k]).value < num(out[k]).value) out[k] = items(b)[k];
            if (num(items(b)[k + 3]).value > num(out[k + 3]).value) out[k + 3] = items(b)[k + 3];
        }
    return array(std::move(out));
}

}  // namespace

AnchorScene::AnchorScene(Value scene)
    : scene_(std::move(scene)),
      geometry_(scene_geometry(scene_)) {
    const Array& solids = items(at(fields(at(fields(scene_), "collisionScene")), "solids"));
    for (const auto& b : items(at(fields(scene_), "blocks"))) {
        const Object& block = fields(b);
        box_owner_[key_of(solids.at(as_int(at(block, "solidIndex"))))] = as_text(at(block, "id"));
    }
}

std::vector<Visit> AnchorScene::visits(const Program& program) const {
    const Profile& profile = program.profile;
    std::vector<std::tuple<std::int64_t, int, std::string, std::string>> events;  // (tick, kind, tie-break, face)
    for (const auto& e : profile.contact_events)
        if (e.axis == "Y" && e.direction == -1 && e.face) events.emplace_back(e.offset, 0, digest(to_value(e)), *e.face);
    for (const auto& e : profile.case_events) {
        const std::int64_t t = e.input + 1;
        if (e.lower_face) events.emplace_back(e.input, 1, *e.lower_face, *e.lower_face);
        if (!e.face || !profile.grounded.at(t)) continue;
        // A case visits its face when the feet end on it: a top at the feet' height (never a grind's underside).
        const Face& f = geometry_.face(*e.face);
        if (f.axis == 1 && f.sign > 0 && std::fabs(profile.position.at(t).value - num(f.plane).value) <= 1e-7)
            events.emplace_back(e.input, 2, digest(to_value(e)), *e.face);
    }
    std::stable_sort(events.begin(), events.end(), [](const auto& a, const auto& b) {
        return std::tie(std::get<0>(a), std::get<1>(a), std::get<2>(a)) <
               std::tie(std::get<0>(b), std::get<1>(b), std::get<2>(b));
    });
    std::vector<Visit> result{{0, geometry_.start_face(scene_).name}};
    for (const auto& [tick, _, __, name] : events) result.emplace_back(tick + 1, name);
    if (program.terminal_support.value) result.emplace_back(profile.duration, *program.terminal_support.value);
    return result;
}

std::optional<Visit> AnchorScene::launch(const Program& program, std::optional<std::int64_t> begin,
                                         std::optional<std::int64_t> end) const {
    std::optional<Visit> last;
    for (auto& v : visits(program))
        if (!begin || v.first <= *begin) last = v;
    const auto& ladder = program.profile.ladder_ticks;
    const std::size_t stop = end ? std::min<std::size_t>(ladder.size(), *end + 1) : ladder.size();
    for (std::size_t t = last->first; t < stop; ++t)
        if (ladder[t]) return std::nullopt;
    return last;
}

std::vector<Visit> AnchorScene::feet_touches(const Program& program) const {
    std::vector<Visit> result;
    for (const auto& e : program.profile.case_events) {
        if (!kFeetCases.count(e.movement_case)) continue;
        if (e.face) result.emplace_back(e.input + 1, *e.face);
        if (e.lower_face) result.emplace_back(e.input + 1, *e.lower_face);
    }
    std::sort(result.begin(), result.end());
    return result;
}

VisitState AnchorScene::visit_state(const Program& program) const {
    VisitState state;
    std::vector<Visit> touches = feet_touches(program);
    const std::vector<Visit> arrivals = visits(program);
    const std::set<Visit> visited(arrivals.begin(), arrivals.end());
    std::set<std::string> departed;
    std::size_t next = 0;
    auto touch_until = [&](std::optional<std::int64_t> tick) {
        while (next < touches.size() && (!tick || touches[next].first < *tick)) {
            const Visit& touch = touches[next++];
            if (departed.count(touch.second) && !visited.count(touch)) state.valid = false;
        }
    };
    for (const auto& [tick, name] : arrivals) {
        touch_until(tick);
        if (state.current == name) continue;
        if (departed.count(name)) state.valid = false;
        if (state.current) departed.insert(*state.current);
        state.current = name;
    }
    touch_until(std::nullopt);
    state.departed.assign(departed.begin(), departed.end());
    return state;
}

Audit AnchorScene::audit(const Program& program, const std::vector<std::string>& anchors,
                         std::optional<std::int64_t> reached) const {
    Audit result;
    result.visits = visit_state(program);
    std::vector<std::string> required;
    for (const auto& a : anchors) required.push_back(a);
    std::size_t index = 0;
    for (const auto& [tick, name] : visits(program))
        if (std::find(required.begin() + static_cast<std::ptrdiff_t>(std::min(index, required.size())), required.end(),
                      name) != required.end()) {
            if (name != required[index]) {
                result.reason = "required_anchor_order";
                break;
            }
            result.ticks.push_back(tick);
            ++index;
        }
    if (!result.visits.valid) {
        result.reason = "departed_owner_return";
    } else if (!result.reason && reached && static_cast<std::int64_t>(index) < *reached) {
        result.reason = "missing_prior_anchor";
    }
    result.reached = static_cast<std::int64_t>(index);
    return result;
}

std::string AnchorScene::next_anchor(const Program& program, const std::vector<std::string>& anchors,
                                     const std::string& task) const {
    const std::size_t reached = static_cast<std::size_t>(audit(program, anchors).reached);
    return reached < anchors.size() ? anchors[reached] : task;
}

std::set<std::pair<std::string, std::optional<std::string>>> AnchorScene::advantageous_targets(
    const Program& base, const Program& child, const std::string& next_owner) const {
    const Profile& p = child.profile;
    const std::int64_t start = base.profile.duration;
    auto owners = [&](const std::vector<Box>& boxes) {
        std::set<std::string> names;
        for (const auto& b : boxes)
            if (auto o = box_owner_.find(key_of(b)); o != box_owner_.end()) names.insert(o->second);
        return joined(names);
    };
    std::set<std::pair<std::string, std::optional<std::string>>> keys;
    if (p.grounded.back() && child.terminal_support.value && *child.terminal_support.value == next_owner)
        keys.emplace("anchor", next_owner);
    if (!p.jump.at(start)) return keys;
    for (const auto& e : p.contact_events)
        if (e.role == "ceiling" && e.offset >= start) keys.emplace("ceiling", owners(e.boxes.value()));
    for (const auto& e : p.case_events)
        if (kAdvantageCases.count(e.movement_case) && e.input >= start)
            keys.emplace(e.movement_case, e.movement_case == "grind" ? std::optional<std::string>(owners(e.boxes)) : e.face);
    return keys;
}

Value AnchorScene::transfer_structure(const Program& program, std::int64_t start, const std::string& source,
                                      const std::string& target, bool complete, bool until_arrival) const {
    const Profile& p = program.profile;
    const std::int64_t n = p.duration;
    std::vector<std::int64_t> launches;
    for (std::int64_t t = start; t < n; ++t)
        if (p.grounded[t] && p.jump[t]) launches.push_back(t);
    std::vector<Visit> contacts;
    for (auto& v : visits(program))
        if (start < v.first && v.first <= n) contacts.push_back(v);
    std::optional<std::int64_t> arrival;
    for (const auto& [t, name] : contacts)
        if (name == target && (!arrival || t < *arrival)) arrival = t;
    auto filtered = [](auto values, auto&& keep) {
        values.erase(std::remove_if(values.begin(), values.end(), [&](const auto& v) { return !keep(v); }), values.end());
        return values;
    };
    if (until_arrival && arrival) {
        contacts = filtered(contacts, [&](const Visit& v) { return v.first <= *arrival; });
        launches = filtered(launches, [&](std::int64_t t) { return t < *arrival; });
    }
    std::int64_t boundary = start;
    for (const auto& [t, name] : contacts)
        if (name == source && (!arrival || t < *arrival)) boundary = std::max(boundary, t);
    const auto preparation = filtered(launches, [&](std::int64_t t) { return t < boundary; });
    const auto transfer = filtered(launches, [&](std::int64_t t) { return t >= boundary && (!arrival || t < *arrival); });
    std::vector<std::int64_t> stepping;
    for (const auto& e : p.case_events)
        if ((e.type == "stepping" || kFeetCases.count(e.movement_case)) && boundary <= e.input && (!arrival || e.input < *arrival))
            stepping.push_back(e.input);
    std::optional<std::string> reason;
    if (std::any_of(contacts.begin(), contacts.end(), [&](const Visit& v) { return v.second != source && v.second != target; })) {
        reason = "intermediate_support_between_anchors";
    } else if (arrival && std::any_of(contacts.begin(), contacts.end(),
                                      [&](const Visit& v) { return v.first > *arrival && v.second == source; })) {
        reason = "return_after_target_arrival";
    } else if (arrival && std::any_of(launches.begin(), launches.end(), [&](std::int64_t t) { return t >= *arrival; })) {
        reason = "jump_after_target_arrival";
    } else if (transfer.size() > 1) {
        reason = "multiple_transfer_impulses";
    } else if (arrival && !stepping.empty()) {
        reason = "stepping_during_hard_transfer";
    } else if (complete && (!arrival || transfer.size() != 1)) {
        reason = "missing_transfer_jump";
    }
    auto ints = [](const std::vector<std::int64_t>& v) {
        Array out;
        for (auto x : v) out.push_back(integer_value(x));
        return array(std::move(out));
    };
    return object({{"version", integer_value(kHardJumpPolicyVersion)},
                   {"valid", boolean(!reason)},
                   {"reason", reason ? text(*reason) : Value{nullptr}},
                   {"source", text(source)},
                   {"target", text(target)},
                   {"spanStart", integer_value(start)},
                   {"preparationThrough", integer_value(boundary)},
                   {"preparationJumps", ints(preparation)},
                   {"transferJumps", ints(transfer)},
                   {"arrival", arrival ? integer_value(*arrival) : Value{nullptr}},
                   {"transferSteppingInputs", ints(stepping)},
                   {"assumption", text("hard_transfer_without_stepping")}});
}

bool AnchorScene::within_caps(const Object& request, const Program& program) const {
    const Profile& p = program.profile;
    std::int64_t jumps = 0, runs = 0;
    for (std::int64_t t = 0; t < p.duration; ++t) {
        if (p.grounded[t] && p.jump[t]) ++jumps;
        else if (p.grounded[t]) ++runs;
    }
    if (const Value* cap = get(request, "maxJumps"); cap && jumps > num(*cap).value) return false;
    if (const Value* cap = get(request, "maxTotalRunTicks"); cap && runs > num(*cap).value) return false;
    if (const Value* cap = get(request, "maxRunTicksPerJump")) {
        std::int64_t run = 0;
        for (std::int64_t t = 0; t < p.duration; ++t) {
            run = p.grounded[t] && !p.jump[t] ? run + 1 : 0;
            if (run > num(*cap).value) return false;
        }
    }
    return true;
}

Value AnchorScene::decision_point(const Program& program, const Value& guides) const {
    const std::string name = visits(program).back().second;
    const Array& names = items(at(fields(guides), "anchors"));
    for (std::size_t k = 0; k < names.size(); ++k)
        if (as_text(names[k]) == name) return items(at(fields(guides), "points")).at(k);
    // Another face's decision point: its cover's point nearest the centre of the cover's bounding box.
    const Face& face = geometry_.face(name);
    const Array box = items(cover_bounds(face));
    const Value centre = array({real((num(box[0]).value + num(box[3]).value) / 2), face.plane,
                                real((num(box[2]).value + num(box[5]).value) / 2)});
    return nearest(cover_boxes(face), centre);
}

Value AnchorScene::program_objective(const Program& program, const Value& guides, const std::vector<std::string>& anchors) const {
    return decision_objective(guides, audit(program, anchors).reached, decision_point(program, guides),
                              at(fields(scene_), "objective"));
}

Value AnchorScene::program_target(const Program& program, const Value& guides, const std::vector<std::string>& anchors) const {
    return decision_target(guides, audit(program, anchors).reached, decision_point(program, guides));
}

Value classify(const Value& guides_value, std::int64_t span, const Value& point_value) {
    const Object& guides = fields(guides_value);
    const Array& point = items(point_value);
    Array distances;
    bool turnaround = false;
    for (const auto& tv : items(at(guides, "turns"))) {
        const Object& turn = fields(tv);
        bool listed = false;
        for (const auto& s : items(at(turn, "spans"))) listed = listed || as_int(s) == span;
        if (!listed) continue;
        // normal . point - offset, keeping integer and real kinds.
        const Array& normal = items(at(turn, "normal"));
        const Num a = mul(num(normal[0]), num(point.at(0))), b = mul(num(normal[1]), num(point.at(1)));
        const Num total = a.integral && b.integral ? add(a, b) : flt(a.value + b.value);
        const Num raw = sub(total, num(at(turn, "offset"))), shifted = add(raw, num(at(turn, "margin")));
        turnaround = turnaround || shifted.value >= 0;
        distances.push_back(object({{"boundary", at(turn, "id")}, {"rawDistance", value(raw)},
                                    {"shiftedDistance", value(shifted)}, {"inside", boolean(shifted.value >= 0)}}));
    }
    return object({{"version", integer_value(1)}, {"guide", at(guides, "id")}, {"span", integer_value(span)},
                   {"point", array(point)}, {"isTurnaround", boolean(turnaround)},
                   {"distances", array(std::move(distances))}});
}

Value classify(const Value& guides, std::int64_t span, double x, double z) {
    return classify(guides, span, array({real(x), real(z)}));
}

LegClass leg_class(double dx, double dz) {
    const std::int64_t sx = std::copysign(1., dx) > 0 ? 1 : -1, sz = std::copysign(1., dz) > 0 ? 1 : -1;
    if (std::min(std::fabs(dx), std::fabs(dz)) <= std::tan(radians(kAxisLegDegrees)) * std::max(std::fabs(dx), std::fabs(dz))) {
        if (std::fabs(dx) >= std::fabs(dz)) return {{static_cast<double>(sx), 0.}, {{"X", sx}, {"Z", 1}, {"Z", -1}}};
        return {{0., static_cast<double>(sz)}, {{"Z", sz}, {"X", 1}, {"X", -1}}};
    }
    return {{std::copysign(std::sqrt(.5), dx), std::copysign(std::sqrt(.5), dz)}, {{"X", sx}, {"Z", sz}}};
}

// Contract: docs/design/SEARCH_OBJECTIVE.md#contract
Value direction_objective(double x, double z) {
    return object({{"axis", text("X")}, {"sense", text("MAX")}, {"customYaw", real(degrees(std::atan2(-x, z)))}});
}

namespace {

// direction_objective(unit(dx, dz)): the progress objective along the horizontal direction, as a custom-yaw X
// maximization; `fallback` when the direction has no length.
Value toward(double dx, double dz, const Value& fallback) {
    const double length = std::hypot(dx, dz);
    if (length <= 1e-12) return fallback;
    return direction_objective(dx / length, dz / length);
}

}  // namespace

Value decision_target(const Value& guides_value, std::int64_t reached, const Value& point_value) {
    const Object& guides = fields(guides_value);
    const Array& point = items(point_value);
    const double px = num(point[0]).value, pz = num(point[2]).value;
    std::int64_t i = reached + 1;
    const Value* turn = nullptr;
    for (const auto& t : items(at(guides, "turns")))
        if (as_int(at(fields(t), "index")) == i) {
            turn = &t;
            break;
        }
    if (turn) {
        const Value inside = classify(guides_value, reached, px, pz);
        for (const auto& d : items(at(fields(inside), "distances")))
            if (json_equal(at(fields(d), "boundary"), at(fields(*turn), "id")) && is_truthy(at(fields(d), "inside"))) {
                ++i;
                break;
            }
    }
    const Array& points = items(at(guides, "points"));
    return i < static_cast<std::int64_t>(points.size()) ? points[static_cast<std::size_t>(i)] : Value{nullptr};
}

// Contract: docs/design/SEARCH_OBJECTIVE.md#contract
Value decision_objective(const Value& guides, std::int64_t reached, const Value& point_value, const Value& fallback) {
    const Value target_value = decision_target(guides, reached, point_value);
    if (is_null(target_value)) return fallback;
    const Array &point = items(point_value), &target = items(target_value);
    return toward(num(target[0]).value - num(point[0]).value, num(target[2]).value - num(point[2]).value, fallback);
}

Value onward_objective(const Value& guides, std::int64_t span, const Value& fallback) {
    // At E aim onward to N, rather than back toward E's landing point.
    const Array& points = items(at(fields(guides), "points"));
    const std::int64_t i = span + 1;
    if (i + 1 >= static_cast<std::int64_t>(points.size())) return fallback;
    const Array &e = items(points[i]), &n = items(points[i + 1]);
    return toward(num(n[0]).value - num(e[0]).value, num(n[2]).value - num(e[2]).value, fallback);
}

}  // namespace pkc

namespace pkc {
namespace {

double dist(const Array& p, const Array& point) {  // Euclidean distance
    const double d[3] = {num(p[0]).value - num(point[0]).value, num(p[1]).value - num(point[1]).value,
                         num(p[2]).value - num(point[2]).value};
    return std::hypot(d[0], d[1], d[2]);
}

}  // namespace

Value nearest(const Array& cover, const Value& point_value) {
    if (cover.empty()) fail("Anchor has no exposed landing region");
    const Array& point = items(point_value);
    Value best;
    double best_distance = 0.;
    bool found = false;
    for (const auto& b_value : cover) {
        const Array& b = items(b_value);
        Array p;
        for (std::size_t a = 0; a < 3; ++a) {
            const Num clamped = num_min(num_max(num(point[a]), num(b[a])), num(b[a + 3]));
            p.push_back(value(clamped));
        }
        const double distance = dist(p, point);
        // min by (distance, p): a tie keeps the smaller point, then the first.
        bool better = !found || distance < best_distance;
        if (!better && distance == best_distance) better = json_compare(array(p), best) < 0;
        if (better) {
            best = array(std::move(p));
            best_distance = distance;
            found = true;
        }
    }
    return best;
}

namespace {

// The terminal anchor guide point: the goal face's cover point nearest the middle of the cover bounding box's far
// edge along the objective (for a rectangular face, that edge's midpoint).
Value terminal_point(const Object& scene, const Face& goal) {
    const Object& objective = fields(at(scene, "objective"));
    const std::size_t axis = as_text(at(objective, "axis")) == "X" ? 0 : 2, other = 2 - axis;
    const bool high = as_text(at(objective, "sense")) == "MAX";
    const Array box = items(cover_bounds(goal));
    Array point = {real(0.), goal.plane, real(0.)};
    point[axis] = box[high ? axis + 3 : axis];
    point[other] = real((num(box[other]).value + num(box[other + 3]).value) / 2);
    return nearest(cover_boxes(goal), array(std::move(point)));
}

// The unit vector along (x, z), or nullopt for no length.
std::optional<std::array<double, 2>> unit(double x, double z) {
    const double length = std::hypot(x, z);
    if (length <= 1e-12) return std::nullopt;
    return std::array<double, 2>{x / length, z / length};
}

}  // namespace

Value build_guides(const Value& scene_value, const Value& task, const Value& policy_value) {
    const Object& scene = fields(scene_value);
    const Object& policy = fields(policy_value);
    if (as_text(at(fields(task), "kind")) != "landing") fail("Anchor search requires a finite physical landing task");
    const SceneGeometry geometry = scene_geometry(scene_value);
    Array names = {text(geometry.start_face(scene_value).name)};
    for (const auto& a : items(at(policy, "anchors"))) names.push_back(a);
    names.push_back(at(fields(task), "face"));
    const std::size_t n = names.size();
    std::vector<Value> points(n);
    points[n - 1] = terminal_point(scene, geometry.face(as_text(names[n - 1])));
    Object covers;
    for (const auto& name : names) put(covers, as_text(name), array(cover_boxes(geometry.face(as_text(name)))));
    for (std::size_t i = n - 2; i > 0; --i) points[i] = nearest(items(at(covers, as_text(names[i]))), points[i + 1]);
    points[0] = at(fields(at(scene, "initial")), "position");
    const Object& turnaround = fields(at(policy, "turnaround"));
    Array turns;
    for (std::size_t i = 1; i + 1 < n; ++i) {
        const Array &s = items(points[i - 1]), &e = items(points[i]), &nx = items(points[i + 1]);
        const auto incoming = unit(num(e[0]).value - num(s[0]).value, num(e[2]).value - num(s[2]).value);
        const auto away = unit(num(e[0]).value - num(nx[0]).value, num(e[2]).value - num(nx[2]).value);
        if (!incoming || !away) continue;
        const double dot = (*incoming)[0] * (*away)[0] + (*incoming)[1] * (*away)[1];
        const double angle = degrees(std::acos(std::max(-1., std::min(1., -dot))));
        if (angle <= num(at(turnaround, "degrees")).value) continue;
        const auto normal = unit((*incoming)[0] + (*away)[0], (*incoming)[1] + (*away)[1]);
        if (!normal) continue;
        // The footprint is the anchor face's cover bounding box, in player space; the turn margin is a separate
        // heuristic on top of it.
        const Array box = items(cover_bounds(geometry.face(as_text(names[i]))));
        Array footprint;
        double offset = 0.;
        bool first = true;
        for (std::size_t x : {0u, 3u})
            for (std::size_t z : {2u, 5u}) {
                footprint.push_back(array({box[x], box[z]}));
                const double c = (*normal)[0] * num(box[x]).value + (*normal)[1] * num(box[z]).value;
                if (first || c < offset) offset = c;
                first = false;
            }
        Object turn{{"version", integer_value(1)},
                    {"index", integer_value(static_cast<std::int64_t>(i))},
                    {"anchor", names[i]},
                    {"S", points[i - 1]},
                    {"E", points[i]},
                    {"N", points[i + 1]},
                    {"angleDegrees", real(angle)},
                    {"normal", array({real((*normal)[0]), real((*normal)[1])})},
                    {"offset", real(offset)},
                    {"margin", at(turnaround, "spatialMargin")},
                    {"units", text("blocks")},
                    {"footprint", array(std::move(footprint))},
                    {"spans", array({integer_value(static_cast<std::int64_t>(i - 1)),
                                     integer_value(static_cast<std::int64_t>(i))})}};
        turn.emplace_back("id", text("turn:" + digest(object(turn))));
        turns.push_back(object(std::move(turn)));
    }
    Object result{{"version", integer_value(2)},
                  {"anchors", array(names)},
                  {"points", array(Array(points.begin(), points.end()))},
                  {"covers", object(std::move(covers))},
                  {"coverPhase", text("pre_or_post")},
                  {"turns", array(std::move(turns))}};
    result.emplace_back("id", text("guides:" + digest(object(result))));
    return object(std::move(result));
}

Value anchor_settings(const Value& value, const Value& scene_value) {
    Object result{{"version", integer_value(1)},
                  {"anchors", array({})},
                  {"turnaround", object({{"degrees", real(110.)}, {"spatialMargin", real(.3)}})},
                  {"solveEveryDecisionLevels", integer_value(1)},
                  {"feasibilityPolicy", text("numerical_oracle")},
                  {"observability", boolean(true)}};
    if (!is_object(value)) fail("Unsupported anchorSearch fields");
    for (const auto& [k, v] : fields(value))
        if (!get(result, k)) fail("Unsupported anchorSearch fields");
    for (const auto& [k, v] : fields(value)) put(result, k, v);
    const Object& scene = fields(scene_value);
    std::set<std::string> names;
    for (const auto& b : items(at(scene, "blocks"))) names.insert(as_text(at(fields(b), "id")));
    const Value& anchors_value = at(result, "anchors");
    bool valid = is_list(anchors_value);
    std::vector<std::string> anchors;
    if (valid) {
        std::set<std::string> seen;
        for (const auto& a : items(anchors_value)) {
            const auto* name = std::get_if<std::string>(&a.data);
            valid = valid && name && seen.insert(*name).second && names.count(*name);
            if (name) anchors.push_back(*name);
        }
    }
    if (!valid) fail("Anchors must be ordered unique scene blocks");
    const std::string& start = as_text(at(scene, "startBlock"));
    const std::string& goal = as_text(at(scene, "goalBlock"));
    if (std::find(anchors.begin(), anchors.end(), start) != anchors.end() ||
        std::find(anchors.begin(), anchors.end(), goal) != anchors.end())
        fail("Initial and terminal supports are implicit endpoints");
    // Anchors are declared as blocks and searched as their top faces (SceneGeometry::block_top).
    const SceneGeometry geometry = scene_geometry(scene_value);
    Array faces;
    for (const auto& a : anchors) faces.push_back(text(geometry.block_top(a).name));
    put(result, "anchors", array(std::move(faces)));
    if (!json_equal(at(result, "version"), integer_value(1)) ||
        !json_equal(at(result, "feasibilityPolicy"), text("numerical_oracle")))
        fail("Unsupported anchor policy: version must be 1 and feasibilityPolicy 'numerical_oracle'");
    const Value& levels = at(result, "solveEveryDecisionLevels");
    if (!std::holds_alternative<std::int64_t>(levels.data) || std::get<std::int64_t>(levels.data) < 1)
        fail("Decision solve interval must be positive");
    if (!std::holds_alternative<bool>(at(result, "observability").data)) fail("observability must be boolean");
    const Value& turn = at(result, "turnaround");
    if (!is_object(turn)) fail("Unsupported turnaround settings");
    for (const auto& [k, v] : fields(turn))
        if (k != "degrees" && k != "spatialMargin") fail("Unsupported turnaround settings");
    Object merged{{"degrees", real(110.)}, {"spatialMargin", real(.3)}};
    for (const auto& [k, v] : fields(turn)) put(merged, k, v);
    for (const auto& [k, v] : merged) {
        const bool finite = std::holds_alternative<std::int64_t>(v.data) ||
                            (std::holds_alternative<double>(v.data) && std::isfinite(std::get<double>(v.data)));
        if (!finite) fail("Turn settings must be finite numbers");
    }
    const double degrees_value = num(at(merged, "degrees")).value;
    if (!(0 < degrees_value && degrees_value < 180) || num(at(merged, "spatialMargin")).value < 0)
        fail("Invalid turn angle or margin");
    put(result, "turnaround", object(std::move(merged)));
    return object(std::move(result));
}

Value semantic_settings(const Value& policy) {
    Object out;
    for (const auto& [k, v] : fields(policy))
        if (k != "observability") out.emplace_back(k, v);
    out.emplace_back("hardJumpPolicyVersion", integer_value(kHardJumpPolicyVersion));
    out.emplace_back("searchPolicyVersion", integer_value(kSearchPolicyVersion));
    out.emplace_back("comparisonPolicyVersion", integer_value(kComparisonPolicyVersion));
    return object(std::move(out));
}

Value encounter_groups(const std::vector<std::string>& names, InteractionGate& gate) {
    const SceneGeometry& geometry = gate.geometry();
    std::vector<const Face*> all;  // every face of the scene, in all six directions
    for (int axis = 0; axis < 3; ++axis)
        for (std::int64_t sign : {-1, 1})
            for (const Face& f : geometry.faces(axis, sign)) all.push_back(&f);
    std::vector<std::int64_t> indices(geometry.boxes().size());
    for (std::size_t i = 0; i < indices.size(); ++i) indices[i] = static_cast<std::int64_t>(i);
    const auto table = [&](const std::string& face) -> const FaceTable& { return gate.reachable_faces(face); };
    const auto face_of = [&](const std::string& name) -> const Face& { return geometry.face(name); };
    // The faces, of any direction, holding a solid that touches one of `name`'s member solids.
    const auto neighbours = [&](const std::string& name) {
        std::set<std::int64_t> touched;
        for (std::int64_t m : face_of(name).members)
            for (std::int64_t i : geometry.touching(m, indices)) touched.insert(i);
        std::set<std::string> out;
        for (const Face* f : all)
            if (std::any_of(f->members.begin(), f->members.end(), [&](std::int64_t m) { return touched.count(m) > 0; }))
                out.insert(f->name);
        return out;
    };
    Array groups;
    std::size_t first = 0;
    while (first + 1 < names.size()) {
        std::set<std::string> members{names[first + 1]}, landings{names[first + 1]};
        while (true) {
            std::set<std::string> frontier;
            for (const auto& m : members)
                for (const auto& c : neighbours(m))
                    if (!members.count(c) && std::any_of(landings.begin(), landings.end(), [&](const std::string& l) {
                            return table(l).reach.count(c) > 0;
                        }))
                        frontier.insert(c);
            if (frontier.empty()) break;
            members.insert(frontier.begin(), frontier.end());
            for (bool grown = true; grown;) {
                std::set<std::string> added;
                for (const auto& c : members)
                    if (!landings.count(c) && face_of(c).axis == 1 && face_of(c).sign > 0 &&
                        std::any_of(landings.begin(), landings.end(),
                                    [&](const std::string& l) { return table(l).landing.count(c) > 0; }))
                        added.insert(c);
                landings.insert(added.begin(), added.end());
                grown = !added.empty();
            }
        }
        std::optional<std::size_t> reached;
        for (std::size_t m = first + 1; m < names.size(); ++m)
            if (landings.count(names[m])) reached = m;
        if (!reached) fail("No later anchor face is a landing");
        const std::size_t last = *reached - 1;
        Array group_anchors, member_list, landing_list;
        for (std::size_t k = first + 1; k < std::min(last + 2, names.size()); ++k) group_anchors.push_back(text(names[k]));
        for (const auto& m : members) member_list.push_back(text(m));
        for (const auto& l : landings) landing_list.push_back(text(l));
        groups.push_back(object({{"first", integer_value(static_cast<std::int64_t>(first))},
                                 {"last", integer_value(static_cast<std::int64_t>(last))},
                                 {"anchors", array(std::move(group_anchors))}, {"members", array(std::move(member_list))},
                                 {"landings", array(std::move(landing_list))}}));
        first = last + 1;
    }
    return array(std::move(groups));
}

}  // namespace pkc
