// The anchor policy's program readers.
#include "pkc/search/anchors/policy.hpp"
#include "policy_internal.hpp"

#include <algorithm>
#include <cmath>
#include <tuple>

#include "../../angles.hpp"
#include "../../schema.hpp"
#include "../../codec.hpp"
#include "../../scene/records.hpp"
#include "guide_records.hpp"
#include "pkc/canonical.hpp"
#include "pkc/search/comparison.hpp"

namespace pkc {
namespace {

std::vector<double> key_of(const Box& box) {
    std::vector<double> out;
    for (const Num& n : box) out.push_back(n.value);
    return out;
}

Value boxes_value(const std::vector<Box>& boxes) {
    Array out;
    for (const auto& box : boxes) {
        Array b;
        for (const Num& n : box) b.push_back(value(n));
        out.push_back(array(std::move(b)));
    }
    return array(std::move(out));
}

std::string joined(const std::set<std::string>& names) {
    std::string out;
    for (const auto& n : names) out += (out.empty() ? "" : "+") + n;
    return out;
}

const std::set<MovementCase> kFeetCases{
    MovementCase::normal_step, MovementCase::slab_boost, MovementCase::blip, MovementCase::blip_up,
    MovementCase::corner_jump_cancel, MovementCase::corner_blip, MovementCase::corner_blip_up};
const std::set<MovementCase> kAdvantageCases{
    MovementCase::grind, MovementCase::slab_boost, MovementCase::corner_jump_cancel};

}  // namespace

AnchorScene::AnchorScene(Scene scene)
    : scene_(std::move(scene)), geometry_(scene_.collision_scene.value().solids), owners_(solid_owners(scene_)) {
    const std::vector<Box>& solids = scene_.collision_scene->solids;
    std::vector<std::int64_t> owned;  // solid_owners' keys in first-appearance order
    for (const Support& block : scene_.blocks) {
        block_owner_.emplace(block.id, block.source_block.value_or(block.id));
        block_solid_.emplace(block.id, block.solid_index.value());
        const std::int64_t solid = *block.solid_index;
        if (std::find(owned.begin(), owned.end(), solid) == owned.end()) owned.push_back(solid);
    }
    for (auto i : owned) solid_index_[key_of(solids.at(i))] = i;
    for (const Support& block : scene_.blocks) box_owner_[key_of(solids.at(*block.solid_index))] = owner(block.id);
    for (const auto& option : scene_contact_options(scene_, geometry_, 1, 1)) {
        const std::set<std::int64_t> members(option.members.begin(), option.members.end());
        const std::string name = face_name(option, owners_);
        for (auto i : option.members) faces_[i].emplace_back(members, name);
    }
}

std::string AnchorScene::owner(const std::string& block) const {
    auto found = block_owner_.find(block);
    return found == block_owner_.end() ? block : found->second;
}

std::optional<std::string> AnchorScene::face(const std::vector<Box>& boxes) const {
    std::set<std::int64_t> found;
    for (const auto& b : boxes)
        if (auto i = solid_index_.find(key_of(b)); i != solid_index_.end()) found.insert(i->second);
    if (found.empty()) return std::nullopt;
    std::set<std::string> names;
    bool whole = false;
    if (auto entry = faces_.find(*found.begin()); entry != faces_.end())
        for (const auto& [members, name] : entry->second)
            if (std::includes(members.begin(), members.end(), found.begin(), found.end())) {
                names.insert(name);
                whole = whole || members == found;
            }
    if (names.size() == 1 && !whole) return *names.begin();
    std::set<std::string> owners;
    for (auto i : found)
        if (auto o = owners_.find(i); o != owners_.end()) owners.insert(o->second.begin(), o->second.end());
    return joined(owners);
}

std::string AnchorScene::support_face(const std::string& support) const {
    auto solid = block_solid_.find(support);
    if (solid == block_solid_.end()) return support;
    return *face({scene_.collision_scene->solids.at(solid->second)});
}

std::vector<Visit> AnchorScene::visits(const Program& program) const {
    const Profile& profile = program.profile;
    std::vector<std::tuple<std::int64_t, int, std::string, const std::vector<Box>*>> events;
    static const std::vector<Box> kEmpty;
    for (const auto& e : profile.contact_events)
        if (e.axis == Axis::y && e.direction == -1)
            events.emplace_back(e.offset, 0, digest(to_value(e)), e.boxes ? &*e.boxes : &kEmpty);
    for (const auto& e : profile.case_events) {
        const std::int64_t t = e.input + 1;
        if (e.lower_boxes)
            events.emplace_back(e.input, 1, digest(object({{"boxes", boxes_value(*e.lower_boxes)}})), &*e.lower_boxes);
        if (!e.boxes.empty() && profile.grounded.at(t)) {
            double top = -INFINITY;
            for (const auto& b : e.boxes) top = std::max(top, b[4].value);
            if (std::fabs(profile.position.at(t).value - top) <= 1e-7) events.emplace_back(e.input, 2, digest(to_value(e)), &e.boxes);
        }
    }
    std::stable_sort(events.begin(), events.end(), [](const auto& a, const auto& b) {
        return std::tie(std::get<0>(a), std::get<1>(a), std::get<2>(a)) <
               std::tie(std::get<0>(b), std::get<1>(b), std::get<2>(b));
    });
    std::vector<Visit> result{{0, support_face(scene_.start_block)}};
    for (const auto& [tick, _, __, boxes] : events)
        if (auto found = face(*boxes)) result.emplace_back(tick + 1, *found);
    if (program.terminal_support.value) result.emplace_back(profile.duration, support_face(*program.terminal_support.value));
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
        if (auto found = face(e.boxes)) result.emplace_back(e.input + 1, *found);
        if (e.lower_boxes)
            if (auto found = face(*e.lower_boxes)) result.emplace_back(e.input + 1, *found);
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
    for (const auto& a : anchors) required.push_back(owner(a));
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
    return owner(reached < anchors.size() ? anchors[reached] : task);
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
    if (p.grounded.back() && child.terminal_support.value && owner(*child.terminal_support.value) == next_owner)
        keys.emplace("anchor", next_owner);
    if (!p.jump.at(start)) return keys;
    for (const auto& e : p.contact_events)
        if (e.role == ContactRole::ceiling && e.offset >= start) keys.emplace("ceiling", owners(e.boxes.value()));
    for (const auto& e : p.case_events)
        if (kAdvantageCases.count(e.movement_case) && e.input >= start)
            keys.emplace(std::string(codec::enum_name(e.movement_case)),
                         e.movement_case == MovementCase::grind ? std::optional<std::string>(owners(e.boxes))
                                                                : face(e.boxes));
    return keys;
}

TransferStructure AnchorScene::transfer_structure(const Program& program, std::int64_t start,
                                                  const std::string& source_block, const std::string& target_block,
                                                  bool complete, bool until_arrival) const {
    const Profile& p = program.profile;
    const std::int64_t n = p.duration;
    std::vector<std::int64_t> launches;
    for (std::int64_t t = start; t < n; ++t)
        if (p.grounded[t] && p.jump[t]) launches.push_back(t);
    const std::string source = owner(source_block), target = owner(target_block);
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
        if ((e.type == MovementType::stepping || kFeetCases.count(e.movement_case)) && boundary <= e.input &&
            (!arrival || e.input < *arrival))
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
    TransferStructure out;
    out.valid = !reason;
    out.reason.value = reason;
    out.source = source;
    out.target = target;
    out.span_start = start;
    out.preparation_through = boundary;
    out.preparation_jumps = preparation;
    out.transfer_jumps = transfer;
    out.arrival.value = arrival;
    out.transfer_stepping_inputs = stepping;
    return out;
}

SearchCaps search_caps(const Object& request) {
    SearchCaps caps;
    if (const Value* cap = get(request, "maxJumps")) caps.max_jumps = num(*cap);
    if (const Value* cap = get(request, "maxTotalRunTicks")) caps.max_total_run_ticks = num(*cap);
    if (const Value* cap = get(request, "maxRunTicksPerJump")) caps.max_run_ticks_per_jump = num(*cap);
    return caps;
}

std::optional<ExclusionReason> caps_refusal(const SearchCaps& caps, const Program& program) {
    const Profile& p = program.profile;
    std::int64_t jumps = 0, runs = 0;
    std::optional<std::int64_t> first_jump;
    for (std::int64_t t = 0; t < p.duration; ++t) {
        if (p.grounded[t] && p.jump[t]) {
            ++jumps;
            if (!first_jump) first_jump = t;
        } else if (p.grounded[t]) {
            ++runs;
        }
    }
    if (caps.max_jumps && jumps > caps.max_jumps->value) return ExclusionReason::accepted_program;
    if (caps.max_total_run_ticks && runs > caps.max_total_run_ticks->value) return ExclusionReason::accepted_program;
    if (caps.max_run_ticks_per_jump) {
        std::int64_t run = 0;
        for (std::int64_t t = 0; t < p.duration; ++t) {
            run = p.grounded[t] && !p.jump[t] ? run + 1 : 0;
            if (run > caps.max_run_ticks_per_jump->value) return ExclusionReason::accepted_program;
        }
    }
    if (const std::optional<std::vector<std::int64_t>>& allowed = caps.initial_jump_inputs) {
        bool ok = false;
        if (first_jump) {
            ok = std::find(allowed->begin(), allowed->end(), *first_jump) != allowed->end();
        } else {
            std::int64_t latest = 0;
            for (std::int64_t t : *allowed) latest = std::max(latest, t);
            ok = p.duration <= latest;
        }
        if (!ok) return ExclusionReason::initial_jump_inputs;
    }
    return std::nullopt;
}

bool within_caps(const SearchCaps& caps, const Program& program) { return !caps_refusal(caps, program); }

GuidePoint AnchorScene::decision_point(const Program& program, const GuidePlan& guides) const {
    const std::string name = visits(program).back().second;
    for (std::size_t k = 0; k < guides.anchors.size(); ++k)
        if (owner(guides.anchors[k]) == name) return guides.points.at(k);
    const std::set<std::string> owners =
        face_owners(scene_contact_options(scene_, geometry_, 1, 1), owners_, std::optional<std::string>(name));
    const std::vector<Box>& solids = scene_.collision_scene->solids;
    std::vector<const Box*> chosen;
    for (const Support& b : scene_.blocks)
        if (owners.count(owner(b.id))) chosen.push_back(&solids.at(*b.solid_index));
    Num top = (*chosen.front())[4];
    for (const Box* s : chosen)
        if ((*s)[4].value > top.value) top = (*s)[4];
    double x0 = INFINITY, x1 = -INFINITY, z0 = INFINITY, z1 = -INFINITY;
    for (const Box* s : chosen)
        if ((*s)[4].value == top.value) {
            x0 = std::min(x0, (*s)[0].value);
            x1 = std::max(x1, (*s)[3].value);
            z0 = std::min(z0, (*s)[2].value);
            z1 = std::max(z1, (*s)[5].value);
        }
    return {flt((x0 + x1) / 2), top, flt((z0 + z1) / 2)};
}

Objective AnchorScene::program_objective(const Program& program, const GuidePlan& guides,
                                         const std::vector<std::string>& anchors) const {
    return decision_objective(guides, audit(program, anchors).reached, decision_point(program, guides),
                              scene_.objective);
}

GuideClassification classify(const GuidePlan& guides, std::int64_t span, const std::vector<Num>& point) {
    GuideClassification label;
    label.guide = guides.id;
    label.span = span;
    label.point = point;
    for (const GuideTurn& turn : guides.turns) {
        if (turn.spans[0] != span && turn.spans[1] != span) continue;
        // normal . point - offset, keeping integer and real kinds.
        const Num a = mul(turn.normal[0], point.at(0)), b = mul(turn.normal[1], point.at(1));
        const Num total = a.integral && b.integral ? add(a, b) : flt(a.value + b.value);
        const Num raw = sub(total, turn.offset), shifted = add(raw, turn.margin);
        label.is_turnaround = label.is_turnaround || shifted.value >= 0;
        label.distances.push_back({turn.id, raw, shifted, shifted.value >= 0});
    }
    return label;
}

GuideClassification classify(const GuidePlan& guides, std::int64_t span, double x, double z) {
    return classify(guides, span, std::vector<Num>{flt(x), flt(z)});
}

LegClass leg_class(double dx, double dz) {
    const std::int64_t sx = std::copysign(1., dx) > 0 ? 1 : -1, sz = std::copysign(1., dz) > 0 ? 1 : -1;
    if (std::min(std::fabs(dx), std::fabs(dz)) <= std::tan(radians(kAxisLegDegrees)) * std::max(std::fabs(dx), std::fabs(dz))) {
        if (std::fabs(dx) >= std::fabs(dz)) return {{static_cast<double>(sx), 0.}, {{Axis::x, sx}, {Axis::z, 1}, {Axis::z, -1}}};
        return {{0., static_cast<double>(sz)}, {{Axis::z, sz}, {Axis::x, 1}, {Axis::x, -1}}};
    }
    return {{std::copysign(std::sqrt(.5), dx), std::copysign(std::sqrt(.5), dz)}, {{Axis::x, sx}, {Axis::z, sz}}};
}

// Contract: docs/design/SEARCH_OBJECTIVE.md#contract
Objective direction_objective(double x, double z) {
    return {Axis::x, ObjectiveSense::maximize, flt(degrees(std::atan2(-x, z)))};
}

namespace {

// direction_objective(unit(dx, dz)): the progress objective along the horizontal direction, as a custom-yaw X
// maximization; `fallback` when the direction has no length.
Objective toward(double dx, double dz, const Objective& fallback) {
    const double length = std::hypot(dx, dz);
    if (length <= 1e-12) return fallback;
    return direction_objective(dx / length, dz / length);
}

}  // namespace

// Contract: docs/design/SEARCH_OBJECTIVE.md#contract
Objective decision_objective(const GuidePlan& guides, std::int64_t reached, const GuidePoint& point,
                             const Objective& fallback) {
    const double px = point[0].value, pz = point[2].value;
    std::int64_t i = reached + 1;
    const GuideTurn* turn = nullptr;
    for (const GuideTurn& t : guides.turns)
        if (t.index == i) {
            turn = &t;
            break;
        }
    if (turn)
        for (const TurnDistance& d : classify(guides, reached, px, pz).distances)
            if (d.boundary == turn->id && d.inside) {
                ++i;
                break;
            }
    if (i >= static_cast<std::int64_t>(guides.points.size())) return fallback;
    const GuidePoint& target = guides.points[static_cast<std::size_t>(i)];
    return toward(target[0].value - px, target[2].value - pz, fallback);
}

Objective onward_objective(const GuidePlan& guides, std::int64_t span, const Objective& fallback) {
    // At E aim onward to N, rather than back toward E's landing point.
    const std::int64_t i = span + 1;
    if (i + 1 >= static_cast<std::int64_t>(guides.points.size())) return fallback;
    const GuidePoint& e = guides.points[static_cast<std::size_t>(i)];
    const GuidePoint& n = guides.points[static_cast<std::size_t>(i + 1)];
    return toward(n[0].value - e[0].value, n[2].value - e[2].value, fallback);
}

}  // namespace pkc

namespace pkc {
namespace {

double dist(const GuidePoint& p, const GuidePoint& point) {  // Euclidean distance
    return std::hypot(p[0].value - point[0].value, p[1].value - point[1].value, p[2].value - point[2].value);
}

bool point_less(const GuidePoint& a, const GuidePoint& b) {  // lexicographic by value
    for (std::size_t i = 0; i < 3; ++i)
        if (a[i].value != b[i].value) return a[i].value < b[i].value;
    return false;
}

}  // namespace

GuidePoint nearest(const std::vector<NumBox>& cover, const GuidePoint& point) {
    if (cover.empty()) fail("Anchor has no exposed landing region");
    GuidePoint best;
    double best_distance = 0.;
    bool found = false;
    for (const NumBox& b : cover) {
        GuidePoint p;
        for (std::size_t a = 0; a < 3; ++a) p[a] = num_min(num_max(point[a], b[a]), b[a + 3]);
        const double distance = dist(p, point);
        // min by (distance, p): a tie keeps the smaller point, then the first.
        if (!found || distance < best_distance || (distance == best_distance && point_less(p, best))) {
            best = p;
            best_distance = distance;
            found = true;
        }
    }
    return best;
}

namespace {

const Support& block_named(const Scene& scene, const std::string& id) {
    for (const Support& b : scene.blocks)
        if (b.id == id) return b;
    throw std::runtime_error("No block " + dumps(text(id), false, true));
}

const Box& solid_of(const Scene& scene, const Support& block) {
    return scene.collision_scene.value().solids.at(static_cast<std::size_t>(block.solid_index.value()));
}

std::vector<NumBox> landing_cover(const RouteDomain& data, const std::string& block) {
    const Support& b = block_named(data.scene, block);
    std::vector<NumBox> out;
    for (const SupportComponent& s : data.geometry.supports)
        if (std::find(s.solids.begin(), s.solids.end(), b.solid_index.value()) != s.solids.end() &&
            s.height.value == b.top.value)
            out.insert(out.end(), s.cover.begin(), s.cover.end());
    return out;
}

GuidePoint terminal_point(const RouteDomain& data) {
    const Scene& scene = data.scene;
    if (!data.task.value || data.task.value->kind != GoalKind::landing)
        fail("Anchor search requires a finite physical landing task");
    const Support& b = block_named(scene, data.task.value->block);
    const Box& box = solid_of(scene, b);
    const std::size_t axis = scene.objective.axis == Axis::x ? 0 : 2, other = 2 - axis;
    const bool high = scene.objective.sense == ObjectiveSense::maximize;
    GuidePoint point{flt(0.), b.top, flt(0.)};
    point[axis] = box[high ? axis + 3 : axis];
    point[other] = flt((box[other].value + box[other + 3].value) / 2);
    return point;
}

// The unit vector along (x, z), or nullopt for no length.
std::optional<std::array<double, 2>> unit(double x, double z) {
    const double length = std::hypot(x, z);
    if (length <= 1e-12) return std::nullopt;
    return std::array<double, 2>{x / length, z / length};
}

}  // namespace


GuidePlan build_guides(const RouteDomain& data, const AnchorPolicy& policy) {
    const Scene& scene = data.scene;
    GuidePlan plan;
    std::vector<std::string>& names = plan.anchors;
    names.push_back(scene.start_block);
    names.insert(names.end(), policy.anchors.begin(), policy.anchors.end());
    names.push_back(data.task.value.value().block);
    const std::size_t n = names.size();
    std::vector<GuidePoint>& points = plan.points;
    points.resize(n);
    points[n - 1] = terminal_point(data);
    for (const std::string& name : names) plan.covers[name] = landing_cover(data, name);
    for (std::size_t i = n - 2; i > 0; --i) points[i] = nearest(*plan.covers.find(names[i]), points[i + 1]);
    points[0] = scene.initial.position;
    for (const std::string& name : names) {
        std::vector<Box> boxes;
        for (const Support& b : scene.blocks)
            if (b.id == name) boxes.push_back(solid_of(scene, b));
        plan.physical_footprints[name] = std::move(boxes);
    }
    for (std::size_t i = 1; i + 1 < n; ++i) {
        const GuidePoint &s = points[i - 1], &e = points[i], &nx = points[i + 1];
        const auto incoming = unit(e[0].value - s[0].value, e[2].value - s[2].value);
        const auto away = unit(e[0].value - nx[0].value, e[2].value - nx[2].value);
        if (!incoming || !away) continue;
        const double dot = (*incoming)[0] * (*away)[0] + (*incoming)[1] * (*away)[1];
        const double angle = degrees(std::acos(std::max(-1., std::min(1., -dot))));
        if (angle <= policy.turnaround.degrees.value) continue;
        const auto normal = unit((*incoming)[0] + (*away)[0], (*incoming)[1] + (*away)[1]);
        if (!normal) continue;
        const Box& box = solid_of(scene, block_named(scene, names[i]));
        GuideTurn turn;
        double offset = 0.;
        bool first = true;
        for (std::size_t x : {0u, 3u})
            for (std::size_t z : {2u, 5u}) {
                turn.footprint.push_back({box[x], box[z]});
                const double c = (*normal)[0] * box[x].value + (*normal)[1] * box[z].value;
                if (first || c < offset) offset = c;
                first = false;
            }
        turn.index = static_cast<std::int64_t>(i);
        turn.anchor = names[i];
        turn.s = s;
        turn.e = e;
        turn.n = nx;
        turn.angle_degrees = flt(angle);
        turn.normal = {flt((*normal)[0]), flt((*normal)[1])};
        turn.offset = flt(offset);
        turn.margin = policy.turnaround.spatial_margin;
        turn.spans = {static_cast<std::int64_t>(i - 1), static_cast<std::int64_t>(i)};
        turn.id = content_id("turn", codec::encode(turn));
        plan.turns.push_back(std::move(turn));
    }
    plan.id = content_id("guides", codec::encode(plan));
    return plan;
}

AnchorPolicy anchor_settings(const Value& value, const Scene& scene) {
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
    std::set<std::string> names;
    std::map<std::string, std::int64_t> solid;  // the last block of an id
    for (const Support& b : scene.blocks) {
        names.insert(b.id);
        solid[b.id] = b.solid_index.value();
    }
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
    const std::string& start = scene.start_block;
    const std::string& goal = scene.goal_block;
    if (std::find(anchors.begin(), anchors.end(), start) != anchors.end() ||
        std::find(anchors.begin(), anchors.end(), goal) != anchors.end())
        fail("Initial and terminal supports are implicit endpoints");
    // Visits name merged faces, so an anchor is only reached if its top is a whole face of its own (user, 2026-11-22).
    const SceneGeometry geometry(scene.collision_scene.value().solids);
    const std::vector<FaceOption> tops = scene_contact_options(scene, geometry, 1, 1);
    const SolidOwners owners = solid_owners(scene);
    const AnchorScene named(scene);
    std::vector<std::string> checked = anchors;
    checked.push_back(start);
    checked.push_back(goal);
    for (const auto& a : checked) {
        std::set<std::string> shared;
        for (const auto& f : tops)
            if (std::find(f.members.begin(), f.members.end(), solid.at(a)) != f.members.end())
                for (std::int64_t i : f.members)
                    if (auto o = owners.find(i); o != owners.end()) shared.insert(o->second.begin(), o->second.end());
        shared.erase(named.owner(a));
        if (!shared.empty()) {
            std::string listed;
            for (const auto& o : shared) listed += (listed.empty() ? "" : ", ") + o;
            fail(a + " shares its top face with " + listed + "; declare them as one block");
        }
    }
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
    return codec::from_value<AnchorPolicy>(object(std::move(result)), "anchor policy");
}

Value semantic_settings(const AnchorPolicy& policy) {
    Object out;
    const Value encoded = codec::encode(policy);
    for (const auto& [k, v] : fields(encoded))
        if (k != "observability") out.emplace_back(k, v);
    out.emplace_back("hardJumpPolicyVersion", integer_value(kHardJumpPolicyVersion));
    out.emplace_back("searchPolicyVersion", integer_value(kSearchPolicyVersion));
    out.emplace_back("comparisonPolicyVersion", integer_value(kComparisonPolicyVersion));
    return object(std::move(out));
}

Value decision_policy_key(const std::optional<DecisionPolicy>& policy) {
    if (!policy) return Value{nullptr};
    return object({{"anchor", semantic_settings(policy->anchor)},
                   {"span", integer_value(policy->span)},
                   {"guide", text(policy->guide)},
                   {"score", text(policy->score)}});
}

std::vector<EncounterGroup> encounter_groups(const Scene& scene, const std::vector<std::string>& names,
                                             InteractionGate& gate, const AnchorScene& anchors) {
    std::map<std::string, std::int64_t> solid;
    std::map<std::int64_t, std::vector<std::string>> by_solid;
    for (const Support& b : scene.blocks) {
        solid[b.id] = b.solid_index.value();
        by_solid[solid[b.id]].push_back(b.id);
    }
    std::vector<std::int64_t> indices;
    for (const auto& [i, ids] : by_solid) indices.push_back(i);
    const std::vector<Box>& solids = scene.collision_scene.value().solids;
    const auto table = [&](const std::string& name) -> const FaceTable& {
        // face_table(scene, support_face(scene, name), ...): a block id names the face its solid's top is on.
        std::optional<std::string> key = name;
        if (auto s = solid.find(name); s != solid.end()) key = anchors.face({solids.at(static_cast<std::size_t>(s->second))});
        return gate.reachable_faces(key);
    };
    const auto neighbours = [&](const std::string& name) {
        std::set<std::string> out;
        for (std::int64_t i : gate.geometry().touching(solid.at(name), indices))
            for (const auto& n : by_solid.at(i)) out.insert(n);
        return out;
    };
    std::vector<EncounterGroup> groups;
    std::size_t first = 0;
    while (first + 1 < names.size()) {
        std::set<std::string> members{names[first + 1]}, landings{names[first + 1]};
        while (true) {
            std::set<std::string> frontier;
            for (const auto& m : members)
                for (const auto& c : neighbours(m))
                    if (!members.count(c) && std::any_of(landings.begin(), landings.end(),
                                                         [&](const std::string& l) { return table(l).blocks.count(c) > 0; }))
                        frontier.insert(c);
            if (frontier.empty()) break;
            members.insert(frontier.begin(), frontier.end());
            for (bool grown = true; grown;) {
                std::set<std::string> added;
                for (const auto& c : members)
                    if (!landings.count(c) && std::any_of(landings.begin(), landings.end(), [&](const std::string& l) {
                            return table(l).landing.count(c) > 0;
                        }))
                        added.insert(c);
                landings.insert(added.begin(), added.end());
                grown = !added.empty();
            }
        }
        std::set<std::string> owners;
        for (const auto& l : landings) owners.insert(anchors.owner(l));
        std::optional<std::size_t> reached;
        for (std::size_t m = first + 1; m < names.size(); ++m)
            if (owners.count(anchors.owner(names[m]))) reached = m;
        if (!reached) fail("No later guide point belongs to a landing's owner");
        const std::size_t last = *reached - 1;
        EncounterGroup group{static_cast<std::int64_t>(first), static_cast<std::int64_t>(last), {},
                             {members.begin(), members.end()}, {landings.begin(), landings.end()}};
        for (std::size_t k = first + 1; k < std::min(last + 2, names.size()); ++k) group.anchors.push_back(names[k]);
        groups.push_back(std::move(group));
        first = last + 1;
    }
    return groups;
}

}  // namespace pkc
