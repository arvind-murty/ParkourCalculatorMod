// The anchor policy's program readers.
#include "pkc/search/anchors/policy.hpp"
#include "policy_internal.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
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

const std::set<MovementCase> kFeetCases{
    MovementCase::normal_step, MovementCase::slab_boost, MovementCase::blip, MovementCase::blip_up,
    MovementCase::corner_jump_cancel, MovementCase::corner_blip, MovementCase::corner_blip_up};

// A top face's cover as flat boxes [x0, plane, z0, x1, plane, z1] (player space).
std::vector<NumBox> cover_boxes(const Face& top) {
    std::vector<NumBox> out;
    for (const Rect& c : top.cover) out.push_back({c[0], top.plane, c[1], c[2], top.plane, c[3]});
    return out;
}

// The bounding box of a top face's cover, as a flat box.
NumBox cover_bounds(const Face& top) {
    const std::vector<NumBox> boxes = cover_boxes(top);
    NumBox out = boxes.at(0);
    for (const NumBox& b : boxes)
        for (std::size_t k = 0; k < 3; ++k) {
            out[k] = std::min(out[k], b[k]);
            out[k + 3] = std::max(out[k + 3], b[k + 3]);
        }
    return out;
}

}  // namespace

AnchorScene::AnchorScene(Scene scene) : scene_(std::move(scene)), geometry_(scene_geometry(scene_)) {}

std::vector<Visit> AnchorScene::visits(const Program& program) const {
    std::vector<Visit> result;
    for (auto& [visit, _] : sourced_visits(program)) result.push_back(std::move(visit));
    return result;
}

std::vector<std::pair<Visit, std::optional<std::size_t>>> AnchorScene::sourced_visits(const Program& program) const {
    const Profile& profile = program.profile;
    // (tick, kind, tie-break, face, contact event index)
    std::vector<std::tuple<std::int64_t, int, std::string, std::string, std::optional<std::size_t>>> events;
    for (std::size_t i = 0; i < profile.contact_events.size(); ++i) {
        const ContactEvent& e = profile.contact_events[i];
        if (e.axis == Axis::y && e.direction == -1 && e.face)
            events.emplace_back(e.offset, 0, digest(to_value(e)), *e.face, i);
    }
    for (const auto& e : profile.case_events) {
        const std::int64_t t = e.input + 1;
        if (e.lower_face) events.emplace_back(e.input, 1, *e.lower_face, *e.lower_face, std::nullopt);
        if (!e.face || !profile.grounded.at(t)) continue;
        // A case visits its face when the feet end on it: a top at the feet' height (never a grind's underside).
        const Face& f = geometry_.face(*e.face);
        if (f.axis == 1 && f.sign > 0 && std::fabs(profile.position.at(t) - f.plane) <= 1e-7)
            events.emplace_back(e.input, 2, digest(to_value(e)), *e.face, std::nullopt);
    }
    std::stable_sort(events.begin(), events.end(), [](const auto& a, const auto& b) {
        return std::tie(std::get<0>(a), std::get<1>(a), std::get<2>(a)) <
               std::tie(std::get<0>(b), std::get<1>(b), std::get<2>(b));
    });
    std::vector<std::pair<Visit, std::optional<std::size_t>>> result{{{0, geometry_.start_face(scene_).name}, {}}};
    for (const auto& [tick, _, __, name, contact] : events) result.push_back({{tick + 1, name}, contact});
    if (program.terminal_support) result.push_back({{profile.duration, *program.terminal_support}, {}});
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
    const std::vector<std::string>& required = anchors;
    std::size_t index = 0;
    for (const auto& [tick, name] : visits(program))
        if (std::find(required.begin() + static_cast<std::ptrdiff_t>(std::min(index, required.size())), required.end(),
                      name) != required.end()) {
            if (name != required[index]) {
                result.reason = AnchorFilterReason::required_anchor_order;
                break;
            }
            result.ticks.push_back(tick);
            ++index;
        }
    if (!result.visits.valid) {
        result.reason = AnchorFilterReason::departed_owner_return;
    } else if (!result.reason && reached && static_cast<std::int64_t>(index) < *reached) {
        result.reason = AnchorFilterReason::missing_prior_anchor;
    }
    result.reached = static_cast<std::int64_t>(index);
    return result;
}

std::string AnchorScene::next_anchor(const Program& program, const std::vector<std::string>& anchors,
                                     const std::string& task) const {
    const std::size_t reached = static_cast<std::size_t>(audit(program, anchors).reached);
    return reached < anchors.size() ? anchors[reached] : task;
}

std::set<EntryKey> AnchorScene::advantageous_targets(const Program& base, const Program& child,
                                                     const std::string& next_owner) const {
    const Profile& p = child.profile;
    const std::int64_t start = base.profile.duration;
    std::set<EntryKey> keys;
    if (p.grounded.back() && child.terminal_support == next_owner)
        keys.insert(EntryKey{EntryKind::anchor, next_owner});
    if (!p.jump.at(start)) return keys;
    for (const auto& e : p.contact_events)
        if (e.role == ContactRole::ceiling && e.offset >= start) keys.insert(EntryKey{EntryKind::ceiling, e.face});
    for (const auto& e : p.case_events)
        if (e.input >= start) {
            if (e.movement_case == MovementCase::grind) keys.insert(EntryKey{EntryKind::grind, e.face});
            if (e.movement_case == MovementCase::slab_boost) keys.insert(EntryKey{EntryKind::slab_boost, e.face});
            if (e.movement_case == MovementCase::corner_jump_cancel)
                keys.insert(EntryKey{EntryKind::corner_jump_cancel, e.face});
        }
    return keys;
}

TransferStructure AnchorScene::transfer_structure(const Program& program, std::int64_t start,
                                                  const std::string& source, const std::string& target,
                                                  bool complete, bool until_arrival) const {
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
        if ((e.type == MovementType::stepping || kFeetCases.count(e.movement_case)) && boundary <= e.input &&
            (!arrival || e.input < *arrival))
            stepping.push_back(e.input);
    using R = TransferStructureReason;
    std::optional<R> reason;
    if (std::any_of(contacts.begin(), contacts.end(), [&](const Visit& v) { return v.second != source && v.second != target; })) {
        reason = R::intermediate_support_between_anchors;
    } else if (arrival && std::any_of(contacts.begin(), contacts.end(),
                                      [&](const Visit& v) { return v.first > *arrival && v.second == source; })) {
        reason = R::return_after_target_arrival;
    } else if (arrival && std::any_of(launches.begin(), launches.end(), [&](std::int64_t t) { return t >= *arrival; })) {
        reason = R::jump_after_target_arrival;
    } else if (transfer.size() > 1) {
        reason = R::multiple_transfer_impulses;
    } else if (arrival && !stepping.empty()) {
        reason = R::stepping_during_hard_transfer;
    } else if (complete && (!arrival || transfer.size() != 1)) {
        reason = R::missing_transfer_jump;
    }
    TransferStructure out;
    out.valid = !reason;
    out.reason = reason;
    out.source = source;
    out.target = target;
    out.span_start = start;
    out.preparation_through = boundary;
    out.preparation_jumps = preparation;
    out.transfer_jumps = transfer;
    out.arrival = arrival;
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
    if (caps.max_jumps && jumps > *caps.max_jumps) return ExclusionReason::accepted_program;
    if (caps.max_total_run_ticks && runs > *caps.max_total_run_ticks) return ExclusionReason::accepted_program;
    if (caps.max_run_ticks_per_jump) {
        std::int64_t run = 0;
        for (std::int64_t t = 0; t < p.duration; ++t) {
            run = p.grounded[t] && !p.jump[t] ? run + 1 : 0;
            if (run > *caps.max_run_ticks_per_jump) return ExclusionReason::accepted_program;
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

std::vector<NumBox> AnchorScene::end_set(const Program& program, const GuidePlan& guides, const Route& route,
                                         const Envelopes* reach, const std::vector<NumBox>& target) const {
    const Profile& profile = program.profile;
    std::vector<std::pair<Visit, std::optional<std::size_t>>> visited = sourced_visits(program);
    // The terminal support repeats the final landing's face; the landing's own event comes before it.
    if (program.terminal_support) visited.pop_back();
    auto [last, contact] = visited.back();
    if (program.terminal_support && last.second != *program.terminal_support) {
        last = {profile.duration, *program.terminal_support};
        contact.reset();
    }
    if (!profile.grounded.back()) {
        std::optional<std::size_t> ceiling;  // the latest ceiling contact since the last visit
        for (std::size_t i = 0; i < profile.contact_events.size(); ++i) {
            const ContactEvent& e = profile.contact_events[i];
            if (e.axis == Axis::y && e.direction == 1 && e.offset + 1 >= last.first &&
                (!ceiling || e.offset >= profile.contact_events[*ceiling].offset))
                ceiling = i;
        }
        if (ceiling) return contact_set(route.contact_events.at(*ceiling), target, reach);
    }
    if (contact) return contact_set(route.contact_events.at(*contact), target, reach);
    if (visited.size() == 1 && last.second == visited.front().first.second) return guides.sets.at(0);
    return nearest_set(cover_boxes(geometry_.face(last.second)), target);
}

GuideClassification classify(const GuidePlan& guides, std::int64_t span, const std::vector<double>& point) {
    GuideClassification label;
    label.guide = guides.id;
    label.span = span;
    label.point = point;
    for (const GuideTurn& turn : guides.turns) {
        if (turn.spans[0] != span && turn.spans[1] != span) continue;
        // normal . point - offset
        const double total = turn.normal[0] * point.at(0) + turn.normal[1] * point.at(1);
        const double raw = total - turn.offset, shifted = raw + turn.margin;
        label.is_turnaround = label.is_turnaround || shifted >= 0;
        label.distances.push_back({turn.id, raw, shifted, shifted >= 0});
    }
    return label;
}

GuideClassification classify(const GuidePlan& guides, std::int64_t span, double x, double z) {
    return classify(guides, span, std::vector<double>{x, z});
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
    return {Axis::x, ObjectiveSense::maximize, degrees(std::atan2(-x, z))};
}

namespace {

// Progress objective along the unit horizontal direction (custom-yaw X maximization), or `fallback` if zero-length.
Objective toward(double dx, double dz, const Objective& fallback) {
    const double length = std::hypot(dx, dz);
    if (length <= 1e-12) return fallback;
    return direction_objective(dx / length, dz / length);
}

}  // namespace

std::optional<std::int64_t> decision_index(const GuidePlan& guides, std::int64_t reached, const GuidePoint& point) {
    const double px = point[0], pz = point[2];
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
    if (i >= static_cast<std::int64_t>(guides.points.size())) return std::nullopt;
    return i;
}

std::optional<GuidePoint> decision_target(const GuidePlan& guides, std::int64_t reached, const GuidePoint& point) {
    const std::optional<std::int64_t> i = decision_index(guides, reached, point);
    if (!i) return std::nullopt;
    return nearest(guides.sets[static_cast<std::size_t>(*i)], point);
}

Objective onward_objective(const GuidePlan& guides, std::int64_t span, const Objective& fallback) {
    // At E aim onward to N, rather than back toward E's landing point.
    const auto i = static_cast<std::size_t>(span + 1);
    if (i + 1 >= guides.points.size()) return fallback;
    const GuidePoint e = nearest(guides.sets[i], guides.points[i]), n = nearest(guides.sets[i + 1], e);
    return toward(n[0] - e[0], n[2] - e[2], fallback);
}

// Contract: docs/design/SEARCH_OBJECTIVE.md#contract
Objective AnchorScene::program_objective(const Program& program, const GuidePlan& guides,
                                         const std::vector<std::string>& anchors, const Route& route,
                                         const Envelopes* reach) const {
    const Objective& fallback = scene_.objective;
    const std::int64_t reached = audit(program, anchors).reached, first = reached + 1;
    if (first >= static_cast<std::int64_t>(guides.points.size())) return fallback;
    // An end edge's tie is broken at the solved position the program carries (its parent's, until its own solve).
    const std::vector<double>& decision = program.notes.decision_point.value();
    const GuidePoint from{decision.at(0), 0., decision.at(1)};
    const auto place = [&](std::int64_t target) {
        return nearest(end_set(program, guides, route, reach, guides.sets[static_cast<std::size_t>(target)]), from);
    };
    GuidePoint point = place(first);
    const std::optional<std::int64_t> i = decision_index(guides, reached, point);
    if (!i) return fallback;
    if (*i != first) point = place(*i);  // inside first's turn: aim past it
    // Every point of the end set is nearest the target set, so this is a nearest pair whichever point was placed.
    const GuidePoint target = nearest(guides.sets[static_cast<std::size_t>(*i)], point);
    const double dx = target[0] - point[0], dz = target[2] - point[2];
    if (std::hypot(dx, dz) <= 1e-12) return onward_objective(guides, *i - 1, fallback);
    return toward(dx, dz, fallback);
}

}  // namespace pkc

namespace pkc {
namespace {

double dist(const GuidePoint& p, const GuidePoint& point) {  // Euclidean distance
    return std::hypot(p[0] - point[0], p[1] - point[1], p[2] - point[2]);
}

bool point_less(const GuidePoint& a, const GuidePoint& b) {  // lexicographic by value
    for (std::size_t i = 0; i < 3; ++i)
        if (a[i] != b[i]) return a[i] < b[i];
    return false;
}

}  // namespace

GuidePoint nearest(const std::vector<NumBox>& cover, const GuidePoint& point) {
    if (cover.empty()) fail("Anchor has no exposed landing region");
    GuidePoint best{};
    double best_distance = 0.;
    bool found = false;
    for (const NumBox& b : cover) {
        GuidePoint p{};
        for (std::size_t a = 0; a < 3; ++a) p[a] = std::min(std::max(point[a], b[a]), b[a + 3]);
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

NumBox point_box(const GuidePoint& p) { return {p[0], p[1], p[2], p[0], p[1], p[2]}; }

bool inside(const NumBox& a, const NumBox& b) {  // a within b
    for (std::size_t k = 0; k < 3; ++k)
        if (a[k] < b[k] || b[k + 3] < a[k + 3]) return false;
    return true;
}

// Boxes that touch and share their extent on two axes, joined into one; else none.
std::optional<NumBox> joined(const NumBox& a, const NumBox& b) {
    int shared = 0;
    for (std::size_t k = 0; k < 3; ++k) {
        if (a[k] > b[k + 3] || b[k] > a[k + 3]) return std::nullopt;
        shared += a[k] == b[k] && a[k + 3] == b[k + 3];
    }
    if (shared < 2) return std::nullopt;
    NumBox out{};
    for (std::size_t k = 0; k < 3; ++k) {
        out[k] = std::min(a[k], b[k]);
        out[k + 3] = std::max(a[k + 3], b[k + 3]);
    }
    return out;
}

// The union of `pieces` without a piece inside another, and with pieces that continue one another along one axis
// joined.
std::vector<NumBox> merged(std::vector<NumBox> pieces) {
    for (bool changed = true; changed;) {
        changed = false;
        for (std::size_t a = 0; a < pieces.size() && !changed; ++a)
            for (std::size_t b = 0; b < pieces.size() && !changed; ++b) {
                if (a == b) continue;
                if (inside(pieces[b], pieces[a])) {
                    pieces.erase(pieces.begin() + static_cast<std::ptrdiff_t>(b));
                    changed = true;
                } else if (const std::optional<NumBox> j = joined(pieces[a], pieces[b])) {
                    pieces[a] = *j;
                    pieces.erase(pieces.begin() + static_cast<std::ptrdiff_t>(b));
                    changed = true;
                }
            }
    }
    return pieces;
}

}  // namespace

std::vector<NumBox> nearest_set(const std::vector<NumBox>& region, const std::vector<NumBox>& target) {
    if (region.empty()) fail("Anchor has no exposed landing region");
    std::vector<NumBox> pieces;
    double best = 0.;
    for (const NumBox& r : region)
        for (const NumBox& t : target) {
            NumBox piece{};
            std::array<double, 3> gap{};
            for (std::size_t k = 0; k < 3; ++k) {
                const double lo = std::max(r[k], t[k]), hi = std::min(r[k + 3], t[k + 3]);
                if (lo <= hi) {  // overlap
                    piece[k] = lo;
                    piece[k + 3] = hi;
                } else {  // r's end nearest t
                    piece[k] = piece[k + 3] = r[k + 3] < t[k] ? r[k + 3] : r[k];
                    gap[k] = lo - hi;
                }
            }
            const double distance = std::hypot(gap[0], gap[1], gap[2]);
            if (pieces.empty() || distance < best) {
                pieces = {piece};
                best = distance;
            } else if (distance == best) {
                pieces.push_back(piece);
            }
        }
    return merged(std::move(pieces));
}

std::vector<NumBox> contact_set(const ContactEvent& event, const std::vector<NumBox>& next, const Envelopes* reach) {
    constexpr double inf = std::numeric_limits<double>::infinity();
    const std::int64_t tick = contact_region_offset(event);
    const SpaceBox* clip = reach && tick < static_cast<std::int64_t>(reach->states.size())
                               ? &reach->states[static_cast<std::size_t>(tick)]
                               : nullptr;
    const int axis = event.axis == Axis::x ? 0 : event.axis == Axis::y ? 1 : 2;
    std::vector<NumBox> boxes, clipped;
    for (const Region& region : event.regions.value()) {
        NumBox box{-inf, -inf, -inf, inf, inf, inf};  // [x0, y0, z0, x1, y1, z1]; only the region rows bound it
        for (const ConstraintRow& row : finite_rows(axis, region, tick)) {
            const std::size_t a = row.mode == ConstraintMode::x ? 0 : 2;
            if (row.cmp == Comparison::greater_equal) box[a] = row.rhs;
            else box[a + 3] = row.rhs;
        }
        boxes.push_back(box);
        if (!clip) continue;
        box[0] = std::max(box[0], clip->x[0]);
        box[3] = std::min(box[3], clip->x[1]);
        box[2] = std::max(box[2], clip->z[0]);
        box[5] = std::min(box[5], clip->z[1]);
        if (box[0] <= box[3] && box[2] <= box[5]) clipped.push_back(box);
    }
    return nearest_set(clipped.empty() ? boxes : clipped, next);
}

GuidePoint contact_point(const ContactEvent& event, const GuidePoint& next, const Envelopes* reach) {
    return nearest(contact_set(event, {point_box(next)}, reach), next);
}

namespace {

// The terminal anchor guide point: the goal face's cover point nearest the middle of the cover bounding box's far
// edge along the objective (for a rectangular face, that edge's midpoint).
GuidePoint terminal_point(const Scene& scene, const Face& goal) {
    const std::size_t axis = scene.objective.axis == Axis::x ? 0 : 2, other = 2 - axis;
    const bool high = scene.objective.sense == ObjectiveSense::maximize;
    const NumBox box = cover_bounds(goal);
    GuidePoint point{0., goal.plane, 0.};
    point[axis] = box[high ? axis + 3 : axis];
    point[other] = (box[other] + box[other + 3]) / 2;
    return nearest(cover_boxes(goal), point);
}

// The terminal guide set: the goal face's far edge along the objective, the cover boxes that reach the cover bounding
// box's far side, each flattened onto it.
std::vector<NumBox> terminal_set(const Scene& scene, const Face& goal) {
    const std::size_t axis = scene.objective.axis == Axis::x ? 0 : 2;
    const std::size_t far = scene.objective.sense == ObjectiveSense::maximize ? axis + 3 : axis;
    const double edge = cover_bounds(goal)[far];
    std::vector<NumBox> out;
    for (NumBox b : cover_boxes(goal))
        if (b[far] == edge) {
            b[axis] = b[axis + 3] = edge;
            out.push_back(b);
        }
    return merged(std::move(out));
}

// The unit vector along (x, z), or nullopt for no length.
std::optional<std::array<double, 2>> unit(double x, double z) {
    const double length = std::hypot(x, z);
    if (length <= 1e-12) return std::nullopt;
    return std::array<double, 2>{x / length, z / length};
}

}  // namespace


GuidePlan build_guides(const Scene& scene, const FaceGoal& task, const AnchorPolicy& policy) {
    const SceneGeometry& geometry = scene_geometry(scene);
    GuidePlan plan;
    std::vector<std::string>& names = plan.anchors;
    names.push_back(geometry.start_face(scene).name);
    names.insert(names.end(), policy.anchors.begin(), policy.anchors.end());
    names.push_back(task.face);
    const std::size_t n = names.size();
    std::vector<GuidePoint>& points = plan.points;
    points.resize(n);
    points[n - 1] = terminal_point(scene, geometry.face(names[n - 1]));
    for (const std::string& name : names) plan.covers[name] = cover_boxes(geometry.face(name));
    for (std::size_t i = n - 2; i > 0; --i) points[i] = nearest(*plan.covers.find(names[i]), points[i + 1]);
    points[0] = scene.initial.position;
    std::vector<std::vector<NumBox>>& sets = plan.sets;
    sets.resize(n);
    sets[n - 1] = terminal_set(scene, geometry.face(names[n - 1]));
    for (std::size_t i = n - 2; i > 0; --i) sets[i] = nearest_set(*plan.covers.find(names[i]), sets[i + 1]);
    sets[0] = {point_box(points[0])};
    for (std::size_t i = 1; i + 1 < n; ++i) {
        const GuidePoint &s = points[i - 1], &e = points[i], &nx = points[i + 1];
        const auto incoming = unit(e[0] - s[0], e[2] - s[2]);
        const auto away = unit(e[0] - nx[0], e[2] - nx[2]);
        if (!incoming || !away) continue;
        const double dot = (*incoming)[0] * (*away)[0] + (*incoming)[1] * (*away)[1];
        const double angle = degrees(std::acos(std::max(-1., std::min(1., -dot))));
        if (angle <= policy.turnaround.degrees) continue;
        const auto normal = unit((*incoming)[0] + (*away)[0], (*incoming)[1] + (*away)[1]);
        if (!normal) continue;
        // The footprint is the anchor face's cover bounding box, in player space; the turn margin is a separate
        // heuristic on top of it.
        const NumBox box = cover_bounds(geometry.face(names[i]));
        GuideTurn turn;
        double offset = 0.;
        bool first = true;
        for (std::size_t x : {0u, 3u})
            for (std::size_t z : {2u, 5u}) {
                turn.footprint.push_back({box[x], box[z]});
                const double c = (*normal)[0] * box[x] + (*normal)[1] * box[z];
                if (first || c < offset) offset = c;
                first = false;
            }
        turn.index = static_cast<std::int64_t>(i);
        turn.anchor = names[i];
        turn.s = s;
        turn.e = e;
        turn.n = nx;
        turn.angle_degrees = angle;
        turn.normal = {(*normal)[0], (*normal)[1]};
        turn.offset = offset;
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
    for (const Support& b : scene.blocks) names.insert(b.id);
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
    // Anchors are declared as blocks and searched as their top faces (SceneGeometry::block_top).
    const SceneGeometry& geometry = scene_geometry(scene);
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
    const double degrees_value = num(at(merged, "degrees"));
    if (!(0 < degrees_value && degrees_value < 180) || num(at(merged, "spatialMargin")) < 0)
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

std::vector<EncounterGroup> encounter_groups(const std::vector<std::string>& names, const SceneGeometry& geometry) {
    const auto table = [&](const std::string& face) -> const FaceTable& { return geometry.reachable(face); };
    const auto face_of = [&](const std::string& name) -> const Face& { return geometry.face(name); };
    // The faces, of any direction, whose cover touches `name`'s.
    const auto neighbours = [&](const std::string& name) {
        std::set<std::string> out;
        for (const Face* f : face_of(name).touching) out.insert(f->name);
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
        EncounterGroup group{static_cast<std::int64_t>(first), static_cast<std::int64_t>(last), {},
                             {members.begin(), members.end()}, {landings.begin(), landings.end()}};
        for (std::size_t k = first + 1; k < std::min(last + 2, names.size()); ++k) group.anchors.push_back(names[k]);
        groups.push_back(std::move(group));
        first = last + 1;
    }
    return groups;
}

}  // namespace pkc
