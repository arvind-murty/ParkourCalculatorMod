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
#include "pkc/heuristics/stepping.hpp"
#include "pkc/search/comparison.hpp"
#include "pkc/spatial/cells.hpp"

namespace pkc {
namespace {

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

// The part of `regions` ([x0, z0, x1, z1], height unbounded) nearest `next`, each region first clipped to `reach` at
// `tick`; empty when the clip leaves none (the program can't end there). A landing's, a ceiling's, a stepping case's
// and a terminal support's face set.
std::vector<NumBox> reachable_set(const std::vector<Region>& regions, std::int64_t tick,
                                  const std::vector<NumBox>& next, const Envelopes* reach) {
    constexpr double inf = std::numeric_limits<double>::infinity();
    // A screened program's envelopes run to its end unless they contradict, and a contradicted one builds no objective.
    if (reach && tick >= static_cast<std::int64_t>(reach->states.size()))
        fail("A guide set's tick " + std::to_string(tick) + " is past the program's envelopes");
    std::vector<NumBox> boxes;
    for (const Region& r : regions) {
        NumBox box{r[0], -inf, r[1], r[2], inf, r[3]};
        if (reach) {
            const SpaceBox& clip = reach->states[static_cast<std::size_t>(tick)];
            box[0] = std::max(box[0], clip.x[0]);
            box[3] = std::min(box[3], clip.x[1]);
            box[2] = std::max(box[2], clip.z[0]);
            box[5] = std::min(box[5], clip.z[1]);
            if (box[0] > box[3] || box[2] > box[5]) continue;
        }
        boxes.push_back(box);
    }
    if (boxes.empty()) return {};
    return nearest_set(boxes, next);
}

// A stepping case's set on `face`: case_regions, nearest `next`; empty when its rows leave no rectangle there.
std::vector<NumBox> case_set(const Profile& profile, const std::vector<ConstraintRow>& rows, std::int64_t state,
                             const std::string& face, const std::vector<NumBox>& next, const Envelopes* reach) {
    return reachable_set(case_regions(profile, rows, state, face), state, next, reach);
}

}  // namespace

std::vector<Region> case_regions(const Profile& profile, const std::vector<ConstraintRow>& rows, std::int64_t state,
                                 const std::string& face) {
    const Region bounds = rows_region(rows);
    std::vector<Region> regions;
    bool chosen = false;
    for (const RegionChoice& choice : profile.region_choices.value_or(std::vector<RegionChoice>{}))
        if (choice.offset == state && choice.face == face)
            for (const auto& option : choice.options) {
                chosen = true;
                if (const std::optional<Region> part = within(rows_region(option), bounds)) regions.push_back(*part);
            }
    if (!chosen && bounds[0] <= bounds[2] && bounds[1] <= bounds[3]) regions.push_back(bounds);
    return regions;
}

AnchorScene::AnchorScene(Scene scene) : scene_(std::move(scene)), geometry_(scene_geometry(scene_)) {}

std::vector<Visit> AnchorScene::visits(const Program& program) const {
    std::vector<Visit> result;
    for (auto& [visit, _] : sourced_visits(program)) result.push_back(std::move(visit));
    return result;
}

std::vector<std::pair<Visit, AnchorScene::VisitSource>> AnchorScene::sourced_visits(const Program& program) const {
    const Profile& profile = program.profile;
    // (tick, kind, tie-break, face, source)
    std::vector<std::tuple<std::int64_t, int, std::string, std::string, VisitSource>> events;
    for (std::size_t i = 0; i < profile.contact_events.size(); ++i) {
        const ContactEvent& e = profile.contact_events[i];
        if (e.axis == Axis::y && e.direction == -1 && e.face)
            events.emplace_back(e.offset, 0, digest(to_value(e)), *e.face, VisitSource{i, {}, false});
    }
    for (std::size_t i = 0; i < profile.case_events.size(); ++i) {
        const CaseEvent& e = profile.case_events[i];
        const Stepping s = stepping(e);
        if (s.landing)
            events.emplace_back(s.landing->input, 1, s.landing->face, s.landing->face, VisitSource{{}, i, true});
        // A case visits its higher top when its position after is on or over it, airborne (a slab boost) or above it
        // (a blip-up) included; a corner case ends beside its face and a grind under one.
        if (s.after == After::top && s.face)
            events.emplace_back(e.input, 2, digest(to_value(e)), *s.face, VisitSource{{}, i, false});
    }
    std::stable_sort(events.begin(), events.end(), [](const auto& a, const auto& b) {
        return std::tie(std::get<0>(a), std::get<1>(a), std::get<2>(a)) <
               std::tie(std::get<0>(b), std::get<1>(b), std::get<2>(b));
    });
    std::vector<std::pair<Visit, VisitSource>> result{{{0, geometry_.start_face(scene_).name}, {}}};
    for (const auto& [tick, _, __, name, source] : events) result.push_back({{tick + 1, name}, source});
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

namespace {

// Whether the program holds a retained-height case (a pretend face's maker); a program without one never builds more.
bool retains_height(const Program& program) {
    return std::any_of(program.profile.case_events.begin(), program.profile.case_events.end(), [](const CaseEvent& e) {
        return retained_launch(e.movement_case, e.face, e.lower_face, e.plane).has_value();
    });
}

}  // namespace

std::optional<Launch> AnchorScene::launch_of(const Program& program) const {
    const std::optional<Visit> visit = launch(program);
    if (!visit) return std::nullopt;
    // launch(program) is the last visit; a case's is its higher top (After::top) or, for a corner case, its landing.
    const VisitSource source = retains_height(program) ? sourced_visits(program).back().second : VisitSource{};
    if (source.step) {
        const CaseEvent& e = program.profile.case_events.at(*source.step);
        if (std::optional<Launch> pretend = retained_launch(e.movement_case, e.face, e.lower_face, e.plane)) {
            if (pretend->face != visit->second) fail("A pretend face must be its case's last visit: " + visit->second);
            return pretend;
        }
    }
    return geometry_.launch_on(visit->second);
}

std::optional<Launch> AnchorScene::takeoff_launch(const Program& program) const {
    if (program.terminal_support) return Launch{*program.terminal_support, program.profile.position.back(), true};
    if (!retains_height(program)) return std::nullopt;
    const std::optional<Launch> pretend = launch_of(program);
    if (pretend && !pretend->supported && launch(program)->first == program.profile.duration) return pretend;
    return std::nullopt;
}

std::vector<Visit> AnchorScene::feet_touches(const Program& program) const {
    std::vector<Visit> result;
    for (const auto& e : program.profile.case_events) {
        const Stepping s = stepping(e);
        // An underside meets the head, not the feet.
        if (s.after != After::underside && s.face) result.emplace_back(s.state, *s.face);
        if (s.landing) result.emplace_back(s.state, s.landing->face);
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
        if ((e.type == MovementType::stepping || pkc::stepping(e).after != After::underside) && boundary <= e.input &&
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

EndSet AnchorScene::end_set(const Program& program, const GuidePlan& guides, const Route& route,
                            const Envelopes* reach, const std::vector<NumBox>& target) const {
    const Profile& profile = program.profile;
    std::vector<std::pair<Visit, VisitSource>> visited = sourced_visits(program);
    // The terminal support repeats the final landing's face; the landing's own event comes before it.
    if (program.terminal_support) visited.pop_back();
    auto [last, source] = visited.back();
    if (program.terminal_support && last.second != *program.terminal_support) {
        last = {profile.duration, *program.terminal_support};
        source = {};
    }
    const auto on_contact = [&](std::size_t i) {
        const ContactEvent& e = route.contact_events.at(i);
        return EndSet{contact_set(e, target, reach), contact_region_offset(e), e.face};
    };
    // A case's face at `state`, within every row `rows` keeps there.
    const auto on_case = [&](const std::vector<ConstraintRow>& rows, std::int64_t state, const std::string& face) {
        return EndSet{case_set(profile, rows, state, face, target, reach), state, face};
    };
    if (!profile.grounded.back()) {
        // The latest ceiling contact or grind since the last visit: the program ends under it.
        std::optional<std::size_t> ceiling, grind;
        std::int64_t latest = last.first;
        for (std::size_t i = 0; i < profile.contact_events.size(); ++i) {
            const ContactEvent& e = profile.contact_events[i];
            if (e.axis == Axis::y && e.direction == 1 && e.offset + 1 >= latest) {
                ceiling = i;
                latest = e.offset + 1;
            }
        }
        for (std::size_t i = 0; i < profile.case_events.size(); ++i) {
            const CaseEvent& e = profile.case_events[i];
            if (e.movement_case == MovementCase::grind && stepping(e).state >= latest) {
                grind = i;
                ceiling.reset();
                latest = stepping(e).state;
            }
        }
        if (ceiling) return on_contact(*ceiling);
        if (grind) {
            const CaseEvent& e = profile.case_events[*grind];
            const Stepping s = stepping(e);
            return on_case(after_rows(e, profile.position_constraints), s.state, s.face.value());
        }
    }
    if (source.contact) return on_contact(*source.contact);
    if (source.step) {
        const CaseEvent& e = profile.case_events[*source.step];
        const Stepping s = stepping(e);
        if (source.landing)
            return on_case(landing_rows(e, profile.position_constraints), s.landing->input, s.landing->face);
        return on_case(after_rows(e, profile.position_constraints), s.state, s.face.value());
    }
    // The player's exact start, before any landing: nothing for reach to bound (owner, 2026-12-17).
    if (visited.size() == 1 && last.second == visited.front().first.second) return {guides.sets.at(0), 0, std::nullopt};
    // A terminal support on another face than the last visit's: its cover where the program ends.
    const Face& face = geometry_.face(last.second);
    return {reachable_set(std::vector<Region>(face.cover.begin(), face.cover.end()), profile.duration, target, reach),
            profile.duration, last.second};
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

// Also scores one free tick past the program's end, so a landing that caps the end position still ranks its speed:
// that tick's position is the end position plus the stored velocity plus a push its free facing makes constant, the
// coast point with factor 1. An axis objective becomes its direction first (a coast objective needs a custom yaw).
Objective coasting(Objective objective) {
    if (!objective.custom_yaw) {
        const double sign = objective.sense == ObjectiveSense::maximize ? 1. : -1.;
        objective = objective.axis == Axis::x ? direction_objective(sign, 0.) : direction_objective(0., sign);
    }
    objective.coast = 1.;
    return objective;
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
ProgramAim AnchorScene::program_objective(const Program& program, const GuidePlan& guides,
                                          const std::vector<std::string>& anchors, const Route& route,
                                          const Envelopes* reach) const {
    const Objective& fallback = scene_.objective;
    const std::int64_t reached = audit(program, anchors).reached, first = reached + 1;
    if (first >= static_cast<std::int64_t>(guides.points.size())) return fallback;
    // A program on the goal keeps its aim as is: a route ranks on its position at its own final tick.
    const bool on_goal = first + 1 == static_cast<std::int64_t>(guides.points.size()) &&
                         program.terminal_support == guides.anchors.back();
    const auto coast = [&](const Objective& objective) { return on_goal ? objective : coasting(objective); };
    // An end edge's tie is broken at the solved position the program carries (its parent's, until its own solve).
    const std::vector<double>& decision = program.notes.decision_point.value();
    const GuidePoint from{decision.at(0), 0., decision.at(1)};
    const auto place = [&](std::int64_t target) {
        return end_set(program, guides, route, reach, guides.sets[static_cast<std::size_t>(target)]);
    };
    const EndSet end = place(first);
    // Out of reach toward any target: the part of a non-empty set nearest a target is never empty.
    if (end.boxes.empty()) return end;
    GuidePoint point = nearest(end.boxes, from);
    const std::optional<std::int64_t> i = decision_index(guides, reached, point);
    if (!i) return coast(fallback);
    if (*i != first) point = nearest(place(*i).boxes, from);  // inside first's turn: aim past it
    // Every point of the end set is nearest the target set, so this is a nearest pair whichever point was placed.
    const GuidePoint target = nearest(guides.sets[static_cast<std::size_t>(*i)], point);
    const double dx = target[0] - point[0], dz = target[2] - point[2];
    if (std::hypot(dx, dz) <= 1e-12) return coast(onward_objective(guides, *i - 1, fallback));
    return coast(toward(dx, dz, fallback));
}

}  // namespace pkc

namespace pkc {

std::vector<Region> contact_regions(const ContactEvent& event) {
    const std::int64_t tick = contact_region_offset(event);
    const int axis = event.axis == Axis::x ? 0 : event.axis == Axis::y ? 1 : 2;
    std::vector<Region> regions;  // only the region rows bound each, horizontally
    for (const Region& region : event.regions.value()) regions.push_back(rows_region(finite_rows(axis, region, tick)));
    return regions;
}

std::vector<NumBox> contact_set(const ContactEvent& event, const std::vector<NumBox>& next, const Envelopes* reach) {
    return reachable_set(contact_regions(event), contact_region_offset(event), next, reach);
}

GuidePoint contact_point(const ContactEvent& event, const GuidePoint& next) {
    return nearest(contact_set(event, {point_box(next)}, nullptr), next);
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
                  {"backwardRules", object({})},
                  {"solveEveryDecisionLevels", integer_value(1)},
                  {"feasibilityPolicy", text("numerical_oracle")},
                  {"observability", boolean(true)}};
    if (!is_object(value)) fail("Unsupported anchorSearch fields");
    for (const auto& [k, v] : fields(value))
        if (!get(result, k)) fail("Unsupported anchorSearch fields");
    for (const auto& [k, v] : fields(value)) put(result, k, v);
    {
        const Value& rules = at(result, "backwardRules");
        if (!is_object(rules)) fail("Unsupported backwardRules settings");
        for (const auto& [k, v] : fields(rules))
            if (k != "closer" && k != "closerMargin" && k != "arrivesAway" && k != "awayMargin")
                fail("Unsupported backwardRules settings");
        // Closer is on at 0.01 by default (user, 2026-12-09); arrives away is off.
        Object merged{{"closer", text("on")}, {"closerMargin", real(.01)}, {"arrivesAway", text("off")}};
        for (const auto& [k, v] : fields(rules)) put(merged, k, v);
        for (const auto& [rule, margin] : {std::pair{"closer", "closerMargin"}, std::pair{"arrivesAway", "awayMargin"}}) {
            const auto* mode = std::get_if<std::string>(&at(merged, rule).data);
            if (!mode || (*mode != "off" && *mode != "count" && *mode != "on"))
                fail("Backward rule modes must be 'off', 'count' or 'on'");
            const Value* given = get(merged, margin);
            if (!given) {
                if (*mode != "off") fail("A backward rule that is not off needs its margin");
                continue;
            }
            const bool finite = std::holds_alternative<std::int64_t>(given->data) ||
                                (std::holds_alternative<double>(given->data) && std::isfinite(std::get<double>(given->data)));
            if (!finite || num(*given) < 0) fail("Backward rule margins must be finite and non-negative");
        }
        put(result, "backwardRules", object(std::move(merged)));
    }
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
