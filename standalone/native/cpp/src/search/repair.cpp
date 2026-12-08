#include "pkc/search/repair.hpp"
#include "repair_internal.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "../codec.hpp"
#include "../coefficient_records.hpp"
#include "../constraints/variant_state.hpp"
#include "../program_records.hpp"
#include "result_records.hpp"
#include "../schema.hpp"
#include "pkc/canonical.hpp"
#include "pkc/constraints/avoidance.hpp"
#include "pkc/constraints/contacts.hpp"
#include "pkc/envelopes.hpp"
#include "pkc/numerics/builders.hpp"
#include "pkc/search/identity.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/scene/static_collision.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/validation/vertical.hpp"
#include "pkc/vertical.hpp"

namespace pkc {

Value to_value(const AcceptedVariant& variant) { return codec::encode(variant); }
AcceptedVariant accepted_variant_from_value(const Value& value) {
    return codec::from_value<AcceptedVariant>(value, "acceptedVariant");
}
Value to_value(const RepairBranch& branch) { return codec::encode(branch); }
Value to_value(const RepairState& state) { return codec::encode(state); }
RepairBranch repair_branch_from_value(const Value& value) { return codec::from_value<RepairBranch>(value, "branch"); }

bool operator==(const HitPathEntry& a, const HitPathEntry& b) {
    return a.begin == b.begin && a.face == b.face && a.tick == b.tick && a.rectangle == b.rectangle;
}

namespace {

// Close losers are kept only to recover when the route fails later; objectives are positions in blocks.
constexpr std::size_t kFallbackLimit = 2;
constexpr double kFallbackGap = 0.3;
// The confirmation walk stops after this many examined candidates once one is confirmed.
constexpr std::int64_t kWalkLimit = 3;
// A family keeps its best solved timings, and the repair its top clean points, up to this many (user, 2026-12-07).
constexpr std::size_t kKept = 3;

double monotonic() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

template <class T>
std::vector<T> joined(std::vector<T> a, const std::vector<T>& b) {
    a.insert(a.end(), b.begin(), b.end());
    return a;
}

bool probe_row(const ConstraintRow& row) { return row.name && row.name->rfind("checkpoint_probe:", 0) == 0; }

RepairContext repair_context(const Route& route, const RouteProfile& profile, const RepairOptions& options) {
    RepairContext out;
    out.route = {route.version,        route.initial,         route.faces,            route.inputs,
                 route.ladder_events,  route.shared_movement, route.physics_threshold, route.guide_point,
                 route.next_anchors};
    for (const ConstraintRow& row : route.constraints)
        (probe_row(row) ? out.probe_constraints : out.constraints).push_back(row);
    out.profile = profile;
    out.geometry = options.geometry;
    out.scope.scope = options.repair_scope;
    out.scope.solve_policy = {{options.stop_on_feasible}, options.optimize_goal,
                              options.rank_equal_cost, options.oracle_rejection};
    out.objective = route.guide_objective.value_or(route.objective);
    out.terminal_support_required = route.terminal_support_required.value_or(true);
    return out;
}

// Resume equality: the record's digest with -0.0 written as 0.0, so equal values match.
template <class T>
std::string comparison_key(const T& record) {
    const auto normalize = [](const auto& self, const Value& v) -> Value {
        if (const auto* d = std::get_if<double>(&v.data)) return real(*d == 0. ? 0. : *d);
        if (is_list(v)) {
            Array out;
            for (const Value& item : items(v)) out.push_back(self(self, item));
            return array(std::move(out));
        }
        if (is_object(v)) {
            Object out;
            for (const auto& [key, item] : fields(v)) out.emplace_back(key, self(self, item));
            return object(std::move(out));
        }
        return v;
    };
    return digest(normalize(normalize, codec::encode(record)));
}

// The rows without probes, names dropped.
std::set<ConstraintRow> row_keys(const std::vector<ConstraintRow>& rows) {
    std::set<ConstraintRow> out;
    for (ConstraintRow row : rows) {
        if (probe_row(row)) continue;
        row.name.reset();
        out.insert(std::move(row));
    }
    return out;
}

bool subset(const std::set<ConstraintRow>& a, const std::set<ConstraintRow>& b) {
    return std::includes(b.begin(), b.end(), a.begin(), a.end());
}

template <class T, class Tick>
std::vector<T> events_through(const std::vector<T>& events, std::int64_t n, Tick tick, bool inclusive) {
    std::vector<T> kept;
    for (const T& event : events)
        if (inclusive ? tick(event) <= n : tick(event) < n) kept.push_back(event);
    return kept;
}

template <class T>
bool prefix_equal(const std::vector<T>& before, const std::vector<T>& after) {
    if (before.size() > after.size()) return false;
    return std::equal(before.begin(), before.end(), after.begin());
}

std::string invariant_key(RepairContext context) {
    context.constraints.clear();
    context.profile = RouteProfile{};
    return comparison_key(context);
}

}  // namespace

bool compatible_repair_context(const RepairContext& previous, const RepairContext& current) {
    if (invariant_key(previous) != invariant_key(current)) return false;
    if (!subset(row_keys(previous.constraints), row_keys(current.constraints))) return false;
    if (comparison_key(previous.profile) == comparison_key(current.profile)) return true;
    const Profile &old = previous.profile.profile, &now = current.profile.profile;
    const std::int64_t n = old.duration;
    if (n > now.duration || !prefix_equal(old.position, now.position) || !prefix_equal(old.velocity, now.velocity) ||
        !prefix_equal(old.grounded, now.grounded) || !prefix_equal(old.ladder_ticks, now.ladder_ticks) ||
        !prefix_equal(old.jump, now.jump) || !prefix_equal(old.sneak, now.sneak))
        return false;
    const auto contacts = events_through(now.contacts, n, [](const VerticalContact& c) { return c.state; }, true);
    const auto events = events_through(now.contact_events, n, [](const ContactEvent& c) { return c.offset; }, false);
    auto cases = events_through(now.case_events, n, [](const CaseEvent& c) { return c.input; }, false);
    auto old_cases = old.case_events;
    for (CaseEvent& c : cases) c.anchors.clear();
    for (CaseEvent& c : old_cases) c.anchors.clear();
    if (comparison_key(old.contacts) != comparison_key(contacts) ||
        comparison_key(old.contact_events) != comparison_key(events) ||
        comparison_key(old_cases) != comparison_key(cases))
        return false;
    return subset(row_keys(old.position_constraints), row_keys(now.position_constraints));
}

// The contact conflicts of the candidate against the checks: the checked floors its position lands inside.
std::vector<ContactConflict> contact_conflicts(const std::vector<ContactCheck>& checks, const Candidate& candidate) {
    std::vector<ContactConflict> conflicts;
    for (const ContactCheck& check : checks) {
        const std::int64_t tick = check.offset;
        const std::array<double, 2>& p = candidate.positions.at(static_cast<std::size_t>(tick));
        const double x = p[0], z = p[1];
        const Region& r = check.region;
        if (r[0] < x && x < r[2] && r[1] < z && z < r[3])
            conflicts.push_back({check, tick, p});
    }
    return conflicts;
}

// The gates of the passages a variant selected: each switch at its phase, by first state.
std::vector<GateEvent> gate_timeline(const std::vector<Passage>& passages) {
    static constexpr MovementPhase kPhases[3] = {MovementPhase::y, MovementPhase::x, MovementPhase::z};
    const auto axes = [](const EncounterSide& face) {
        return face.axis == EncounterAxis::xz ? std::vector<Axis>{Axis::x, Axis::z}
                                              : std::vector<Axis>{single_axis(face.axis).value()};
    };
    std::vector<GateEvent> timeline;
    for (const Passage& passage : passages) {
        const std::vector<EncounterSide>& faces = passage.faces;
        for (std::size_t i = 0; i + 1 < faces.size() && i < passage.switch_phases.size(); ++i) {
            const EncounterSide &first = faces[i], &second = faces[i + 1];
            const std::int64_t at_phase = passage.switch_phases[i];
            const std::int64_t previous = std::max<std::int64_t>(0, at_phase - 1);
            std::int64_t first_state = std::numeric_limits<std::int64_t>::min();
            for (const auto& a : axes(first))
                for (auto s : phase_states(previous / 3, kPhases[previous % 3], a))
                    first_state = std::max(first_state, s);
            std::int64_t second_state = std::numeric_limits<std::int64_t>::max();
            for (const auto& a : axes(second))
                for (auto s : phase_states(at_phase / 3, kPhases[at_phase % 3], a))
                    second_state = std::min(second_state, s);
            timeline.push_back({passage.owner, first_state, second_state, at_phase,
                                std::string(codec::enum_name(first.axis)) + "->" + std::string(codec::enum_name(second.axis)),
                                first.axis == EncounterAxis::y || second.axis == EncounterAxis::y ? "vertical" : "horizontal"});
        }
    }
    std::stable_sort(timeline.begin(), timeline.end(), [](const GateEvent& a, const GateEvent& b) {
        return std::tie(a.first_state, a.second_state, a.owner) < std::tie(b.first_state, b.second_state, b.owner);
    });
    return timeline;
}

namespace {

// Each hit face's blockage counts over the passages around it, in first-passage order.
std::vector<BlockageUsage> blockage_usage(const std::vector<Passage>& passages) {
    std::vector<BlockageUsage> usage;
    for (const Passage& passage : passages) {
        auto found = std::find_if(usage.begin(), usage.end(),
                                  [&](const BlockageUsage& u) { return u.owner == passage.owner; });
        if (found == usage.end()) found = usage.insert(usage.end(), BlockageUsage{passage.owner});
        const BlockageCounts counts = blockage_counts(passage.faces);
        found->horizontal += counts.horizontal;
        found->vertical += counts.vertical;
        found->total += counts.total;
    }
    return usage;
}

}  // namespace

double row_slack(const ConstraintRow& row, const std::vector<std::array<double, 2>>& positions) {
    const double value = positions.at(static_cast<std::size_t>(*row.t1)).at(row.mode == ConstraintMode::x ? 0 : 1);
    return row.cmp == Comparison::less_equal ? row.rhs - value : value - row.rhs;
}

// The candidate's geometry check on the scene.
SceneCheck check_geometry(const SceneGeometry& faces, const CollisionScene& geometry, const Plan& plan,
                          const Candidate& candidate, const VerticalCheck& vertical, const SolveHooks& hooks,
                          double seconds) {
    const std::int64_t ticks = plan.ticks;
    const std::vector<std::array<double, 2>>& xz = candidate.positions;
    const std::vector<double>&y = vertical.y, &vy = vertical.vy;
    SceneCheckRequest request;
    for (std::size_t t = 0; t < std::min(xz.size(), y.size()); ++t)
        request.positions.push_back({xz[t][0], y[t], xz[t][1]});
    const std::vector<bool> ladder = plan.ladder_ticks.value_or(std::vector<bool>(ticks + 1, false));
    const VerticalSetup& config = vertical.vertical;
    const auto clamp = [](double v) { return std::max(-kCap, std::min(kCap, v)); };
    for (std::int64_t t = 0; t < ticks; ++t) {
        const auto i = static_cast<std::size_t>(t);
        double x{}, z{};
        if (candidate.raw_movement) {
            x = candidate.raw_movement->at(i)[0];
            z = candidate.raw_movement->at(i)[1];
        } else {
            x = xz.at(i + 1)[0] - xz.at(i)[0];
            z = xz.at(i + 1)[1] - xz.at(i)[1];
        }
        const bool on_ladder = ladder.at(i);
        const double move_y = vertical_move(config.threshold, config.jump_velocity.at(i), config.sneak.at(i), vy.at(i),
                                         on_ladder);
        request.movement.push_back({(on_ladder ? clamp(x) : x), move_y, (on_ladder ? clamp(z) : z)});
    }
    request.expected_ground = vertical.on_ground;
    request.contacts = plan.scene_contacts;
    // The full replay: the plan's movement with its velocities, friction, sneak and ladder ticks.
    request.sneak = plan.sneak.value_or(std::vector<bool>(ticks, false));
    request.ladder_ticks = ladder;
    request.velocities.emplace();
    for (std::size_t t = 0; t < std::min(candidate.velocity.size(), vy.size()); ++t)
        request.velocities->push_back({candidate.velocity[t][0], vy[t], candidate.velocity[t][1]});
    if (!candidate.friction) fail("A geometry check needs the candidate's friction");
    request.friction.emplace();
    for (double f : *candidate.friction) request.friction->push_back(f);
    SceneCheck checked = hooks.check_scene(faces, geometry, request, seconds);
    if (!checked.feasible && checked.clips && !checked.clips->empty()) {
        const SceneClip& clip = checked.clips->front();
        checked.face = clip.face;
        checked.rectangle = clip.rectangle;
        checked.axis = clip.axis;
        checked.direction = clip.direction;
        checked.position = clip.position;
    }
    return checked;
}

namespace {

using Yaw = std::optional<std::vector<double>>;

// A root branch's meta: the variant's family (as `family`), switch ticks, decisions with their key and corner sides.
BranchMeta variant_meta(const Variant& v, const std::string& family) {
    return {family, v.switches, v.forward, v.branch_choices, v.branch_key, v.reserve, {}, "", v.turned, v.hit_rows};
}

// The branch with its warm-start yaw, and why it ended without a verdict when `cause` is set.
RepairBranch with_yaw(RepairBranch branch, const Yaw& warm_yaw, std::optional<UnresolvedCause> cause = std::nullopt) {
    branch.warm_yaw = warm_yaw;
    branch.cause = std::move(cause);
    branch.selected.reset();
    return branch;
}

std::vector<ConstraintRow> joined_rows(std::vector<ConstraintRow> rows, const std::vector<ConstraintRow>& more) {
    rows.insert(rows.end(), more.begin(), more.end());
    return rows;
}

// A binary min-heap on (score, serial, ...) entries; serials are unique, so the rest never decides.
struct Entry {
    std::int64_t serial;
    RepairBranch branch;
};

bool entry_less(const Entry& a, const Entry& b) {
    if (a.branch.score != b.branch.score) return a.branch.score < b.branch.score;
    return a.serial < b.serial;
}

void sift_down(std::vector<Entry>& heap, std::size_t start, std::size_t pos) {  // moves the entry at `pos` up toward `start`
    Entry item = std::move(heap[pos]);
    while (pos > start) {
        const std::size_t parent = (pos - 1) >> 1;
        if (entry_less(item, heap[parent])) {
            heap[pos] = std::move(heap[parent]);
            pos = parent;
            continue;
        }
        break;
    }
    heap[pos] = std::move(item);
}

void sift_up(std::vector<Entry>& heap, std::size_t pos) {  // moves the entry at `pos` down to a leaf, then up
    const std::size_t end = heap.size(), start = pos;
    Entry item = std::move(heap[pos]);
    std::size_t child = 2 * pos + 1;
    while (child < end) {
        const std::size_t right = child + 1;
        if (right < end && !entry_less(heap[child], heap[right])) child = right;
        heap[pos] = std::move(heap[child]);
        pos = child;
        child = 2 * pos + 1;
    }
    heap[pos] = std::move(item);
    sift_down(heap, start, pos);
}

void heap_push(std::vector<Entry>& heap, Entry entry) {
    heap.push_back(std::move(entry));
    sift_down(heap, 0, heap.size() - 1);
}

Entry heap_pop(std::vector<Entry>& heap) {
    Entry last = std::move(heap.back());
    heap.pop_back();
    if (heap.empty()) return last;
    Entry top = std::move(heap[0]);
    heap[0] = std::move(last);
    sift_up(heap, 0);
    return top;
}

using Member = RepairMember;
using Family = RepairFamily;

// The accepted results a repair can use.
std::vector<AcceptedVariant> usable(const std::vector<AcceptedVariant>& accepted) {
    std::vector<AcceptedVariant> out;
    for (const AcceptedVariant& v : accepted) {
        if (v.confirmation && !*v.confirmation) continue;  // the re-solve rejected it
        out.push_back(v);
        if (v.confirmation) out.back().best = **v.confirmation;
    }
    return out;
}

// A point of the half the guide point did not favour is reserved: every choice among accepted points takes favoured
// points first, then candidate_rank as before.
bool reserved(const RouteBest& point) { return point.reserved.value_or(false); }

bool reserve_of(const std::optional<BranchMeta>& meta) { return meta && meta->reserve; }

// A point's place in every choice among points (clean or hit): favoured first, then candidate_rank.
struct Standing {
    bool reserved = false;
    CandidateRank rank;
};

Standing standing(const RouteBest& point, ObjectiveSense sense) {
    return {reserved(point), candidate_rank(point, sense)};
}

bool standing_less(const Standing& a, const Standing& b) {
    if (a.reserved != b.reserved) return !a.reserved;
    return rank_less(a.rank, b.rank);
}

bool point_less(const RouteBest& a, const RouteBest& b, ObjectiveSense sense) {
    return standing_less(standing(a, sense), standing(b, sense));
}

// Whether a point competes with `best`: a favoured one with a reserved best; in its half, one ranking at least as well
// or with its ticks and an objective within kFallbackGap.
bool competitive(const Standing& point, const Standing& best) {
    if (point.reserved != best.reserved) return !point.reserved;
    return !rank_less(best.rank, point.rank) || within_gap(point.rank, best.rank, kFallbackGap);
}

// The top points (indices into `points`, best first): the best and up to kKept in all competitive with it.
std::vector<std::size_t> top_points(const std::vector<Standing>& points) {
    std::vector<std::size_t> order(points.size());
    for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
    std::stable_sort(order.begin(), order.end(),
                     [&](std::size_t a, std::size_t b) { return standing_less(points[a], points[b]); });
    std::vector<std::size_t> out;
    for (std::size_t i : order)
        if (out.size() < kKept && (out.empty() || competitive(points[i], points[out[0]]))) out.push_back(i);
    return out;
}

// Whether a family point is one of its family's kKept best solved timings (hit or clean); a point outside a family
// (no meta, or no climb) always is.
bool kept_timing(const RepairFamily* family, const std::optional<BranchMeta>& meta) {
    if (!family || !meta) return true;
    std::vector<const RepairMember*> ranked;
    for (const auto& member : family->points)
        if (member->rank) ranked.push_back(member.get());
    std::stable_sort(ranked.begin(), ranked.end(),
                     [](const RepairMember* a, const RepairMember* b) { return rank_less(*a->rank, *b->rank); });
    for (std::size_t k = 0; k < ranked.size() && k < kKept; ++k)
        if (ranked[k]->switches == meta->switches) return true;
    return false;
}

// The alarm ticks of the result's relaxed-disk best answer (empty for any other best).
std::vector<std::int64_t> alarmed(const SolveResult& result) {
    const RouteBest& best = *result.best;
    if (best.candidate.model != CandidateModel::relaxed_disk || !result.attempts) return {};
    const std::vector<RouteAttempt>& attempts = *result.attempts;
    for (auto a = attempts.rbegin(); a != attempts.rend(); ++a)
        if (a->diagnostics)
            for (const NumericalDiagnostic& diagnostic : *a->diagnostics)
                if (diagnostic.problem_hash == best.problem_hash &&
                    diagnostic.status == NumericalStatus::feasible)
                    return diagnostic.disk && diagnostic.disk->alarm_ticks ? *diagnostic.disk->alarm_ticks
                                                                           : std::vector<std::int64_t>{};
    return {};
}

// A solved point's audit: its contact conflicts, then its vertical schedule, candidate check and scene check, each
// run only once the previous one passes.
struct PointAudit {
    std::vector<ContactConflict> conflicts;
    bool accepted = false;
    std::optional<VerticalCheck> vertical;
    std::optional<PointRejection> reason;  // why a point without conflicts failed
    std::optional<FilterVerdict> verdict;
    std::optional<SceneCheck> geometry_check;
    bool reported_acceptance = false;  // the work counted it as accepted
};

// The family point a popped branch belongs to, and the best rank its solve reached with the switches it left slack.
struct Settling {
    std::optional<BranchMeta> meta;
    std::optional<CandidateRank> rank;
    std::optional<double> objective;
    std::vector<std::int64_t> slack;
};

// The switches (by index) whose hit-face rows `positions` keep further than kSideSlack from binding.
std::vector<std::int64_t> slack_switches(const BranchMeta& meta, const std::vector<std::array<double, 2>>& positions) {
    std::vector<std::int64_t> out;
    for (std::size_t i = 0; i < meta.hit_rows.size(); ++i) {
        const std::vector<ConstraintRow>& rows = meta.hit_rows[i];
        if (!rows.empty() && std::all_of(rows.begin(), rows.end(), [&](const ConstraintRow& row) {
                return row_slack(row, positions) > kSideSlack;
            }))
            out.push_back(static_cast<std::int64_t>(i));
    }
    return out;
}

// ---- debug event fields (pkc/debug.hpp)

// A branch: its key, rows, family and switch ticks, whether it is a reserve, and the hit point that generated it.
Object branch_fields(const std::string& key, const std::vector<ConstraintRow>& rows,
                     const std::optional<BranchMeta>& meta) {
    Object out{{"branch", text(key)}, {"rows", codec::encode(rows)}, {"reserved", boolean(reserve_of(meta))}};
    if (meta) {
        out.emplace_back("family", text(meta->family));
        out.emplace_back("switches", codec::encode(meta->switches));
        out.emplace_back("origin", text(meta->origin));
    }
    return out;
}

// A solve's plan and trajectory: its jump and grounded ticks, its scene contacts [state, face, axis, direction], the
// objective, x and z per state and y per state (the vertical schedule's; null when unknown).
void add_trajectory(Object& fields, const Plan& plan, const Candidate& candidate,
                    const std::optional<std::vector<double>>& y) {
    Array jumps, grounded, contacts;
    for (std::size_t t = 0; t < plan.jump.size(); ++t)
        if (plan.jump[t]) jumps.push_back(integer_value(static_cast<std::int64_t>(t)));
    for (std::size_t t = 0; t < plan.grounded.size(); ++t)
        if (plan.grounded[t]) grounded.push_back(integer_value(static_cast<std::int64_t>(t)));
    for (const SceneContact& c : plan.scene_contacts)
        contacts.push_back(array({integer_value(c.state), c.face ? text(*c.face) : kNull, integer_value(c.axis),
                                  integer_value(c.direction)}));
    fields.emplace_back("ticks", integer_value(plan.ticks));
    fields.emplace_back("jumps", array(std::move(jumps)));
    fields.emplace_back("grounded", array(std::move(grounded)));
    fields.emplace_back("contacts", array(std::move(contacts)));
    fields.emplace_back("objective", real(candidate.objective));
    fields.emplace_back("positions", codec::encode(candidate.positions));
    fields.emplace_back("y", y ? codec::encode(*y) : kNull);
}

// What an audit made of a point that it did not accept: the reason, the contact conflicts or the scene check.
void add_rejection(Object& fields, const PointAudit& checked) {
    if (checked.reason)
        fields.emplace_back("reason", std::visit([](auto r) { return text(std::string(codec::enum_name(r))); },
                                                 *checked.reason));
    if (!checked.conflicts.empty()) {
        Array conflicts;
        for (const ContactConflict& c : checked.conflicts)
            conflicts.push_back(object({{"face", codec::encode(c.check.face)}, {"state", integer_value(c.state)},
                                        {"reason", text(std::string(codec::enum_name(c.check.reason)))}}));
        fields.emplace_back("conflicts", array(std::move(conflicts)));
    }
    if (checked.geometry_check) fields.emplace_back("sceneCheck", to_value(*checked.geometry_check));
}

class RepairLoop {
public:
    RepairLoop(const Route& route, const RouteProfile& profile, const std::vector<ContactCheck>& checks,
               const SolveHooks& hooks, const RepairOptions& options, ConstraintVariants* initial)
        : route_(route), profile_(profile), checks_(checks), hooks_(hooks), o_(options), source_(initial) {}

    SolveResult run();

private:
    // ---- closures of solve_contact_branches
    Member* point(const std::optional<BranchMeta>& meta);
    void offer(RepairBranch branch, const std::vector<Passage>* selected);
    bool exhausted(const Family& family) const;
    void visit(Member& member);
    void advance(const std::string& name);
    // The climb's debug event for one step of `name`: its members, the best, the timings it visits now and the back
    // steps it skipped.
    void debug_climb(const std::string& name, const Family& family, const Member* best,
                     const std::vector<Member*>& visiting, Array skipped) const;
    void advance_all();
    void arrive(RepairBranch branch, const std::vector<Passage>& selected, const std::optional<std::string>& source);
    void settle(const Settling& done);
    std::vector<AcceptedVariant> fallbacks() const;
    std::shared_ptr<const RepairState> snapshot();
    void publish(const std::shared_ptr<const RepairState>* state = nullptr);
    SolveResult finish(SolveResult result);
    Route build_branch(const RepairBranch& branch, const Yaw& warm_yaw) const;
    PointAudit audit_point(const RouteBest& best, const Route& branch);
    RouteBest enrich_point(const RouteBest& best, const PointAudit& checked, const Route& branch,
                           const RepairBranch& b);
    SceneCheck scene_check(const Plan& plan, const Candidate& candidate, const VerticalCheck& vertical,
                           double seconds);
    std::vector<std::size_t> walk_order() const;
    std::optional<std::optional<RouteBest>> examine(std::size_t index);
    void walk();
    bool record_hit(const RouteBest& best, const PointAudit& checked, const SceneCheck& collision, const Route& branch,
                    const RepairBranch& b);
    struct Decision {
        std::optional<std::size_t> next;   // the hit point to expand
        std::vector<std::size_t> dropped;  // the hit points it drops
        std::vector<Standing> top;         // the bar: the top clean points, best first
        std::vector<std::size_t> candidates;  // the hit points it could expand, best first
    };
    Decision next_expansion() const;
    bool expand();
    ConstraintVariants& instance(double seconds);
    VariantProfile plan_profile(const Plan& plan, const VerticalCheck& vertical) const;
    const SceneGeometry& scene();
    SolveResult best_result_fields() const;  // best_result with its aliased attempt lists materialized
    // The best result with its termination (with the budget's message, or an error), its attempts and contact attempts,
    // finished.
    SolveResult finish_best(Termination termination, const std::optional<std::string>& message = std::nullopt,
                            const std::optional<std::string>& error = std::nullopt);
    // A result without a best, with the attempt logs.
    SolveResult finish_without_best(NumericalStatus status, Termination termination,
                                    const std::optional<std::string>& message = std::nullopt,
                                    const std::optional<std::string>& error = std::nullopt);
    std::unique_ptr<ConstraintVariants> for_plan(const HitPoint& record, std::unique_ptr<ConstraintVariants::State> state,
                                                 double seconds);
    SolveResult route_search(const Route& branch, const RouteSearch& search, bool confirmation) const {
        return o_.route_search ? o_.route_search(branch, hooks_, search, confirmation) : find_route(branch, hooks_, search);
    }
    VerticalCheck vertical_check(const Route& route, const Plan& plan) const {
        return o_.vertical_check ? o_.vertical_check(route, profile_.profile, plan)
                                 : validate_vertical_schedule(route, profile_.profile, plan);
    }

    Route route_;
    RouteProfile profile_;
    std::vector<ContactCheck> checks_;
    const SolveHooks& hooks_;
    const RepairOptions& o_;
    ConstraintVariants* source_;  // the root generator; null for a finalization re-solve

    double deadline_ = 0;
    std::vector<Entry> queue_;
    std::set<std::string> seen_;
    std::int64_t serial_ = 0;
    std::vector<RepairBranch> unresolved_;
    bool source_exhausted_ = true;
    // The repair tree: each branch that clipped a face it does not avoid is a hit point; expanding one runs a repair
    // node, a generator over that face on top of the point's rows. One node runs at a time.
    std::vector<HitPoint> hit_points_;
    std::vector<RepeatedHit> repeated_hits_;  // pruned hits: the same face, tick and cover rectangle again in one path
    struct Node {
        std::size_t point;  // its hit point
        std::unique_ptr<ConstraintVariants> instance;
        std::shared_ptr<const ConstraintVariants::State> state;  // the instance's saved state
    };
    std::optional<Node> node_;
    bool concluded_ = false;  // a decision point expanded nothing, or the solve returned its first accepted point
    std::vector<std::pair<std::string, std::int64_t>> completed_node_metrics_;
    std::vector<std::pair<std::string, std::vector<Passage>>> choices_;  // by branch key
    std::vector<std::pair<std::string, std::vector<std::vector<Passage>>>> choice_alternatives_;
    bool climbing_ = false;
    std::vector<std::pair<std::string, std::unique_ptr<Family>>> families_;
    std::optional<Settling> settling_;
    RepairContext current_context_;
    bool resuming_ = false, exact_resume_ = false;
    std::int64_t resumed_branches_ = 0;
    Yaw reference_yaw_;
    std::vector<ContactAttempt> attempts_;
    std::vector<RouteAttempt> inner_attempts_;
    std::optional<SolveResult> best_result_;
    bool best_aliased_ = false;  // best_result's attempts and contactAttempts are the live lists
    std::optional<RepairBranch> best_branch_;
    std::vector<CompletedBranch> completed_;
    std::vector<AcceptedVariant> accepted_variants_;
    std::optional<RepairBranch> in_flight_, walking_, interrupted_;
    std::vector<RouteAttempt> resume_attempt_log_;
    std::vector<ContactAttempt> resume_contact_log_;

    Family* family(const std::string& name) const {
        for (const auto& [k, f] : families_)
            if (k == name) return f.get();
        return nullptr;
    }
    bool kept(const std::optional<BranchMeta>& meta) const {
        return kept_timing(meta ? family(meta->family) : nullptr, meta);
    }
    // The avoidance rows the route already carries (the program's, from earlier repairs), for the debug events.
    Value inherited_rows() const {
        std::vector<ConstraintRow> out;
        for (const ConstraintRow& row : route_.constraints)
            if (row.name && row.name->rfind("avoidance:", 0) == 0) out.push_back(row);
        return codec::encode(out);
    }
    // The optimized objective's: a guided route's `objective` is a maximizing placeholder.
    ObjectiveSense sense() const { return route_.guide_objective.value_or(route_.objective).sense; }
    static void metrics_add(std::vector<std::pair<std::string, std::int64_t>>& into, const std::string& k,
                            std::int64_t v) {
        auto found = std::find_if(into.begin(), into.end(), [&](const auto& e) { return e.first == k; });
        if (found == into.end())
            into.emplace_back(k, v);
        else
            found->second += v;
    }
    void metrics_update(std::vector<std::pair<std::string, std::int64_t>>& into,
                        const OrderedMap<std::int64_t>& metrics) const {
        for (const auto& [k, v] : metrics.items) metrics_add(into, k, v);
    }
    // The running node's generator state: its instance's, or the saved one before the instance starts.
    std::shared_ptr<const ConstraintVariants::State> node_state() const {
        if (node_->instance) return std::make_shared<const ConstraintVariants::State>(node_->instance->state());
        return node_->state;
    }
};

Member* RepairLoop::point(const std::optional<BranchMeta>& meta) {
    if (!climbing_ || !meta) return nullptr;
    Family* f = family(meta->family);
    return f ? f->point(meta->switches) : nullptr;
}

void RepairLoop::offer(RepairBranch branch, const std::vector<Passage>* selected) {
    const std::string key = branch_key(branch.rows);
    if (selected) {
        if (std::none_of(choices_.begin(), choices_.end(), [&](const auto& c) { return c.first == key; }))
            choices_.emplace_back(key, *selected);
        auto found = std::find_if(choice_alternatives_.begin(), choice_alternatives_.end(),
                                  [&](const auto& c) { return c.first == key; });
        if (found == choice_alternatives_.end()) {
            choice_alternatives_.emplace_back(key, std::vector<std::vector<Passage>>{});
            found = choice_alternatives_.end() - 1;
        }
        // Passage sets are equal when their canonical encodings are.
        const std::string id = digest(codec::encode(*selected));
        if (std::none_of(found->second.begin(), found->second.end(),
                         [&](const std::vector<Passage>& s) { return digest(codec::encode(s)) == id; }))
            found->second.push_back(*selected);
    }
    if (seen_.count(key)) return;
    seen_.insert(key);
    ++serial_;
    Member* member = point(branch.meta);
    heap_push(queue_, Entry{serial_, std::move(branch)});
    if (member) {
        member->status = MemberStatus::visited;
        ++member->pending;
    }
}

bool RepairLoop::exhausted(const Family& f) const {
    if (!f.source) return source_exhausted_;
    return !node_ || hit_points_[node_->point].key != *f.source;
}

void RepairLoop::visit(Member& member) {
    std::vector<RepairBranch> held = std::move(member.held);
    member.held.clear();
    member.status = MemberStatus::visited;
    for (RepairBranch& b : held) {
        const std::optional<std::vector<Passage>> selected = std::move(b.selected);
        b.selected.reset();
        offer(std::move(b), selected ? &*selected : nullptr);
    }
    if (!member.pending) member.status = MemberStatus::settled;
}

void RepairLoop::advance(const std::string& name) {
    // The objective is unimodal in each switch tick: climb from the best point to its held +-1 neighbours. It never
    // steps a switch back from a point whose hit-face rows its solve left slack there: the switch does not bind, so an
    // earlier one cannot do better (user, 2026-12-07).
    Family& f = *family(name);
    const bool was_done = f.done;  // a stop is a debug event once, when the family becomes done
    while (true) {
        f.done = false;
        const auto& points = f.points;
        if (std::any_of(points.begin(), points.end(), [](const auto& p) { return p->pending != 0; })) return;
        Member* best = nullptr;
        for (auto& m : f.points)
            if (m->rank && (!best || rank_less(*m->rank, *best->rank))) best = m.get();
        if (!best) {
            Member* target = nullptr;
            for (const auto& m : f.points)
                if (m->status == MemberStatus::held) {
                    target = m.get();
                    break;
                }
            if (!target) {
                f.done = exhausted(f);
                if (f.done && !was_done) debug_climb(name, f, nullptr, {}, {});
                return;
            }
            debug_climb(name, f, nullptr, {target}, {});
            visit(*target);
            continue;
        }
        std::vector<std::vector<std::int64_t>> neighbours;
        Array skipped;  // for the debug event
        const std::vector<std::int64_t>& switches = best->switches;
        for (std::size_t i = 0; i < switches.size(); ++i)
            for (std::int64_t step : {-1, 1}) {
                if (step < 0 && (f.forward || std::find(best->slack.begin(), best->slack.end(),
                                                         static_cast<std::int64_t>(i)) != best->slack.end())) {
                    if (o_.debug)
                        skipped.push_back(object({{"switch", integer_value(static_cast<std::int64_t>(i))},
                                                  {"reason", text(f.forward ? "forward" : "slack")}}));
                    continue;
                }
                std::vector<std::int64_t> moved = switches;
                moved[i] += step;
                neighbours.push_back(std::move(moved));
            }
        std::vector<Member*> held;
        for (const auto& k : neighbours)
            if (Member* m = f.point(k); m && m->status == MemberStatus::held) held.push_back(m);
        if (held.empty()) {
            f.done = std::all_of(neighbours.begin(), neighbours.end(),
                                 [&](const auto& k) { return f.point(k) != nullptr; }) ||
                     exhausted(f);
            if (f.done && !was_done) debug_climb(name, f, best, {}, std::move(skipped));
            return;
        }
        debug_climb(name, f, best, held, std::move(skipped));
        for (Member* m : held) visit(*m);
    }
}

void RepairLoop::debug_climb(const std::string& name, const Family& f, const Member* best,
                             const std::vector<Member*>& visiting, Array skipped) const {
    if (!o_.debug) return;
    Array members, visit;
    for (const auto& m : f.points)
        members.push_back(object({{"switches", codec::encode(m->switches)},
                                  {"status", codec::encode(m->status)},
                                  {"objective", codec::encode(m->objective)},
                                  {"slack", codec::encode(m->slack)}}));
    for (const Member* m : visiting) visit.push_back(codec::encode(m->switches));
    o_.debug("climb", {{"family", text(name)},
                       {"source", codec::encode(f.source)},
                       {"forward", boolean(f.forward)},
                       {"members", array(std::move(members))},
                       {"best", best ? codec::encode(best->switches) : kNull},
                       {"visit", array(std::move(visit))},
                       {"skipped", array(std::move(skipped))},
                       {"done", boolean(f.done)}});
}

void RepairLoop::advance_all() {
    std::vector<std::string> names;
    for (const auto& [k, _] : families_) names.push_back(k);
    for (const auto& name : names) advance(name);
}

void RepairLoop::arrive(RepairBranch branch, const std::vector<Passage>& selected,
                        const std::optional<std::string>& source) {
    if (!climbing_ || !branch.meta) {
        offer(std::move(branch), &selected);
        return;
    }
    const BranchMeta& meta = *branch.meta;
    const std::string family_name = meta.family;
    Family* f = family(family_name);
    if (!f) {
        families_.emplace_back(family_name, std::make_unique<Family>());
        f = families_.back().second.get();
        f->source = source;
        f->forward = meta.forward;
    }
    Member* member = f->point(meta.switches);
    if (!member) {
        auto created = std::make_shared<Member>();
        created->switches = meta.switches;
        member = created.get();
        f->points.push_back(std::move(created));
    }
    member->keys.push_back(branch_key(branch.rows));
    const bool first = f->points.size() == 1 && member->held.empty();
    if (first || member->status != MemberStatus::held) {
        offer(std::move(branch), &selected);
        return;
    }
    branch.selected = selected;
    member->held.push_back(std::move(branch));
    advance(family_name);
}

void RepairLoop::settle(const Settling& done) {
    Member* member = point(done.meta);
    if (!member) return;
    --member->pending;
    if (done.rank && (!member->rank || rank_less(*done.rank, *member->rank))) {
        member->rank = done.rank;
        member->objective = done.objective;
        member->slack = done.slack;
    }
    if (!member->pending) {
        member->status = MemberStatus::settled;
        advance(done.meta->family);
    }
}

SolveResult RepairLoop::best_result_fields() const {
    SolveResult out = *best_result_;
    if (best_aliased_) {
        out.attempts = inner_attempts_;
        out.contact_attempts = attempts_;
    }
    return out;
}

SolveResult RepairLoop::finish_best(Termination termination, const std::optional<std::string>& message,
                                    const std::optional<std::string>& error) {
    best_result_->termination = termination;
    best_result_->message = message;
    if (error) best_result_->error = *error;
    best_aliased_ = true;
    return finish(best_result_fields());
}

SolveResult RepairLoop::finish_without_best(NumericalStatus status, Termination termination,
                                            const std::optional<std::string>& message,
                                            const std::optional<std::string>& error) {
    SolveResult result;
    result.status = status;
    result.termination = termination;
    result.message = message;
    result.error = error;
    result.attempts = inner_attempts_;
    result.contact_attempts = attempts_;
    return finish(std::move(result));
}

std::vector<AcceptedVariant> RepairLoop::fallbacks() const {
    if (!best_result_ || !best_branch_) return {};
    const CandidateRank top = candidate_rank(*best_result_->best, sense());
    const std::string chosen = branch_key(best_branch_->rows);
    std::vector<std::pair<CandidateRank, const AcceptedVariant*>> close;
    const std::vector<AcceptedVariant> kept = usable(accepted_variants_);
    for (const AcceptedVariant& v : kept)
        if (v.branch != chosen) close.emplace_back(candidate_rank(v.best, sense()), &v);
    std::stable_sort(close.begin(), close.end(),
                     [&](const auto& a, const auto& b) { return point_less(a.second->best, b.second->best, sense()); });
    std::vector<AcceptedVariant> out;
    for (const auto& [rank, v] : close) {
        if (out.size() >= kFallbackLimit) break;
        if (within_gap(rank, top, kFallbackGap)) out.push_back(*v);
    }
    return out;
}

std::shared_ptr<const RepairState> RepairLoop::snapshot() {
    auto state = std::make_shared<RepairState>();
    RepairState& out = *state;
    if (best_result_) {
        SolveResult kept = *best_result_;
        kept.repair_state.reset();
        kept.repair_resume.reset();
        kept.attempts.reset();
        kept.contact_attempts.reset();
        out.accepted_result = std::move(kept);
    }
    out.context = current_context_;
    if (node_) out.node = RepairNode{static_cast<std::int64_t>(node_->point), node_state()};
    out.hit_points = hit_points_;
    out.repeated_hits = repeated_hits_;
    // Work a decision point would still do: a holder that released the reserves sets it too.
    out.expansion_due =
        !concluded_ && queue_.empty() && source_exhausted_ && !node_ && next_expansion().next.has_value();
    for (const auto& [k, v] : completed_node_metrics_) out.nodes_completed_metrics.items.emplace_back(k, v);
    std::vector<const Entry*> ordered;
    for (const auto& e : queue_) ordered.push_back(&e);
    std::stable_sort(ordered.begin(), ordered.end(), [](const Entry* a, const Entry* b) { return entry_less(*a, *b); });
    for (const Entry* e : ordered) out.pending.push_back(e->branch);
    out.unresolved = unresolved_;
    out.seen.assign(seen_.begin(), seen_.end());
    out.incumbent = best_branch_;
    out.accepted_variants = accepted_variants_;
    for (const auto& [k, f] : families_) {
        RepairFamily& family = out.families.items.emplace_back(k, *f).second;
        for (auto& member : family.points) member = std::make_shared<RepairMember>(*member);  // a copy
    }
    if (o_.rank_equal_cost) out.fallback_variants = fallbacks();
    out.in_flight = in_flight_;
    out.completed = completed_;
    out.reference_warm_yaw = reference_yaw_;
    for (const auto& [k, v] : choices_) out.interaction_choices.items.emplace_back(k, v);
    for (const auto& [k, v] : choice_alternatives_) out.interaction_alternatives.items.emplace_back(k, v);
    if (source_) out.constraint_generation = std::make_shared<const ConstraintVariants::State>(source_->state());
    out.attempt_log = joined(resume_attempt_log_, inner_attempts_);
    out.contact_log = joined(resume_contact_log_, attempts_);
    return state;
}

void RepairLoop::publish(const std::shared_ptr<const RepairState>* state) {
    if (!o_.on_progress) return;
    o_.on_progress(state ? *state : snapshot());
}

SolveResult RepairLoop::finish(SolveResult result) {
    // An unfinished walk's next candidate stays in flight: the check is unfinished and a resume re-walks. A branch a
    // cancellation or geometry deadline cut stays in flight too, so a resume repeats it.
    in_flight_ = walking_ ? walking_ : interrupted_;
    const std::shared_ptr<const RepairState> state = snapshot();
    result.repair_state = state;
    std::vector<std::pair<std::string, std::int64_t>> metrics = completed_node_metrics_;
    if (source_) metrics_update(metrics, source_->state().metrics);
    if (node_)
        if (const auto saved = node_state()) metrics_update(metrics, saved->metrics);
    std::int64_t held = 0;
    for (const auto& [_, f] : families_)
        for (const auto& m : f->points) held += static_cast<std::int64_t>(m->held.size());
    const auto count = [&](const auto& is) {
        return static_cast<std::int64_t>(std::count_if(hit_points_.begin(), hit_points_.end(), is));
    };
    AvoidanceMetrics& avoidance = result.avoidance_metrics.emplace();
    avoidance.generation_incomplete = node_ || !source_exhausted_;
    avoidance.held_unsolved = held;
    avoidance.hit_points = static_cast<std::int64_t>(hit_points_.size());
    avoidance.repeated_hits = static_cast<std::int64_t>(repeated_hits_.size());
    avoidance.repair_nodes = count([](const HitPoint& p) { return p.serial.has_value(); });
    avoidance.dropped_hits = count([](const HitPoint& p) { return p.dropped; });
    avoidance.reserved_hits = count([](const HitPoint& p) { return !p.serial && !p.dropped; });
    avoidance.reserved_accepted = static_cast<std::int64_t>(std::count_if(
        accepted_variants_.begin(), accepted_variants_.end(), [](const AcceptedVariant& v) { return reserved(v.best); }));
    avoidance.reserved_chosen = best_result_ && reserved(*best_result_->best) ? 1 : 0;
    avoidance.counts.items = std::move(metrics);
    result.repair_resume = RepairResume{o_.resume_state != nullptr, resuming_, exact_resume_, resumed_branches_};
    publish(&state);
    return result;
}

Route RepairLoop::build_branch(const RepairBranch& b, const Yaw& warm_yaw) const {
    Route branch = route_;
    branch.constraints.insert(branch.constraints.end(), b.rows.begin(), b.rows.end());
    if (warm_yaw) branch.warm_yaw = *warm_yaw;
    return branch;
}

const SceneGeometry& RepairLoop::scene() {
    if (!o_.faces) fail("A repair with scene checks needs the scene's face table");
    return *o_.faces;
}

SceneCheck RepairLoop::scene_check(const Plan& plan, const Candidate& candidate, const VerticalCheck& vertical,
                                   double seconds) {
    SceneCheck checked = check_geometry(scene(), *o_.geometry, plan, candidate, vertical, hooks_, seconds);
    if (checked.feasible || !o_.defer_last_movement || !checked.face || !checked.tick) return checked;
    // A clip in the last movement on a face past the ending rectangle waits for the next movement (user, 2026-12-06):
    // the next frame re-solves the program from t0 and repairs it knowing where the route goes on.
    const std::optional<ProgramEnding> ending =
        program_ending(variant_profile(profile_.profile), scene(), candidate.positions, plan.ticks);
    if (ending && deferred_clip(scene().face(*checked.face), *checked.tick, *ending,
                                candidate.positions.at(static_cast<std::size_t>(ending->first)))) {
        checked.feasible = true;
        checked.deferred = ending->face;
    }
    return checked;
}

PointAudit RepairLoop::audit_point(const RouteBest& best, const Route& branch) {
    PointAudit checked;
    checked.conflicts = contact_conflicts(checks_, best.candidate);
    if (!checked.conflicts.empty()) return checked;
    const VerticalCheck& vertical = checked.vertical.emplace(vertical_check(branch, best.plan));
    if (!vertical.feasible) {
        checked.reason = RepairCheckReason::vertical_schedule_mismatch;
        return checked;
    }
    const auto accept_all = [](const Plan&, const Candidate&, const VerticalCheck&) {
        FilterVerdict out;
        out.accepted = true;
        return out;
    };
    const FilterVerdict& verdict = checked.verdict.emplace(
        o_.candidate_filter ? o_.candidate_filter(best.plan, best.candidate, vertical)
                            : accept_all(best.plan, best.candidate, vertical));
    if (!verdict.accepted) {
        checked.reason = verdict.reason ? PointRejection{*verdict.reason}
                                        : PointRejection{RepairCheckReason::candidate_filter};
        return checked;
    }
    if (!o_.geometry) {
        checked.accepted = true;
        return checked;
    }
    const double remaining = deadline_ - monotonic();
    if (remaining <= 0) throw Timeout(Termination::deadline, "Geometry validation exceeded the contact budget");
    checked.accepted =
        checked.geometry_check.emplace(scene_check(best.plan, best.candidate, vertical, remaining)).feasible;
    return checked;
}

RouteBest RepairLoop::enrich_point(const RouteBest& best_in, const PointAudit& checked, const Route& branch,
                                   const RepairBranch& b) {
    RouteBest best = best_in;
    const std::string key = branch_key(b.rows);
    std::vector<Passage> described;
    for (const auto& [k, v] : choices_)
        if (k == key) described = v;
    best.alternative_rows = b.rows;
    if (reserve_of(b.meta)) best.reserved = true;
    if (b.meta) {
        best.alternative_branch_choices = b.meta->branch_choices;
        best.alternative_branch_key = b.meta->branch_key;
        if (!b.meta->turned.empty()) best.turned = b.meta->turned;
    }
    if (!best.route) best.route = branch;
    best.profile = profile_;
    best.contact_checks = checks_;
    best.passages = described;
    best.ceiling_events = branch.ceiling_events;
    best.blockage_timeline = gate_timeline(described);
    best.blockage_usage = blockage_usage(described);
    const VerticalCheck& vertical = checked.vertical.value();
    best.vertical = vertical.vertical;
    best.selected_interactions = described;
    best.selected_interaction_alternatives = std::vector<std::vector<Passage>>{described};
    for (const auto& [k, v] : choice_alternatives_)
        if (k == key) best.selected_interaction_alternatives = v;
    best.candidate.y = vertical.y;
    best.candidate.vy = vertical.vy;
    best.candidate.on_ground = vertical.on_ground;
    if (o_.candidate_filter) best.corridor_check = checked.verdict;
    if (checked.geometry_check) best.geometry_check = *checked.geometry_check;
    return best;
}

std::vector<std::size_t> RepairLoop::walk_order() const {
    // The relaxed candidates of the families' kept timings, best first.
    std::vector<std::size_t> out;
    for (std::size_t i = 0; i < accepted_variants_.size(); ++i)
        if (kept(accepted_variants_[i].state.meta)) out.push_back(i);
    std::stable_sort(out.begin(), out.end(), [&](std::size_t a, std::size_t b) {
        return point_less(accepted_variants_[a].best, accepted_variants_[b].best, sense());
    });
    return out;
}

std::optional<std::optional<RouteBest>> RepairLoop::examine(std::size_t index) {
    // The post-alarm pipeline's confirmation of an alarmed candidate's own branch, whose point must pass the same
    // audit: the confirmed point, null when rejected, or nothing when there was no budget to run it. A confirmed point
    // that clips a face is a hit point, as at the relaxed audit.
    const RepairBranch saved = accepted_variants_[index].state;
    const std::optional<RouteBest> rejected;
    if (deadline_ - monotonic() <= 0 || hooks_.is_cancelled()) return std::nullopt;
    if (hooks_.work_check) {
        try {
            hooks_.work_check();
        } catch (const Timeout&) {
            return std::nullopt;
        }
    }
    const Route branch = build_branch(saved, saved.warm_yaw);
    RouteSearch search;
    search.seconds = deadline_ - monotonic();
    search.candidate_seconds = o_.candidate_seconds;
    search.retries = o_.retries;
    search.optimize_goal = o_.optimize_goal;
    search.stop_on_feasible = o_.stop_on_feasible;
    search.numerical = o_.confirm;
    const SolveResult result = route_search(branch, search, true);
    if (result.attempts)
        inner_attempts_.insert(inner_attempts_.end(), result.attempts->begin(), result.attempts->end());
    const NumericalStatus status = result.status;
    if (status == NumericalStatus::cancelled || status == NumericalStatus::error) return std::nullopt;
    // This confirmation's debug event: the relaxed point it confirms, and what the confirmed solve and its audit gave.
    const auto debug_confirmation = [&](const char* outcome, const PointAudit* checked, Object extra = {}) {
        if (!o_.debug) return;
        const AcceptedVariant& relaxed = accepted_variants_[index];
        Object fields = branch_fields(relaxed.branch, saved.rows, saved.meta);
        fields.emplace_back("inherited", inherited_rows());
        fields.emplace_back("relaxedObjective", real(relaxed.best.candidate.objective));
        fields.emplace_back("alarmTicks", codec::encode(relaxed.alarm_ticks));
        fields.emplace_back("status", codec::encode(result.status));
        fields.emplace_back("termination", codec::encode(result.termination));
        fields.emplace_back("outcome", text(outcome));
        for (auto& e : extra) fields.push_back(std::move(e));
        if (checked) add_rejection(fields, *checked);
        if (result.best)
            add_trajectory(fields, result.best->plan, result.best->candidate,
                           checked && checked->vertical ? std::optional<std::vector<double>>{checked->vertical->y}
                                                        : result.best->candidate.y);
        o_.debug("confirmation", std::move(fields));
    };
    if (!result.best) {
        const std::string& variant_branch = accepted_variants_[index].branch;
        for (CompletedBranch& c : completed_)
            if (c.branch == variant_branch) {
                c.oracle_rejected = true;
                break;
            }
        debug_confirmation("no_point", nullptr);
        return rejected;
    }
    PointAudit checked;
    try {
        checked = audit_point(*result.best, branch);
    } catch (const Unsupported&) {
        throw;
    } catch (const std::invalid_argument&) {
        return std::nullopt;
    } catch (const std::runtime_error&) {  // Timeout included
        return std::nullopt;
    }
    if (!checked.accepted) {
        if (checked.conflicts.empty() && !checked.reason && checked.geometry_check && checked.geometry_check->face) {
            const bool repairable = record_hit(*result.best, checked, *checked.geometry_check, branch, saved);
            debug_confirmation("hit", &checked, {{"repeat", boolean(!repairable)},
                                                 {"hit", repairable ? codec::encode(hit_points_.back().hit) : kNull}});
        } else {
            debug_confirmation("rejected", &checked);
        }
        return rejected;
    }
    debug_confirmation("confirmed", &checked);
    return std::optional<RouteBest>{enrich_point(*result.best, checked, branch, saved)};
}

void RepairLoop::walk() {
    // Confirm the kept candidates once, in relaxed rank order: an unalarmed point is accepted as is, an alarmed one by
    // the post-alarm pipeline's confirmation (examine), so the top points are confirmed ones. Once one is confirmed it
    // stops after the walk limit, or at a relaxed candidate not competitive with the best confirmed point: a
    // confirmation never ranks better than its relaxed point, so that one cannot join the top points. With none
    // confirmed it keeps walking.
    std::optional<std::pair<RouteBest, std::size_t>> incumbent;
    std::int64_t examined = 0;
    const std::vector<std::size_t> order = walk_order();
    const char* stop = "end";  // for the debug event
    for (std::size_t index : order) {
        if (incumbent && (examined >= kWalkLimit || !competitive(standing(accepted_variants_[index].best, sense()),
                                                                 standing(incumbent->first, sense())))) {
            stop = examined >= kWalkLimit ? "limit" : "not_competitive";
            break;
        }
        std::optional<RouteBest> point = accepted_variants_[index].best;
        if (!accepted_variants_[index].alarm_ticks.empty()) {
            if (!accepted_variants_[index].confirmation) {
                std::optional<std::optional<RouteBest>> outcome = examine(index);
                if (!outcome) {
                    walking_ = accepted_variants_[index].state;
                    stop = "no_budget";
                    break;
                }
                accepted_variants_[index].confirmation = std::move(outcome);
            }
            point = *accepted_variants_[index].confirmation;
        }
        ++examined;
        if (point && (!incumbent || point_less(*point, incumbent->first, sense()))) incumbent.emplace(*point, index);
    }
    if (o_.debug) {
        Array points;
        for (std::size_t index : order) {
            const AcceptedVariant& v = accepted_variants_[index];
            Object point = branch_fields(v.branch, v.state.rows, v.state.meta);
            point.emplace_back("objective", real(v.best.candidate.objective));
            point.emplace_back("alarmed", boolean(!v.alarm_ticks.empty()));
            // Confirmed objective; null when the confirmation found no point; absent while unconfirmed.
            if (v.confirmation)
                point.emplace_back("confirmed", *v.confirmation ? real((*v.confirmation)->candidate.objective) : kNull);
            points.push_back(object(std::move(point)));
        }
        o_.debug("walk", {{"order", array(std::move(points))},
                          {"examined", integer_value(examined)},
                          {"stop", text(stop)},
                          {"incumbent", incumbent ? text(accepted_variants_[incumbent->second].branch) : kNull}});
    }
    if (!incumbent) {
        best_result_.reset();
        best_branch_.reset();
        return;
    }
    RouteBest point = incumbent->first;
    best_branch_ = with_yaw(accepted_variants_[incumbent->second].state, Yaw{point.candidate.yaw});
    best_result_ = SolveResult{};
    best_result_->status = NumericalStatus::feasible;
    best_result_->best = std::move(point);
    best_result_->termination = Termination::validated_incumbent;
    best_aliased_ = false;
}

bool RepairLoop::record_hit(const RouteBest& best, const PointAudit& checked, const SceneCheck& collision,
                            const Route& branch, const RepairBranch& b) {
    // Every clip makes the branch a hit point, which the decision points may expand into a repair node avoiding that
    // face, a face the path already avoids included (an option holds one position, so the player can meet it again).
    // The same face, hit tick and cover rectangle again in one path means the repair did not move the hit: that
    // branch is pruned (false) and logged in repeatedHits.
    const Face& face = scene().face(collision.face.value());
    const std::int64_t rectangle = collision.rectangle.value();
    const std::int64_t tick = collision.tick.value();
    const std::array<double, 3>& position = collision.position.value();
    const Obstacle hit = source_ ? source_->obstacle_key(face.name, tick, position)
                                 : obstacle_key(plan_profile(best.plan, checked.vertical.value()),
                                                best.plan.ticks, face.name, tick, position);
    const HitPathEntry entry{hit.begin, hit.face, hit.tick, rectangle};
    const std::vector<HitPathEntry> path = b.meta ? b.meta->path : std::vector<HitPathEntry>{};
    const std::string key = branch_key(b.rows);
    if (std::find(path.begin(), path.end(), entry) != path.end()) {
        repeated_hits_.push_back({entry, path, key});
        return false;
    }
    HitPoint record;
    record.key = key;
    record.origin = b.meta ? b.meta->origin : "";
    record.hit = hit;
    record.rectangle = rectangle;
    record.path = joined(path, {entry});
    record.score = b.score;
    record.rows = b.rows;
    record.meta = b.meta;
    for (const auto& [k, v] : choices_)
        if (k == key) record.selected = v;
    record.warm_yaw = best.candidate.yaw;
    record.rank = candidate_rank(best, sense());
    record.reserved = reserve_of(b.meta);
    if (!source_) {  // a finalization node rebuilds its generator from the clipped plan (for_plan)
        record.route = branch;
        record.plan = best.plan;
        record.vertical = checked.vertical;
        record.candidate = best.candidate;
        record.collision = collision;
    }
    if (settling_) {  // the climb ranks a hit timing by its objective, as a clean one
        settling_->rank = record.rank;
        settling_->objective = best.candidate.objective;
        settling_->slack = slack_switches(*settling_->meta, best.candidate.positions);
    }
    hit_points_.push_back(std::move(record));
    return true;
}

RepairLoop::Decision RepairLoop::next_expansion() const {
    // The decision point, once every family is settled. The bar is the top clean points of the families' kept timings.
    // An unexpanded hit point of a kept timing that competes with the best of them and ranks no worse than the third
    // is a candidate; any other is dropped, or waits as a reserve when reserved (user, 2026-12-07). A hit point's
    // objective is that of a solve that ignored the face it hit and its descendants only add rows, so a dropped one
    // cannot produce a clean point in the top points. The next to expand is a candidate competing with the best point
    // overall (clean or candidate), from the most recently expanded node first (a DFS), best first.
    std::vector<Standing> clean;
    for (const AcceptedVariant& v : usable(accepted_variants_))
        if (kept(v.state.meta)) clean.push_back(standing(v.best, sense()));
    std::vector<Standing> top;
    for (std::size_t i : top_points(clean)) top.push_back(clean[i]);
    Decision out;
    std::vector<std::pair<Standing, std::size_t>> candidates;
    for (std::size_t i = 0; i < hit_points_.size(); ++i) {
        const HitPoint& p = hit_points_[i];
        if (p.serial || p.dropped) continue;
        const Standing point{p.reserved, p.rank};
        if (kept(p.meta) &&
            (top.empty() || (competitive(point, top[0]) && !(top.size() == kKept && standing_less(top.back(), point)))))
            candidates.emplace_back(point, i);
        else if (!p.reserved)
            out.dropped.push_back(i);
    }
    out.top = top;
    if (candidates.empty()) return out;
    std::stable_sort(candidates.begin(), candidates.end(),
                     [](const auto& a, const auto& b) { return standing_less(a.first, b.first); });
    for (const auto& c : candidates) out.candidates.push_back(c.second);
    const Standing best = !top.empty() && standing_less(top[0], candidates[0].first) ? top[0] : candidates[0].first;
    const auto serial_of = [&](const std::string& origin) -> std::int64_t {
        for (const HitPoint& p : hit_points_)
            if (p.key == origin) return p.serial.value();
        return 0;  // the root
    };
    std::int64_t chosen_serial = -1;
    for (const auto& [point, i] : candidates)
        if (competitive(point, best))
            if (const std::int64_t serial = serial_of(hit_points_[i].origin); serial > chosen_serial) {
                out.next = i;
                chosen_serial = serial;
            }
    return out;
}

bool RepairLoop::expand() {
    const Decision decision = next_expansion();
    for (std::size_t i : decision.dropped) hit_points_[i].dropped = true;
    if (o_.debug && !(decision.candidates.empty() && decision.dropped.empty())) {  // a decision with nothing to decide
        const auto hit_point = [&](std::size_t i) {
            const HitPoint& p = hit_points_[i];
            return object({{"hitPoint", text(p.key)},
                           {"origin", text(p.origin)},
                           {"hit", codec::encode(p.hit)},
                           {"rank", codec::encode(p.rank)},
                           {"reserved", boolean(p.reserved)}});
        };
        Array top, candidates, dropped;
        for (const Standing& s : decision.top)
            top.push_back(object({{"rank", codec::encode(s.rank)}, {"reserved", boolean(s.reserved)}}));
        for (std::size_t i : decision.candidates) candidates.push_back(hit_point(i));
        for (std::size_t i : decision.dropped) dropped.push_back(hit_point(i));
        o_.debug("decision", {{"top", array(std::move(top))},
                              {"candidates", array(std::move(candidates))},
                              {"dropped", array(std::move(dropped))},
                              {"next", decision.next ? text(hit_points_[*decision.next].key) : kNull}});
    }
    if (!decision.next) return false;
    std::int64_t serial = 0;
    for (const HitPoint& p : hit_points_)
        if (p.serial) serial = std::max(serial, *p.serial);
    hit_points_[*decision.next].serial = serial + 1;
    node_ = Node{*decision.next, nullptr, nullptr};
    return true;
}

ConstraintVariants& RepairLoop::instance(double seconds) {
    Node& node = *node_;
    if (!node.instance) {
        const HitPoint& record = hit_points_[node.point];
        std::unique_ptr<ConstraintVariants::State> saved;
        if (node.state) saved = std::make_unique<ConstraintVariants::State>(*node.state);
        node.instance = source_ ? source_->child(record.hit, record.rows, record.meta ? record.meta->turned : SideKey{},
                                                 std::move(saved))
                                : for_plan(record, std::move(saved), seconds);
    }
    return *node.instance;
}

VariantProfile RepairLoop::plan_profile(const Plan& plan, const VerticalCheck& vertical) const {
    // A finalization repair's generator profile: the vertical schedule and the plan's scene contacts.
    VariantProfile profile;
    static constexpr Axis kAxes[] = {Axis::x, Axis::y, Axis::z};
    for (const SceneContact& c : plan.scene_contacts) {
        ContactEvent& e = profile.contact_events.emplace_back();
        e.axis = kAxes[c.axis];
        e.direction = c.direction;
        e.offset = c.state - 1;
        e.role = c.axis == 1 && c.direction == -1 ? ContactRole::landing : ContactRole::contact;
        e.plane = c.plane;
        e.face = c.face;
    }
    profile.grounded = vertical.on_ground;
    profile.case_events = profile_.profile.case_events;
    return profile;
}

std::unique_ptr<ConstraintVariants> RepairLoop::for_plan(const HitPoint& record,
                                                         std::unique_ptr<ConstraintVariants::State> state,
                                                         double seconds) {
    // The root generator's builder for a collision repair of the record's plan, its inputs rebuilt from the record
    // (completed numerical requests and the generation cursor are not).
    const Route& typed_route = record.route.value();
    const Plan& typed_plan = record.plan.value();
    const VerticalCheck& vertical = record.vertical.value();
    const std::int64_t ticks = typed_plan.ticks;
    const Coefficients coefficients = hooks_.compile(coefficient_request(typed_route, typed_plan), seconds);
    Model analysed = plan_model(typed_route, typed_plan, coefficients, typed_route.initial);
    analysed.vertical = vertical.vertical;
    analysed.ladder_ticks = typed_plan.ladder_ticks.value_or(std::vector<bool>(ticks + 1, false));
    VariantInputs inputs;
    inputs.profile = plan_profile(typed_plan, vertical);
    inputs.route = typed_route;
    inputs.route.contact_events = inputs.profile.contact_events;
    inputs.route.ladder_events.clear();
    inputs.geometry = o_.faces;
    inputs.envelopes = reachable_envelopes(analysed, vertical.y, std::nullopt);
    inputs.envelopes.model = analysed;
    inputs.through = ticks;
    inputs.reference = {record.candidate.value().positions};
    inputs.objective = inputs.route.guide_objective.value_or(inputs.route.objective);
    inputs.guide_point = inputs.route.guide_point;
    inputs.next_anchors = inputs.route.next_anchors;
    inputs.refine = true;  // as the enumerate-everything repair it replaced: screens refine with the disk relaxation
    inputs.fixed = record.rows;
    inputs.turned = o_.turned;
    inputs.debug = o_.debug;
    if (record.meta) inputs.turned.insert(inputs.turned.end(), record.meta->turned.begin(), record.meta->turned.end());
    const double deadline = deadline_;
    const SolveHooks& hooks = hooks_;
    inputs.check = [&hooks, deadline] {
        if (hooks.is_cancelled()) throw Timeout(Termination::cancelled);
        if (hooks.work_check) hooks.work_check();
        if (monotonic() >= deadline) throw Timeout(Termination::constraint_generation_deadline);
    };
    return std::make_unique<ConstraintVariants>(std::move(inputs), Obstacles{record.hit}, std::move(state));
}

SolveResult RepairLoop::run() {
    deadline_ = monotonic() + o_.seconds;
    source_exhausted_ = !source_ || source_->exhausted();
    climbing_ = o_.climb_families && o_.rank_equal_cost;
    current_context_ = repair_context(route_, profile_, o_);
    const RepairState* resume = o_.resume_state.get();
    resuming_ = resume && resume->version == 4 && resume->context &&
                compatible_repair_context(*resume->context, current_context_);
    exact_resume_ = resuming_ && comparison_key(*resume->context) == comparison_key(current_context_);
    if (exact_resume_) {
        for (const auto& [k, v] : resume->nodes_completed_metrics.items) metrics_add(completed_node_metrics_, k, v);
        hit_points_ = resume->hit_points;
        repeated_hits_ = resume->repeated_hits;
        if (resume->node) node_ = Node{static_cast<std::size_t>(resume->node->point), nullptr, resume->node->state};
        seen_.insert(resume->seen.begin(), resume->seen.end());
        resume_attempt_log_ = resume->attempt_log;
        resume_contact_log_ = resume->contact_log;
    }
    if (resuming_) reference_yaw_ = resume->reference_warm_yaw;

    if (resuming_) {
        choices_ = resume->interaction_choices.items;
        choice_alternatives_ = resume->interaction_alternatives.items;
        if (climbing_)
            for (const auto& [k, saved] : resume->families.items) {
                auto f = std::make_unique<Family>(saved);
                for (auto& m : f->points) {
                    m = std::make_shared<Member>(*m);  // the saved state stays unchanged
                    m->pending = 0;
                }
                families_.emplace_back(k, std::move(f));
            }
        std::vector<RepairBranch> all = resume->pending;
        const std::size_t pending = all.size();
        if (resume->in_flight) all.push_back(*resume->in_flight);
        // Unresolved branches are infeasible: a log, never retried (user, 2026-11-23).
        unresolved_.insert(unresolved_.end(), resume->unresolved.begin(), resume->unresolved.end());
        // Floor at max(scores, 0) + 1, keeping the first maximal value.
        double floor = pending == 0 ? 0. : all[0].score;
        for (std::size_t i = 0; i < pending; ++i) floor = std::max(floor, all[i].score);
        if (pending != 0) floor = std::max(floor, 0.);
        floor = floor + 1.;
        // An accepted branch left in flight is an unfinished walk's candidate: keep its result, re-walk.
        std::vector<std::string> restored;
        if (exact_resume_)
            for (const AcceptedVariant& v : resume->accepted_variants) restored.push_back(v.branch);
        for (std::size_t index = 0; index < all.size(); ++index) {
            RepairBranch saved = all[index];
            const std::string key = branch_key(saved.rows);
            if (std::find(restored.begin(), restored.end(), key) != restored.end()) continue;
            restored.push_back(key);
            seen_.erase(key);
            if (index >= pending) saved.score = floor + saved.score;
            saved.cause.reset();
            saved.selected.reset();
            offer(std::move(saved), nullptr);
        }
        resumed_branches_ = static_cast<std::int64_t>(queue_.size());
        advance_all();
    }
    auto min_score_less_one = [&] {  // min(queued scores, 0) - 1 over the heap order
        double m = 0.;
        bool first = true;
        for (const auto& e : queue_) {
            m = first ? e.branch.score : std::min(m, e.branch.score);
            first = false;
        }
        m = first ? 0. : std::min(m, 0.);
        return m - 1.;
    };
    const Yaw route_yaw{route_.warm_yaw};
    if (!exact_resume_ && !source_)
        offer(RepairBranch{min_score_less_one(), {}, route_yaw, {}, {}, {}}, nullptr);

    if (exact_resume_) {
        best_result_ = resume->accepted_result;
        best_branch_ = resume->incumbent;
        completed_ = resume->completed;
        accepted_variants_ = resume->accepted_variants;
    }
    if (best_result_) {
        const RouteBest& saved_best = *best_result_->best;
        const VerticalCheck valid = vertical_check(route_, saved_best.plan);
        bool accepted = valid.feasible;
        if (accepted && o_.candidate_filter)
            accepted = o_.candidate_filter(saved_best.plan, saved_best.candidate, valid).accepted;
        if (accepted && o_.geometry)
            accepted = scene_check(saved_best.plan, saved_best.candidate, valid, o_.seconds).feasible;
        if (!accepted) {
            best_result_.reset();
            best_branch_.reset();
            seen_.erase(branch_key({}));
            offer(RepairBranch{-1., {}, route_yaw, {}, {}, {}}, nullptr);
        }
    }

    Termination termination = Termination::contact_search_exhausted;
    std::optional<std::string> message;
    while (true) {
        if (settling_) {
            const Settling done = std::move(*settling_);
            settling_.reset();
            settle(done);
        }
        // Nothing left to pull: every family is settled, so a decision point expands the next hit point or ends. Ending
        // walks the kept candidates; a confirmation that clipped a face added a hit point, so the repair goes on.
        if (queue_.empty() && source_exhausted_ && !node_ && !expand()) {
            if (o_.confirm && o_.rank_equal_cost) {
                const std::size_t hits = hit_points_.size();
                walk();
                if (hit_points_.size() > hits) continue;
            }
            concluded_ = true;
            break;
        }
        in_flight_.reset();
        publish();
        if (hooks_.is_cancelled()) {
            if (best_result_) return finish_best(Termination::cancelled);
            return finish_without_best(NumericalStatus::cancelled, Termination::cancelled);
        }
        if (hooks_.work_check) {
            try {
                hooks_.work_check();
            } catch (const Timeout& error) {
                termination = error.termination;
                message = error.message;
                break;
            }
        }
        const double remaining = deadline_ - monotonic();
        if (remaining <= 0) {
            termination = Termination::deadline;
            break;
        }
        if (node_ && queue_.empty()) {
            std::optional<Variant> variant;
            try {
                variant = instance(remaining).next();
                node_->state = std::make_shared<const ConstraintVariants::State>(node_->instance->state());
            } catch (const Timeout& error) {
                if (node_->instance)
                    node_->state = std::make_shared<const ConstraintVariants::State>(node_->instance->state());
                termination = error.termination;
                message = error.message;
                break;
            }
            const HitPoint& record = hit_points_[node_->point];
            if (!variant) {
                const std::shared_ptr<const ConstraintVariants::State>& state = node_->state;
                if (state) metrics_update(completed_node_metrics_, state->metrics);
                if (state && !state->uncertain_interactions.empty()) {
                    RepairBranch unknown{record.score, record.rows, Yaw{record.warm_yaw}, record.meta,
                                         BranchCause::uncertain_interactions, {}};
                    const std::string key = branch_key(unknown.rows);
                    if (std::none_of(unresolved_.begin(), unresolved_.end(), [&](const RepairBranch& b) {
                            return branch_key(b.rows) == key;
                        }))
                        unresolved_.push_back(std::move(unknown));
                }
                node_.reset();
                advance_all();
                continue;
            }
            // A node's variant carries the path's rows (the generator's fixed rows) and choices.
            const Variant& v = *variant;
            const std::string source_key = record.key;
            const std::vector<BranchChoice> choices =
                joined(record.meta ? record.meta->branch_choices : std::vector<BranchChoice>{}, v.branch_choices);
            const BranchMeta meta{digest(array({text(source_key), text(v.family)})),
                                  v.switches,
                                  v.forward,
                                  choices,
                                  digest(codec::encode(choices)),
                                  v.reserve || reserve_of(record.meta),
                                  record.path,
                                  source_key,
                                  joined(record.meta ? record.meta->turned : SideKey{}, v.turned),
                                  v.hit_rows};
            const double score = record.score + static_cast<double>(v.score) * 1e-9;
            const std::vector<Passage> selected = joined(record.selected, v.selected_passages);
            arrive(RepairBranch{score, v.rows, Yaw{record.warm_yaw}, meta, {}, {}}, selected,
                   std::optional<std::string>{source_key});
            continue;
        }
        if (source_ && !source_exhausted_ && queue_.empty()) {
            std::optional<Variant> variant;
            try {
                variant = source_->next();
            } catch (const Timeout& error) {
                termination = error.termination;
                message = error.message;
                break;
            }
            if (!variant) {
                source_exhausted_ = true;
                advance_all();
            } else {
                const Variant& v = *variant;
                const bool reference = reference_yaw_ && !reference_yaw_->empty();
                arrive(RepairBranch{min_score_less_one(), v.rows,
                                    reference ? reference_yaw_ : route_yaw, variant_meta(v, v.family), {}, {}},
                       v.selected_passages, {});
            }
            if (queue_.empty()) continue;
        }
        // Generation can consume the remaining budget: leave the next branch queued instead of dispatching it into an
        // unstarted unknown attempt.
        if (hooks_.work_check) {
            try {
                hooks_.work_check();
            } catch (const Timeout& error) {
                termination = error.termination;
                message = error.message;
                break;
            }
        }
        if (monotonic() >= deadline_) {
            termination = Termination::deadline;
            break;
        }
        const RepairBranch popped = heap_pop(queue_).branch;
        double score = popped.score;
        const std::vector<ConstraintRow>& rows = popped.rows;
        Yaw proposal_yaw = popped.warm_yaw;
        const std::optional<BranchMeta>& meta = popped.meta;
        in_flight_ = popped;
        if (point(meta)) settling_ = Settling{meta, {}, {}};
        publish();
        const std::string key = branch_key(rows);
        const Route branch = build_branch(popped, reference_yaw_ ? reference_yaw_ : proposal_yaw);
        // Equal facings with different relaxed accelerations are different trajectories.
        using AuditKey = std::tuple<std::int64_t, std::vector<double>, std::optional<std::vector<std::array<double, 2>>>>;
        std::vector<std::pair<AuditKey, std::shared_ptr<PointAudit>>> audit_cache;
        std::vector<std::string> audit_errors;
        auto audit = [&](const RouteBest& best) -> std::shared_ptr<PointAudit> {
            AuditKey k{best.plan.ticks, best.candidate.yaw, best.candidate.controls};
            for (const auto& [cached_key, cached] : audit_cache)
                if (cached_key == k) return cached;
            auto checked = std::make_shared<PointAudit>(audit_point(best, branch));
            audit_cache.emplace_back(std::move(k), checked);
            return checked;
        };
        auto retain = [&](const RouteBest& best) {
            proposal_yaw = Yaw{best.candidate.yaw};
            RouteBest marked = best;
            if (reserve_of(meta)) marked.reserved = true;
            if (best_result_ && !point_less(marked, *best_result_->best, sense())) return;
            std::shared_ptr<PointAudit> checked;
            try {
                checked = audit(best);
            } catch (const Unsupported&) {
                throw;
            } catch (const std::invalid_argument& error) {
                audit_errors.push_back(error.what());
                return;
            } catch (const std::runtime_error& error) {  // Timeout included
                audit_errors.push_back(error.what());
                return;
            }
            if (!checked->accepted) return;
            RouteBest accepted = enrich_point(best, *checked, branch, popped);
            const Yaw yaw{accepted.candidate.yaw};
            reference_yaw_ = yaw;
            best_branch_ = with_yaw(popped, yaw);
            if (hooks_.work_accepted) {
                hooks_.work_accepted();
                checked->reported_acceptance = true;
            }
            best_result_ = SolveResult{};
            best_result_->status = NumericalStatus::feasible;
            best_result_->best = std::move(accepted);
            best_result_->termination = Termination::validated_incumbent;
            best_result_->attempts.emplace();
            best_result_->contact_attempts.emplace();
            best_aliased_ = true;
            publish();
        };
        RouteSearch search;
        search.seconds = remaining;
        search.candidate_seconds = o_.candidate_seconds;
        search.retries = o_.retries;
        search.optimize_goal = o_.optimize_goal;
        search.stop_on_feasible = o_.stop_on_feasible;
        search.numerical = o_.numerical;
        search.on_candidate = retain;
        SolveResult result = route_search(branch, search, false);
        const std::vector<RouteAttempt> tried = result.attempts.value_or(std::vector<RouteAttempt>{});
        inner_attempts_.insert(inner_attempts_.end(), tried.begin(), tried.end());
        const bool has_best = result.best.has_value();
        CompletedBranch completion{key, rows, result.status,
                                   has_best ? BranchValidation::not_run : BranchValidation::no_candidate,
                                   {}, {}, {}, {}};
        for (const RouteAttempt& a : tried)
            if (a.problem_hash) completion.problem_hashes.push_back(*a.problem_hash);
        completed_.push_back(completion);
        auto update_completion = [&](const CompletedBranch& c) { completed_.back() = c; };
        if (has_best) proposal_yaw = Yaw{result.best->candidate.yaw};
        std::shared_ptr<PointAudit> checked;
        try {
            if (has_best) {
                checked = audit(*result.best);
                auto& validation = completion.validation_status;
                if (checked->accepted)
                    validation = BranchValidation::accepted;
                else if (checked->reason)
                    std::visit([&validation](auto reason) { validation = reason; }, *checked->reason);
                else
                    validation = BranchValidation::rejected;
                update_completion(completion);
            }
        } catch (const Timeout&) {
            interrupted_ = in_flight_;
            completed_.pop_back();
            termination = Termination::geometry_deadline;
            break;
        } catch (const Unsupported&) {
            throw;
        } catch (const std::exception& error) {
            if (!dynamic_cast<const std::invalid_argument*>(&error) && !dynamic_cast<const std::runtime_error*>(&error)) throw;
            unresolved_.push_back(with_yaw(popped, proposal_yaw, Termination::geometry_error));
            if (best_result_) return finish_best(Termination::geometry_error, std::nullopt, error.what());
            return finish_without_best(NumericalStatus::error, Termination::geometry_check, std::nullopt, error.what());
        }
        const std::vector<ContactConflict> conflicts = checked ? checked->conflicts : std::vector<ContactConflict>{};
        const std::vector<Passage>* chosen = nullptr;
        for (const auto& [k, v] : choices_)
            if (k == key) chosen = &v;
        ContactAttempt& logged = attempts_.emplace_back();
        logged.branch = key;
        logged.status = result.status;
        logged.constraint_count = static_cast<std::int64_t>(rows.size());
        if (chosen)
            for (const Passage& p : *chosen) logged.passage_kinds.push_back(p.kind);
        logged.incumbent_audit_errors = audit_errors;
        for (const ContactConflict& c : conflicts) logged.conflicts.push_back({c.check.face, c.state, c.check.reason});
        logged.termination = result.termination;
        const NumericalStatus status = result.status;
        // This solve's debug event: what the search returned and what the audit made of it.
        const auto debug_solve = [&](const char* outcome, Object extra = {}) {
            if (!o_.debug) return;
            Object fields = branch_fields(key, rows, meta);
            fields.emplace_back("inherited", inherited_rows());
            fields.emplace_back("status", codec::encode(result.status));
            fields.emplace_back("termination", codec::encode(result.termination));
            fields.emplace_back("outcome", text(outcome));
            for (auto& e : extra) fields.push_back(std::move(e));
            if (checked) add_rejection(fields, *checked);
            if (result.best) {
                const RouteBest& point = *result.best;
                add_trajectory(fields, point.plan, point.candidate,
                               checked && checked->vertical ? std::optional<std::vector<double>>{checked->vertical->y}
                                                            : point.candidate.y);
                if (meta) fields.emplace_back("slack", codec::encode(slack_switches(*meta, point.candidate.positions)));
                if (o_.confirm) fields.emplace_back("alarmTicks", codec::encode(alarmed(result)));
            }
            o_.debug("solve", std::move(fields));
        };
        if (status == NumericalStatus::error || status == NumericalStatus::cancelled) {
            if (status == NumericalStatus::cancelled) {
                interrupted_ = in_flight_;
                completed_.pop_back();
            } else {
                unresolved_.push_back(with_yaw(popped, proposal_yaw, BranchCause::solver_error));
            }
            if (best_result_)
                return finish_best(status == NumericalStatus::cancelled ? Termination::cancelled : Termination::error);
            result.attempts = inner_attempts_;
            result.contact_attempts = attempts_;
            return finish(std::move(result));
        }
        if (!has_best) {
            std::vector<AttemptCertificate> certificates;
            std::vector<const NumericalDiagnostic*> diagnostics;
            for (const RouteAttempt& a : tried) {
                if (a.status == AttemptStatus::blocked) certificates.push_back(a.certificate.value());
                if (a.diagnostics)
                    for (const NumericalDiagnostic& d : *a.diagnostics) diagnostics.push_back(&d);
            }
            const bool proven = result.termination == Termination::search_exhausted && !tried.empty() &&
                                certificates.size() == tried.size();
            bool oracle_completed = o_.oracle_rejection && !diagnostics.empty();
            for (const NumericalDiagnostic* g : diagnostics) {
                if (!oracle_completed) break;
                const NumericalTermination t = g->termination;
                const std::optional<std::string>& w = g->worker_status;
                const IpoptOutcome ipopt = w ? ipopt_outcome(*w) : IpoptOutcome::unfinished;
                oracle_completed =
                    g->status == NumericalStatus::unknown &&
                    ((t == NumericalTermination::worker_finished &&
                      (ipopt == IpoptOutcome::succeeded || ipopt == IpoptOutcome::gave_up)) ||
                     // Every unsolved or validator-rejected disk result is an infeasible verdict (numerics/disk).
                     t == NumericalTermination::disk_finished || t == NumericalTermination::disk_rejected);
            }
            completion.oracle_rejected = oracle_completed;
            completion.proven = proven;
            completion.certificates = std::move(certificates);
            update_completion(completion);
            debug_solve("none", {{"proven", boolean(proven)}, {"oracleRejected", boolean(oracle_completed)}});
            if (status == NumericalStatus::unknown && !oracle_completed && !proven) {
                if (monotonic() >= deadline_) {
                    // The deadline cut this solve: the branch stays in flight and a resume repeats it.
                    interrupted_ = in_flight_;
                    completed_.pop_back();
                    termination = Termination::deadline;
                    break;
                }
                unresolved_.push_back(with_yaw(popped, proposal_yaw, result.termination));
            }
            continue;
        }
        if (conflicts.empty()) {
            if (checked->verdict && o_.candidate_filter) {
                FilterVerdict filter = *checked->verdict;
                filter.alternatives.reset();
                attempts_.back().candidate_filter = std::move(filter);
            }
            if (checked->reason) {
                attempts_.back().status = NumericalStatus::unknown;
                std::visit([this](auto reason) { attempts_.back().reason = reason; }, *checked->reason);
                debug_solve("rejected");
                if (checked->verdict && checked->verdict->alternatives)
                    for (const std::vector<ConstraintRow>& extra : *checked->verdict->alternatives)
                        offer(RepairBranch{score + 1., joined_rows(rows, extra), proposal_yaw, meta, {}, {}},
                              nullptr);
                continue;
            }
            RouteBest best = *result.best;
            if (o_.geometry) {
                const SceneCheck& geometry_check = checked->geometry_check.value();
                attempts_.back().geometry_check = geometry_check;
                if (!geometry_check.feasible) {
                    attempts_.back().status = NumericalStatus::unknown;
                    if (!geometry_check.face) {
                        attempts_.back().reason = geometry_check.reason.value();
                        debug_solve("rejected");
                        continue;
                    }
                    const bool repairable = record_hit(best, *checked, geometry_check, branch, popped);
                    attempts_.back().reason =
                        repairable ? RepairCheckReason::repair_hit : RepairCheckReason::enumerated_obstacle_hit;
                    // A repeat is the same face, tick and cover rectangle again in this path: pruned, no hit point.
                    debug_solve("hit", {{"repeat", boolean(!repairable)},
                                        {"hit", repairable ? codec::encode(hit_points_.back().hit) : kNull}});
                    continue;
                }
                best.geometry_check = geometry_check;
            }
            const RouteBest enriched = enrich_point(best, *checked, branch, popped);
            result.best = enriched;
            debug_solve("accepted");
            const Yaw accepted_yaw{enriched.candidate.yaw};
            if (std::none_of(accepted_variants_.begin(), accepted_variants_.end(),
                             [&](const AcceptedVariant& v) { return v.branch == key; })) {
                std::optional<std::string> family;
                if (meta) family = meta->family;
                accepted_variants_.push_back({key, enriched, family,
                                              o_.confirm ? alarmed(result) : std::vector<std::int64_t>{},
                                              with_yaw(popped, accepted_yaw), std::nullopt});
            }
            const Yaw& yaw = accepted_yaw;
            if (!reference_yaw_) reference_yaw_ = yaw;
            if (hooks_.work_accepted && !checked->reported_acceptance)
                hooks_.work_accepted();
            result.attempts = inner_attempts_;
            result.contact_attempts = attempts_;
            if (settling_) {
                settling_->rank = candidate_rank(enriched, sense());
                settling_->objective = enriched.candidate.objective;
                settling_->slack = slack_switches(*settling_->meta, enriched.candidate.positions);
            }
            if (!o_.rank_equal_cost) {  // the first accepted point decides
                concluded_ = true;
                if (best_result_ && point_less(*best_result_->best, enriched, sense()))
                    return finish(best_result_fields());
                best_branch_ = with_yaw(popped, yaw);
                return finish(std::move(result));
            }
            if (!best_result_ || !point_less(*best_result_->best, enriched, sense())) {
                best_result_ = result;
                best_aliased_ = true;
                best_branch_ = with_yaw(popped, yaw);
                reference_yaw_ = yaw;
            }
            continue;
        }
        debug_solve("conflict");
        const ContactConflict& conflict = conflicts[0];
        const ContactCheck& c = conflict.check;
        const std::array<double, 2>& position = conflict.position;
        const double x = position[0], z = position[1];
        for (const auto& row : avoid_contact_rows(c.offset, std::string(codec::enum_name(c.reason)), c.face, c.region,
                                                  x, z)) {
            const double delta = std::fabs(position[row.mode == ConstraintMode::x ? 0 : 1] - row.rhs);
            offer(RepairBranch{score + delta, joined_rows(rows, {row}), proposal_yaw, meta, {}, {}},
                  nullptr);
        }
    }
    if (settling_) {
        const Settling done = std::move(*settling_);
        settling_.reset();
        settle(done);
    }
    if (o_.confirm && o_.rank_equal_cost && !concluded_) walk();
    if (best_result_) return finish_best(termination, message);
    return finish_without_best(
        termination == Termination::cancelled ? NumericalStatus::cancelled : NumericalStatus::unknown, termination,
        message);
}

}  // namespace

std::string branch_key(const std::vector<ConstraintRow>& rows) {
    std::vector<std::tuple<std::int64_t, ConstraintMode, Comparison, double>> key;
    for (const ConstraintRow& row : rows) key.emplace_back(row.t1.value(), row.mode, row.cmp, row.rhs);
    std::sort(key.begin(), key.end());
    key.erase(std::unique(key.begin(), key.end()), key.end());
    return digest(codec::encode(key));
}

SolveResult solve_contact_branches(const Route& route, const RouteProfile& profile,
                                   const std::vector<ContactCheck>& checks, const SolveHooks& hooks,
                                   const RepairOptions& options, ConstraintVariants* initial_variants) {
    RepairLoop loop(route, profile, checks, hooks, options, initial_variants);
    return loop.run();
}

NodeAlternatives node_alternatives(const RepairState& repair, ObjectiveSense sense) {
    // The top points of the families' kept timings over the whole repair tree (user, 2026-12-07); the other half's
    // reserved points are held as before, behind the favoured ones.
    std::optional<std::string> chosen;
    if (repair.incumbent) chosen = branch_key(repair.incumbent->rows);
    std::vector<AcceptedVariant> points;
    for (const AcceptedVariant& v : usable(repair.accepted_variants))
        if (kept_timing(v.state.meta ? repair.families.find(v.state.meta->family) : nullptr, v.state.meta))
            points.push_back(v);
    // The top points of `points` (only the reserved ones with `only_reserved`) without the winner, at most `limit`.
    const auto top_of = [&](bool only_reserved, std::size_t limit) {
        std::vector<std::size_t> in;
        std::vector<Standing> standings;
        for (std::size_t i = 0; i < points.size(); ++i)
            if (!only_reserved || reserved(points[i].best)) {
                in.push_back(i);
                standings.push_back(standing(points[i].best, sense));
            }
        std::vector<AcceptedVariant> out;
        for (std::size_t k : top_points(standings))
            if (out.size() < limit && (!chosen || points[in[k]].branch != *chosen)) out.push_back(points[in[k]]);
        return out;
    };
    NodeAlternatives out;
    out.live = top_of(false, kKept - 1);
    if (std::any_of(points.begin(), points.end(), [](const AcceptedVariant& v) { return !reserved(v.best); }))
        out.held = top_of(true, kKept);
    return out;
}

bool holds_reserves(const RepairState& state) {
    return std::any_of(state.hit_points.begin(), state.hit_points.end(),
                       [](const HitPoint& p) { return !p.serial && !p.dropped; });
}

RepairState released_reserves(RepairState state) {
    // Everything solved stays (seen branches, completions, hit points), so the resume repeats no request.
    state.accepted_variants.clear();
    state.accepted_result.reset();
    state.incumbent.reset();
    if (state.fallback_variants) state.fallback_variants->clear();
    state.expansion_due = true;
    return state;
}

}  // namespace pkc
