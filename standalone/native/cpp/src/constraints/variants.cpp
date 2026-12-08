#include "pkc/constraints/variants.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <set>
#include <string>
#include <tuple>
#include <utility>

#include "pkc/canonical.hpp"
#include "pkc/constraints/avoidance.hpp"
#include "pkc/constraints/contacts.hpp"
#include "pkc/envelopes.hpp"
#include "pkc/reachability/screen.hpp"
#include "../codec.hpp"
#include "../program_records.hpp"
#include "../value_ops.hpp"
#include "variant_state.hpp"

namespace pkc {

namespace {

constexpr std::size_t kAnalysisCache = 128, kPreparationCache = 256;
constexpr std::int64_t kProofPolicy = 5;  // the policy version in proof ids
constexpr double kInf = std::numeric_limits<double>::infinity();

Value ints(const std::vector<std::int64_t>& values) {
    Array out;
    for (auto v : values) out.push_back(integer_value(v));
    return array(std::move(out));
}

// Adds the elapsed seconds to a timing on scope exit, also when the scope throws.
class Timed {
public:
    explicit Timed(double& total) : total_(total), started_(std::chrono::steady_clock::now()) {}
    ~Timed() { total_ += std::chrono::duration<double>(std::chrono::steady_clock::now() - started_).count(); }

private:
    double& total_;
    std::chrono::steady_clock::time_point started_;
};

Value finite(const Value& value) {
    if (auto* real_value = std::get_if<double>(&value.data); real_value && !std::isfinite(*real_value))
        return object({{"nonfiniteBound", text(std::isnan(*real_value) ? "nan" : *real_value > 0 ? "inf" : "-inf")}});
    if (is_object(value)) {
        Object out;
        for (const auto& [k, v] : fields(value)) out.emplace_back(k, finite(v));
        return object(std::move(out));
    }
    if (is_list(value)) {
        Array out;
        for (const auto& v : items(value)) out.push_back(finite(v));
        return array(std::move(out));
    }
    return value;
}

std::string context_key(const Value& context) {
    return digest(object({{"policy", integer_value(kProofPolicy)}, {"context", finite(context)}}));
}

// Whether a side face lies on one of the `turned` bounds: its axis, outward direction and plane.
bool turned_onto(const Face& face, const SideKey& turned) {
    return std::any_of(turned.begin(), turned.end(), [&](const auto& bound) {
        const auto& [axis, direction, plane] = bound;
        return static_cast<std::int64_t>(axis) == face.axis && direction == face.sign && plane == face.plane;
    });
}

}  // namespace

bool operator<(const WayPastFamily& a, const WayPastFamily& b) {
    return std::tie(a.kind, a.side, a.direction, a.ordinal) < std::tie(b.kind, b.side, b.direction, b.ordinal);
}

bool operator==(const WayPastFamily& a, const WayPastFamily& b) {
    return std::tie(a.kind, a.side, a.direction, a.ordinal) == std::tie(b.kind, b.side, b.direction, b.ordinal);
}

std::string interaction_context_key(const Envelopes& envelopes) { return context_key(to_value(envelopes)); }

std::string interaction_context_key(const Model& model, const std::vector<double>& y) {
    return context_key(object({{"model", to_value(model)}, {"y", codec::encode(y)}}));
}

std::unique_ptr<ConstraintVariants::State> variant_state_from_value(const Value& state) {
    if (is_null(state)) return nullptr;
    using State = ConstraintVariants::State;
    return std::make_unique<State>(codec::from_value<State>(state, "variantState"));
}

ConstraintVariants::ConstraintVariants(VariantInputs inputs, Obstacles obstacles, std::unique_ptr<State> saved)
    : inputs_(std::move(inputs)) {
    if (saved) obstacles = saved->obstacles;
    obstacles_ = std::move(obstacles);
    const VariantProfile& profile = inputs_.profile;
    through_ = inputs_.through;
    Route routed = inputs_.route;
    routed.warm_yaw.reset();  // a solve seed, not part of the route
    const Object context{{"version", integer_value(kGenerationPolicy)},
                         {"route", to_value(routed)},
                         {"profile", codec::encode(profile)},
                         {"through", integer_value(through_)},
                         {"checks", codec::encode(inputs_.checks)},
                         {"faces", text(inputs_.geometry->table_id())},
                         {"envelope", text(interaction_context_key(inputs_.envelopes))},
                         {"walkOffs", codec::encode(inputs_.walk_offs)},
                         {"guidePoint", codec::encode(inputs_.guide_point)},
                         {"nextAnchors", codec::encode(inputs_.next_anchors)},
                         {"fixed", codec::encode(inputs_.fixed)},
                         {"turned", codec::encode(inputs_.turned)},
                         {"obstacles", codec::encode(obstacles_)}};
    context_ = digest(object(context));
    if (saved) {
        if (saved->version != kVariantStateVersion || saved->context != context_)
            fail("Incompatible constraint-generation continuation (policy" + std::to_string(kGenerationPolicy) + "/state" +
                 std::to_string(kVariantStateVersion) + ")");
    }
    if (saved) {
        state_ = std::move(saved);
        return;
    }
    state_ = std::make_unique<State>();
    State& s = *state_;
    std::vector<VariantItem> items_out;
    // A repair node (a hit face) builds only that face: its path's rows already hold every rectangle, walk-off and
    // contact check the root chose.
    const bool repair_node = !obstacles_.empty();
    if (profile.region_choices)
        for (RegionChoice c : *profile.region_choices) {
            if (repair_node || c.offset > through_) continue;
            VariantItem item;
            item.rows = std::move(c.options);
            item.role = VariantRole::contact_region;
            item.face = std::move(c.face);
            item.offset = c.offset;
            items_out.push_back(std::move(item));
        }
    // One option is a fixed row in effect; two (a diagonal tie) branch, without family climbs or conflict joins.
    for (WalkOff w : inputs_.walk_offs) {
        if (repair_node || w.offset >= through_) continue;
        VariantItem item;
        item.rows.emplace();
        for (ConstraintRow& row : w.options) item.rows->push_back({std::move(row)});
        item.role = VariantRole::walk_off;
        item.face = std::move(w.face);
        item.offset = w.offset;
        items_out.push_back(std::move(item));
    }
    // Temporal order is a traversal preference: all items share the original model.
    // Each hit face is one item over its stretch (a parent's rows carry over, but a re-solve can still hit a face they
    // never covered).
    for (const auto& [begin, end] : landing_segments(profile, through_))
        for (const Obstacle& o : obstacles_)
            if (o.begin == begin) {
                VariantItem item;
                item.faces = std::vector<std::string>{o.face};
                item.begin = begin;
                item.end = end;
                item.owner = o.face;
                item.hit_tick = o.tick;
                item.hit_position = o.position;
                items_out.push_back(std::move(item));
            }
    for (const ContactCheck& check : inputs_.checks) {
        const std::int64_t offset = check.offset;
        if (repair_node || offset > through_) continue;
        VariantItem item;
        item.contact_check = check;
        item.identity = CheckIdentity{check.face, offset};
        items_out.push_back(std::move(item));
    }
    s.context = context_;
    s.items = std::move(items_out);
    // A repair node starts from its path's rows.
    VariantNode root;
    root.rows = canonical_rows(inputs_.fixed);
    s.pending.push_back(std::move(root));
    s.reference = inputs_.reference;
    s.obstacles = obstacles_;
}

ConstraintVariants::~ConstraintVariants() = default;

std::size_t ConstraintVariants::item_count() const { return state_->items.size(); }

bool ConstraintVariants::exhausted() const { return state_->exhausted; }

const ConstraintVariants::State& ConstraintVariants::state() const { return *state_; }

Obstacle obstacle_key(const VariantProfile& profile, std::int64_t through, const std::string& face, std::int64_t tick,
                      const std::array<double, 3>& position) {
    for (const auto& [begin, end] : landing_segments(profile, through))
        if (begin <= tick && tick < end) return {begin, face, tick, position};
    fail("No stretch holds movement " + std::to_string(tick));
}

Obstacle ConstraintVariants::obstacle_key(const std::string& face, std::int64_t tick,
                                          const std::array<double, 3>& position) const {
    return pkc::obstacle_key(profile(), through_, face, tick, position);
}

std::unique_ptr<ConstraintVariants> ConstraintVariants::child(const Obstacle& hit, std::vector<ConstraintRow> fixed,
                                                              SideKey turned,
                                                              std::vector<std::array<double, 2>> reference,
                                                              std::unique_ptr<State> saved) const {
    VariantInputs inputs = inputs_;
    inputs.fixed = std::move(fixed);
    inputs.reference = std::move(reference);
    inputs.turned.insert(inputs.turned.end(), turned.begin(), turned.end());  // the program's, then the path's
    return std::make_unique<ConstraintVariants>(std::move(inputs), Obstacles{hit}, std::move(saved));
}

void ConstraintVariants::check() const {
    if (inputs_.check) inputs_.check();
}

void ConstraintVariants::metric(const std::string& name, std::int64_t count) {
    state_->metrics[name] += count;
}

double ConstraintVariants::coordinate(ConstraintMode mode, std::int64_t tick, const Envelopes& envelopes) const {
    if (state_->reference)
        return state_->reference->at(static_cast<std::size_t>(tick))[mode == ConstraintMode::x ? 0 : 1];
    const SpaceBox& state = envelopes.states.at(tick);
    const Interval& range = mode == ConstraintMode::x ? state.x : state.z;
    return (range[0] + range[1]) / 2;
}

ConstraintRow ConstraintVariants::face_row(const SideBound& bound, std::int64_t t, const std::string& face) const {
    const double margin = face_clearance(inputs_.route, t, bound);
    // Named by the hit face it avoids, so the row's obstacle is read off the row, never guessed.
    return ConstraintRow{bound.direction > 0 ? Comparison::greater_equal : Comparison::less_equal,
                         coordinate_mode(bound.axis), "avoidance:" + face,
                         bound.plane + static_cast<double>(bound.direction) * margin, t};
}

std::string ConstraintVariants::effective_key(const std::vector<ConstraintRow>& rows) const {
    // Base-context entailment only: sibling branches never borrow one another's tightened bounds.
    const std::vector<SpaceBox>& states = inputs_.envelopes.states;
    Array bounds;
    for (const ConstraintRow& row : canonical_rows(rows)) {
        const std::int64_t t = *row.t1;
        const Interval& range = row.mode == ConstraintMode::x ? states.at(t).x : states.at(t).z;
        const double lo = range[0], hi = range[1], rhs = row.rhs;
        if ((row.cmp == Comparison::greater_equal && lo >= rhs) ||
            (row.cmp == Comparison::less_equal && hi <= rhs)) continue;
        bounds.push_back(array({integer_value(t), codec::encode(row.mode), codec::encode(row.cmp), value(row.rhs)}));
    }
    return digest(array(std::move(bounds)));
}

std::shared_ptr<const ConditionedEnvelopes> ConstraintVariants::analyze(const std::vector<ConstraintRow>& rows) {
    check();
    const std::string key = effective_key(rows);
    for (const auto& [k, v] : analysis_cache_)
        if (k == key) {
            metric("analysisHits");
            return v;
        }
    Timed timed(state_->timings.analysis);
    metric("analysisMisses");
    auto result = std::make_shared<const ConditionedEnvelopes>(condition_envelopes(inputs_.envelopes, rows));
    // A cache is disposable acceleration, not a retained-alternative cap.
    if (analysis_cache_.size() >= kAnalysisCache) analysis_cache_.erase(analysis_cache_.begin());
    analysis_cache_.emplace_back(key, result);
    return result;
}

void ConstraintVariants::excluded(const std::vector<ConstraintRow>& rows, const ReachVerdict& proof,
                                  const std::int64_t* item, const VariantOption* option) {
    ScreenExclusion entry{digest(to_value(rows)), proof, {}, {}, {}};
    if (option) {
        entry.item = *item;
        entry.option_rows = option->rows;
        entry.passage = std::optional<Passage>{option->passage};
    }
    state_->screen_exclusions.push_back(std::move(entry));
    metric("screenExclusions");
}

VariantItem ConstraintVariants::prepare_item(VariantItem item) {
    Timed timed(state_->timings.preparation);
    const Envelopes& envelopes = active_analysis_ ? active_analysis_->envelopes : inputs_.envelopes;
    if (item.contact_check) {
        check();
        const ContactCheck& c = *item.contact_check;
        const std::int64_t t = c.offset;
        const Region& region = c.region;
        const Box bounds{region[0], -kInf, region[1], region[2], kInf, region[3]};
        const Interaction contact{{}, {{t, MovementPhase::state, bounds, true}}, {}};
        std::vector<std::vector<ConstraintRow>> rows;
        if (interaction_reachability(envelopes, contact).ruled_out) {
            rows.emplace_back();
        } else {
            double x, z;
            if (state_->reference) {
                const std::array<double, 2>& point = state_->reference->at(static_cast<std::size_t>(t));
                x = point[0];
                z = point[1];
            } else {
                x = (region[0] + region[2]) / 2;
                z = (region[1] + region[3]) / 2;
            }
            for (const auto& row :
                 avoid_contact_rows(t, std::string(codec::enum_name(c.reason)), c.face, region, x, z))
                if (!interaction_reachability(envelopes, {{row}, {}, {}}).ruled_out) rows.push_back({row});
        }
        item.rows = std::move(rows);
        item.contact_check.reset();
    }
    if (item.faces) item = prepare_encounter(*this, item, envelopes);
    return item;
}

std::optional<VariantOption> ConstraintVariants::option(const VariantItem& item, VariantCursor& cursor) {
    const VariantItem prepared = prepare_item(item);
    if (prepared.rows) {
        const std::int64_t index = cursor.index.value_or(0);
        if (index == static_cast<std::int64_t>(prepared.rows->size())) return std::nullopt;
        cursor.index = index + 1;
        VariantOption out;
        out.rows = prepared.rows->at(index);
        return out;
    }
    const Envelopes& envelopes = active_analysis_ ? active_analysis_->envelopes : inputs_.envelopes;
    return encounter_option(*this, prepared, cursor, envelopes);
}

void ConstraintVariants::choose_item(VariantNode& node) {
    if (!node.remaining) {
        node.remaining.emplace();
        for (auto i = node.item; i < static_cast<std::int64_t>(state_->items.size()); ++i) node.remaining->push_back(i);
    }
    if (node.prepared) return;
    using Rank = std::tuple<std::int64_t, std::int64_t, std::int64_t>;
    std::optional<std::tuple<Rank, std::int64_t, std::shared_ptr<const VariantItem>>> best;
    const std::string context = effective_key(node.rows);
    for (auto index : *node.remaining) {
        check();
        const std::string key = context + ":" + std::to_string(index);
        auto found = std::find_if(preparation_cache_.begin(), preparation_cache_.end(),
                                  [&](const auto& entry) { return entry.first == key; });
        if (found == preparation_cache_.end()) {
            auto prepared = std::make_shared<const VariantItem>(prepare_item(state_->items.at(index)));
            if (preparation_cache_.size() >= kPreparationCache) preparation_cache_.erase(preparation_cache_.begin());
            preparation_cache_.emplace_back(key, std::move(prepared));
            found = preparation_cache_.end() - 1;
        }
        const std::shared_ptr<const VariantItem> item = found->second;
        Rank rank{-1, index, 0};
        if (item->faces) {
            const std::vector<EncounterPhase>& phases = *item->phases;
            std::int64_t options = 0;
            for (const auto& p : phases) options += static_cast<std::int64_t>(p.options.items.size());
            rank = {phases.empty() ? -1 : phases[0].at, options, index};
        }
        if (!best || rank < std::get<0>(*best)) best.emplace(rank, index, item);
        if (item->role == VariantRole::contact_region) break;
    }
    node.chosen_item = std::get<1>(*best);
    node.prepared = *std::get<2>(*best);
}

std::optional<BranchChoice> ConstraintVariants::branch_choice(const VariantItem& item, const VariantOption& option,
                                                              const VariantChoice& choice) const {
    // The intermediate choice a decision check makes for this item: a stretch's way around its hit face, or a contact
    // region's or contact check's exact rows.
    BranchChoice b;
    if (item.faces) {
        b.kind = BranchKind::face;
        b.faces = *item.faces;
        b.begin = *item.begin;
        b.end = *item.end;
        if (choice.family) {
            b.family = choice.family;
        } else {
            b.sides = choice.sides.value_or(std::vector<SideKey>{});
        }
        return b;
    }
    b.rows = digest(to_value(canonical_rows(option.rows)));
    if (item.role == VariantRole::contact_region) {
        b.kind = BranchKind::region;
        b.face = *item.face;
        b.offset = *item.offset;
    } else if (item.role == VariantRole::walk_off) {
        b.kind = BranchKind::walk_off;
        b.face = *item.face;
        b.offset = *item.offset;
    } else if (item.identity) {
        b.kind = BranchKind::contact;
        b.face = item.identity->face;
        b.offset = item.identity->offset;
    } else {
        return std::nullopt;
    }
    return b;
}

std::optional<Variant> ConstraintVariants::next() {
    struct Reset {
        std::shared_ptr<const ConditionedEnvelopes>& active;
        ~Reset() { active.reset(); }
    } reset{active_analysis_};
    Timed timed(state_->timings.generation);
    return next_variant();
}

std::optional<Variant> ConstraintVariants::next_variant() {
    State& s = *state_;
    while (!s.pending.empty()) {
        check();
        const std::shared_ptr<const ConditionedEnvelopes> analyzed = analyze(s.pending.back().rows);
        if (analyzed->proof.ruled_out) {
            excluded(s.pending.back().rows, analyzed->proof);
            s.pending.pop_back();
            continue;
        }
        active_analysis_ = analyzed;
        VariantNode& node = s.pending.back();
        if (!node.remaining) {
            node.remaining.emplace();
            for (auto i = node.item; i < static_cast<std::int64_t>(s.items.size()); ++i) node.remaining->push_back(i);
        }
        if (node.remaining->empty()) {
            const std::vector<ConstraintRow> rows = canonical_rows(node.rows);
            const std::string key = effective_key(rows);
            const VariantNode done = std::move(s.pending.back());
            s.pending.pop_back();
            std::vector<VariantChoice> ordered = done.choices;
            std::stable_sort(ordered.begin(), ordered.end(),
                             [](const VariantChoice& a, const VariantChoice& b) { return a.item < b.item; });
            Variant variant;
            for (const VariantChoice& c : ordered)
                if (c.branch) variant.branch_choices.push_back(*c.branch);
            // A canonical order, so equal decisions make one key.
            std::stable_sort(variant.branch_choices.begin(), variant.branch_choices.end(),
                             [](const BranchChoice& a, const BranchChoice& b) {
                                 return std::tie(a.kind, a.faces, a.begin, a.end, a.sides, a.family, a.face, a.offset,
                                                 a.rows) <
                                        std::tie(b.kind, b.faces, b.begin, b.end, b.sides, b.family, b.face, b.offset,
                                                 b.rows);
                             });
            variant.branch_key = digest(codec::encode(variant.branch_choices));
            if (std::find(s.seen.begin(), s.seen.end(), key) != s.seen.end()) {
                ++s.duplicate_variants;
                continue;
            }
            s.seen.push_back(key);
            ++s.emitted;
            variant.rows = rows;
            variant.selected_passages = done.passages;
            for (Passage observed : done.passages) {
                observed.kind = PassageKind::passage;
                variant.semantic_observations.push_back(std::move(observed));
            }
            Array family;
            for (const VariantChoice& c : ordered) {
                variant.reserve = variant.reserve || c.reserve.value_or(false);
                variant.forward = variant.forward || c.forward.value_or(false);
                if (c.turned) variant.turned.insert(variant.turned.end(), c.turned->begin(), c.turned->end());
                family.push_back(array({integer_value(c.item), c.family  ? codec::encode(*c.family)
                                                               : c.sides ? codec::encode(*c.sides)
                                                               : c.key   ? text(*c.key)
                                                                         : Value{nullptr}}));
                if (c.switches) {
                    variant.switches.insert(variant.switches.end(), c.switches->begin(), c.switches->end());
                    // A climbed way past has one switch and its hit rows; a passage's switches have none.
                    for (std::size_t k = 0; k < c.switches->size(); ++k)
                        variant.hit_rows.push_back(c.hit_rows.value_or(std::vector<ConstraintRow>{}));
                }
            }
            variant.score = s.emitted;
            variant.family = digest(array(std::move(family)));
            return variant;
        }
        choose_item(node);
        // No node joins or leaves `pending` until the child below, so the item stays in place while it is read.
        const VariantItem& item = *node.prepared;
        if (item.rows) {
            bool entailed = false;
            for (const auto& rows : *item.rows)
                if (rows_entailed(analyzed->envelopes, {}, rows)) {
                    entailed = true;
                    break;
                }
            if (entailed) {
                auto& remaining = *node.remaining;
                remaining.erase(std::find(remaining.begin(), remaining.end(), *node.chosen_item));
                node.chosen_item.reset();
                node.cursor.reset();
                node.prepared.reset();
                continue;
            }
        }
        // An option can be expensive to analyze: publish it before that interruptible boundary, so its cursor cannot
        // lose the selected child.
        if (!node.selected) {
            if (!node.cursor) node.cursor.emplace();
            if (inputs_.observe_option) inputs_.observe_option(item);
            std::optional<VariantOption> chosen = option(item, *node.cursor);
            if (!chosen) {
                s.pending.pop_back();
                continue;
            }
            node.selected = std::move(*chosen);
        }
        const VariantOption option = *node.selected;
        std::vector<ConstraintRow> joined = node.rows;
        joined.insert(joined.end(), option.rows.begin(), option.rows.end());
        const std::vector<ConstraintRow> rows = canonical_rows(joined);
        const std::shared_ptr<const ConditionedEnvelopes> child_analysis = analyze(rows);
        VariantNode& current = s.pending.back();
        if (child_analysis->proof.ruled_out) {
            excluded(rows, child_analysis->proof, &*current.chosen_item, &option);
            current.selected.reset();
            continue;
        }
        VariantChoice choice;
        choice.item = *current.chosen_item;
        if (option.family) {
            // A climbed way past: its family key and the one tick it sits on.
            choice.family = option.family;
            choice.switches = option.switches;
            choice.forward = option.forward;
            choice.turned = option.turned;
            choice.hit_rows = option.hit_rows;
        } else if (option.passage) {
            choice.sides.emplace();
            for (const EncounterSide& side : option.passage->faces) choice.sides->push_back(side.key);
            choice.switches.emplace();
            for (std::int64_t a : option.passage->switch_phases) choice.switches->push_back(a / 3);
        } else {
            choice.key = effective_key(option.rows);
        }
        // The half (stay back / go past) the landing blocks did not favour is reserved, except going past a face a
        // corner on this path turned onto.
        if (option.half && *option.half != item.favoured && !(*option.half == Half::go_past && turned_onto(geometry().face(item.faces->at(0)), inputs_.turned)))
            choice.reserve = true;
        choice.branch = branch_choice(item, option, choice);
        VariantNode child;
        child.item = 0;
        child.remaining.emplace();
        for (auto i : *current.remaining)
            if (i != *current.chosen_item) child.remaining->push_back(i);
        child.rows = rows;
        child.passages = current.passages;
        if (option.passage) child.passages.push_back(*option.passage);
        child.choices = current.choices;
        child.choices.push_back(std::move(choice));
        // Counts and nominal face histories have no remaining resource capability once an encounter is assigned; the
        // unassigned item set and exact original model are part of this iterator's context.
        const std::string partial_key = digest(array({ints(*child.remaining), text(effective_key(rows))}));
        current.selected.reset();
        if (std::find(s.partial_seen.begin(), s.partial_seen.end(), partial_key) != s.partial_seen.end()) {
            ++s.duplicate_variants;
            continue;
        }
        s.partial_seen.push_back(partial_key);
        s.pending.push_back(std::move(child));
    }
    s.exhausted = true;
    return std::nullopt;
}

}  // namespace pkc
