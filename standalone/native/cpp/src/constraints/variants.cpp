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
#include "../value_ops.hpp"
#include "variant_state.hpp"

namespace pkc {

namespace {

constexpr std::size_t kAnalysisCache = 128, kPreparationCache = 256;
constexpr std::int64_t kProofPolicy = 5;  // the policy version in proof ids
constexpr double kInf = std::numeric_limits<double>::infinity();

double d(const Value& v) {
    double out = 0.;
    if (!numeric(v, out)) fail("expected a number");
    return out;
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

std::vector<std::int64_t> int_list(const Value& v) {
    std::vector<std::int64_t> out;
    for (const auto& x : items(v)) out.push_back(i64(x));
    return out;
}

Array listed(const Object& object, const char* key) {
    const Value* value = get(object, key);
    return value ? items(*value) : Array{};
}

bool ruled_out(const Value& proof) { return is_truthy(at(fields(proof), "ruledOut")); }

// Adds the elapsed seconds to a timing on scope exit, also when the scope throws.
class Timed {
public:
    explicit Timed(Num& total) : total_(total), started_(std::chrono::steady_clock::now()) {}
    ~Timed() { total_.value += std::chrono::duration<double>(std::chrono::steady_clock::now() - started_).count(); }

private:
    Num& total_;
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

Value obstacles_value(const Obstacles& obstacles) {
    Array out;
    for (const auto& [begin, solid] : obstacles) out.push_back(array({integer_value(begin), integer_value(solid)}));
    return array(std::move(out));
}

}  // namespace

std::string interaction_context_key(const Value& context) {
    return digest(object({{"policy", integer_value(kProofPolicy)}, {"context", finite(context)}}));
}

ConstraintVariants::ConstraintVariants(VariantInputs inputs, std::optional<Obstacles> obstacles, const Value& state)
    : inputs_(std::move(inputs)) {
    if (!is_null(state))
        if (const Value* saved = get(fields(state), "obstacles"))
            obstacles = codec::from_value<Obstacles>(*saved, "variantState.obstacles");
    if (obstacles) std::sort(obstacles->begin(), obstacles->end());
    obstacles_ = obstacles;
    const VariantProfile& profile = inputs_.profile;
    through_ = inputs_.through;
    Route routed = inputs_.route;
    routed.warm_yaw.reset();  // a solve seed, not part of the route
    Value segment_solids{nullptr};
    if (inputs_.segment_solids) {
        Array pairs;
        for (const auto& [begin, solids] : *inputs_.segment_solids) pairs.push_back(array({integer_value(begin), ints(solids)}));
        segment_solids = array(std::move(pairs));
    }
    Object context{{"version", integer_value(kGenerationPolicy)},
                   {"route", to_value(routed)},
                   {"profile", codec::encode(profile)},
                   {"through", integer_value(through_)},
                   {"solidIndices", codec::encode(inputs_.solid_indices)},
                   {"checks", codec::encode(inputs_.checks)},
                   {"solids", codec::encode(inputs_.solids)},
                   {"envelope", text(interaction_context_key(to_value(inputs_.envelopes)))},
                   {"owners", codec::encode(Nullable<std::vector<std::string>>{inputs_.owners})},
                   {"segmentSolids", segment_solids},
                   {"settled", integer_value(inputs_.settled)},
                   {"walkOffs", codec::encode(inputs_.walk_offs)}};
    if (obstacles_) context.emplace_back("obstacles", obstacles_value(*obstacles_));
    context_ = digest(object(std::move(context)));
    if (!is_null(state)) {
        const Object& saved = fields(state);
        if (!json_equal(get_or_null(saved, "version"), integer_value(kVariantStateVersion)) ||
            !json_equal(get_or_null(saved, "context"), text(context_)))
            fail("Incompatible constraint-generation continuation (policy" + std::to_string(kGenerationPolicy) + "/state" +
                 std::to_string(kVariantStateVersion) + ")");
    }
    geometry_ = std::make_shared<const SceneGeometry>(inputs_.solids);
    if (inputs_.objective) objective_ = to_value(*inputs_.objective);
    if (!is_null(state)) {
        state_ = std::make_unique<State>(codec::from_value<State>(state, "variantState"));
        state_->obstacles = obstacles_;
        return;
    }
    state_ = std::make_unique<State>();
    State& s = *state_;
    std::vector<VariantItem> items_out;
    if (profile.region_choices)
        for (RegionChoice c : *profile.region_choices) {
            if (c.offset > through_) continue;
            VariantItem item;
            item.rows = std::move(c.options);
            item.role = "contact_region";
            item.surface = std::move(c.surface);
            item.owner = std::move(c.owner);
            item.offset = c.offset;
            items_out.push_back(std::move(item));
        }
    // One option is a fixed row in effect; two (a diagonal tie) branch, without family climbs or conflict joins.
    for (WalkOff w : inputs_.walk_offs) {
        if (!(inputs_.settled <= w.offset && w.offset < through_)) continue;
        VariantItem item;
        item.rows.emplace();
        for (ConstraintRow& row : w.options) item.rows->push_back({std::move(row)});
        item.role = "walk_off";
        item.solids = std::move(w.solids);
        item.offset = w.offset;
        items_out.push_back(std::move(item));
    }
    // Temporal order is a traversal preference: all items share the original model.
    const std::vector<std::int64_t>& scope_indices = inputs_.solid_indices;
    auto name = [&](std::int64_t i) {
        return inputs_.owners ? inputs_.owners->at(static_cast<std::size_t>(i)) : "solid:" + std::to_string(i);
    };
    for (const auto& segment : landing_segments(profile, through_)) {
        const std::int64_t begin = segment.first, end = segment.second;
        // A settled stretch keeps its rows, but a re-solve can still hit an obstacle they never covered.
        if (end <= inputs_.settled && !obstacles_) continue;
        // The obstacle is built from the solids this stretch can reach: an unreachable member's space is free for the
        // stretch, and dropping it can split a touching cluster.
        std::vector<std::int64_t> basis = scope_indices;
        if (inputs_.segment_solids)
            for (const auto& [b, solids] : *inputs_.segment_solids)
                if (b == begin) {
                    std::set<std::int64_t> both;
                    for (auto i : scope_indices)
                        if (std::find(solids.begin(), solids.end(), i) != solids.end()) both.insert(i);
                    basis.assign(both.begin(), both.end());
                }
        if (obstacles_) {
            // A solve that hit a solid proves the stretch reaches it.
            std::set<std::int64_t> joined(basis.begin(), basis.end());
            for (const auto& [b, solid] : *obstacles_)
                if (b == begin && std::find(scope_indices.begin(), scope_indices.end(), solid) != scope_indices.end())
                    joined.insert(solid);
            basis.assign(joined.begin(), joined.end());
        }
        for (const auto& members : geometry_->cluster_groups(basis)) {
            if (obstacles_ && std::none_of(obstacles_->begin(), obstacles_->end(), [&](const auto& o) {
                    return o[0] == begin && std::find(members.begin(), members.end(), o[1]) != members.end();
                }))
                continue;
            VariantItem item;
            item.names.emplace();
            std::set<std::string> distinct;
            for (auto i : members) {
                item.names->push_back(name(i));
                distinct.insert(name(i));
            }
            std::string owner;
            for (const auto& n : distinct) owner += (owner.empty() ? "" : "+") + n;
            item.cluster_id = members.front();
            item.basis = basis;
            item.members = members;
            item.begin = begin;
            item.end = end;
            item.owner = std::move(owner);
            items_out.push_back(std::move(item));
        }
    }
    for (const ContactCheck& check : inputs_.checks) {
        const std::int64_t solid = check.block.solid_index.value();
        const std::int64_t offset = check.offset;
        if (std::find(scope_indices.begin(), scope_indices.end(), solid) == scope_indices.end() ||
            !(inputs_.settled <= offset && offset <= through_))
            continue;
        VariantItem item;
        item.contact_check = check;
        item.identity = CheckIdentity{solid, offset};
        items_out.push_back(std::move(item));
    }
    s.context = context_;
    s.items = std::move(items_out);
    s.pending.push_back(VariantNode{});
    s.reference = inputs_.reference;
    s.obstacles = obstacles_;
}

ConstraintVariants::~ConstraintVariants() = default;

std::size_t ConstraintVariants::item_count() const { return state_->items.size(); }

bool ConstraintVariants::exhausted() const { return state_->exhausted; }

Value ConstraintVariants::state() const { return codec::encode(*state_); }

std::array<std::int64_t, 2> ConstraintVariants::obstacle_key(std::int64_t solid, std::int64_t tick) const {
    for (const auto& [begin, end] : landing_segments(profile(), through_))
        if (begin <= tick && tick < end) return {begin, solid};
    fail("No stretch holds movement " + std::to_string(tick));
}

std::unique_ptr<ConstraintVariants> ConstraintVariants::with_obstacles(Obstacles obstacles) const {
    return std::make_unique<ConstraintVariants>(inputs_, std::move(obstacles), Value{nullptr});
}

void ConstraintVariants::check() const {
    if (inputs_.check) inputs_.check();
}

void ConstraintVariants::metric(const std::string& name, std::int64_t count) {
    state_->metrics[name] += count;
}

Num ConstraintVariants::coordinate(const std::string& axis, std::int64_t tick, const Envelopes& envelopes) const {
    if (state_->reference.value)
        return state_->reference.value->at(static_cast<std::size_t>(tick))[axis == "X" ? 0 : 1];
    const SpaceBox& state = envelopes.states.at(tick);
    const Interval& range = axis == "X" ? state.x : state.z;
    return flt((range[0].value + range[1].value) / 2);
}

ConstraintRow ConstraintVariants::face_row(const SideBound& face, std::int64_t t) const {
    const Num margin = face_clearance(inputs_.route, 0, t, face);
    return ConstraintRow{face.direction > 0 ? "GE" : "LE", face.axis, "avoidance",
                         add(face.plane, mul(whole(face.direction), margin)), t, {}, {}, 0, t};
}

std::string ConstraintVariants::effective_key(const std::vector<ConstraintRow>& rows) const {
    // Base-context entailment only: sibling branches never borrow one another's tightened bounds.
    const std::vector<SpaceBox>& states = inputs_.envelopes.states;
    Array bounds;
    for (const ConstraintRow& row : canonical_rows(rows)) {
        const std::int64_t t = *row.t1;
        const Interval& range = row.mode == "X" ? states.at(t).x : states.at(t).z;
        const double lo = range[0].value, hi = range[1].value, rhs = row.rhs.value;
        if ((row.cmp == "GE" && lo >= rhs) || (row.cmp == "LE" && hi <= rhs)) continue;
        bounds.push_back(array({integer_value(t), text(row.mode), text(row.cmp), value(row.rhs)}));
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
    auto result = std::make_shared<const ConditionedEnvelopes>(
        condition_envelopes(inputs_.envelopes, rows, !obstacles_, objective_ ? &*objective_ : nullptr));
    // A cache is disposable acceleration, not a retained-alternative cap.
    if (analysis_cache_.size() >= kAnalysisCache) analysis_cache_.erase(analysis_cache_.begin());
    analysis_cache_.emplace_back(key, result);
    return result;
}

void ConstraintVariants::excluded(const std::vector<ConstraintRow>& rows, const Value& proof,
                                  const std::int64_t* item, const VariantOption* option) {
    Object entry{{"rowsHash", text(digest(to_value(rows)))}, {"proof", proof}};
    if (option) {
        entry.emplace_back("item", integer_value(*item));
        entry.emplace_back("optionRows", to_value(option->rows));
        entry.emplace_back("passage", option->passage ? codec::encode(*option->passage) : Value{nullptr});
    }
    state_->screen_exclusions.push_back(object(std::move(entry)));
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
        const Box bounds{region[0], flt(-kInf), region[1], region[2], flt(kInf), region[3]};
        const Interaction contact{{}, {{t, "state", bounds, true}}, {}};
        std::vector<std::vector<ConstraintRow>> rows;
        if (ruled_out(interaction_reachability(envelopes, contact))) {
            rows.emplace_back();
        } else {
            double x, z;
            if (state_->reference.value) {
                const std::array<Num, 2>& point = state_->reference.value->at(static_cast<std::size_t>(t));
                x = point[0].value;
                z = point[1].value;
            } else {
                x = (region[0].value + region[2].value) / 2;
                z = (region[1].value + region[3].value) / 2;
            }
            for (const auto& row : avoid_contact_rows(c.leg, t, c.reason, c.block.id, region, x, z))
                if (!ruled_out(interaction_reachability(envelopes, {{row}, {}, {}}))) rows.push_back({row});
        }
        item.rows = std::move(rows);
        item.contact_check.reset();
    }
    if (item.cluster_id) item = prepare_encounter(*this, item, envelopes);
    return item;
}

std::optional<VariantOption> ConstraintVariants::option(const VariantItem& item, VariantCursor& cursor) {
    const VariantItem prepared = prepare_item(item);
    if (prepared.rows) {
        const std::int64_t index = cursor.index.value_or(0);
        if (index == static_cast<std::int64_t>(prepared.rows->size())) return std::nullopt;
        cursor.index = index + 1;
        return VariantOption{prepared.rows->at(index), {}};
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
        if (item->cluster_id) {
            const std::vector<EncounterPhase>& phases = *item->phases;
            std::int64_t options = 0;
            for (const auto& p : phases) options += static_cast<std::int64_t>(p.options.items.size());
            rank = {phases.empty() ? -1 : phases[0].at, options, index};
        }
        if (!best || rank < std::get<0>(*best)) best.emplace(rank, index, item);
        if (item->role == "contact_region") break;
    }
    node.chosen_item = std::get<1>(*best);
    node.prepared = *std::get<2>(*best);
}

std::optional<BranchChoice> ConstraintVariants::branch_choice(const VariantItem& item, const VariantOption& option,
                                                              const std::optional<std::vector<SideKey>>& sides) const {
    // The intermediate choice a decision check makes for this item: a closed obstacle segment's side family, or a
    // contact region's or contact check's exact rows. Open segments stay undecided.
    BranchChoice b;
    if (item.cluster_id) {
        const std::vector<bool>& ground = profile().grounded;
        const bool landed = through_ < static_cast<std::int64_t>(ground.size()) && ground[through_];
        if (*item.end >= through_ && !landed) return std::nullopt;
        b.kind = "cluster";
        b.cluster_id = *item.cluster_id;
        b.begin = *item.begin;
        b.end = *item.end;
        b.sides = sides.value_or(std::vector<SideKey>{});
        return b;
    }
    b.rows = digest(to_value(canonical_rows(option.rows)));
    if (item.role == "contact_region") {
        b.kind = "region";
        b.surface = *item.surface;
        b.offset = *item.offset;
    } else if (item.role == "walk_off") {
        b.kind = "walk_off";
        b.solids = *item.solids;
        b.offset = *item.offset;
    } else if (item.identity) {
        b.kind = "contact";
        b.solid = item.identity->solid;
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
        if (ruled_out(analyzed->proof)) {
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
            std::vector<std::pair<std::string, BranchChoice>> branches;
            for (const VariantChoice& c : ordered)
                if (c.branch) branches.emplace_back(dumps(codec::encode(*c.branch), true, false), *c.branch);
            std::stable_sort(branches.begin(), branches.end(),
                             [](const auto& a, const auto& b) { return a.first < b.first; });
            Variant variant;
            for (auto& [_, branch] : branches) variant.branch_choices.push_back(std::move(branch));
            variant.branch_key = digest(codec::encode(variant.branch_choices));
            if (std::find(s.seen.begin(), s.seen.end(), key) != s.seen.end()) {
                ++s.duplicate_variants;
                continue;
            }
            s.seen.push_back(key);
            ++s.emitted;
            for (ConstraintRow row : rows) {
                row.t1.reset();
                variant.rows.push_back(std::move(row));
            }
            variant.selected_passages = done.passages;
            for (Passage observed : done.passages) {
                observed.kind = "passage";
                variant.semantic_observations.push_back(std::move(observed));
            }
            Array family;
            for (const VariantChoice& c : ordered) {
                family.push_back(array({integer_value(c.item), c.sides ? codec::encode(*c.sides)
                                                               : c.key   ? text(*c.key)
                                                                         : Value{nullptr}}));
                if (c.switches) variant.switches.insert(variant.switches.end(), c.switches->begin(), c.switches->end());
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
        if (ruled_out(child_analysis->proof)) {
            excluded(rows, child_analysis->proof, &*current.chosen_item, &option);
            current.selected.reset();
            continue;
        }
        VariantChoice choice;
        choice.item = *current.chosen_item;
        if (option.passage) {
            choice.sides.emplace();
            for (const EncounterSide& side : option.passage->faces) choice.sides->push_back(side.key);
            choice.switches.emplace();
            for (std::int64_t a : option.passage->switch_phases) choice.switches->push_back(a / 3);
        } else {
            choice.key = effective_key(option.rows);
        }
        choice.branch = branch_choice(item, option, choice.sides);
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
