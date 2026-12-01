#include "pkc/movement/ladder/schedules.hpp"

#include <algorithm>
#include <cctype>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "../../codec.hpp"
#include "../../program_records.hpp"
#include "../../schema.hpp"
#include "schedule_records.hpp"
#include "schedules_internal.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/ladder/ceiling.hpp"
#include "pkc/movement/units.hpp"
#include "pkc/movement/vertical_profiles.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

bool is_text(const Value& value, const char* expected) {
    return std::holds_alternative<std::string>(value.data) && as_text(value) == expected;
}

std::int64_t setdefault_integer(Object& config, const char* key, std::int64_t fallback, std::int64_t lo, std::int64_t hi) {
    return integer(get_or_insert(config, key, integer_value(fallback)), key, lo, hi);
}

bool setdefault_boolean(Object& config, const char* key, bool fallback, const char* message) {
    const Value& value = get_or_insert(config, key, boolean(fallback));
    if (!std::holds_alternative<bool>(value.data)) fail(message);
    return std::get<bool>(value.data);
}

bool unique(const Array& values) {
    for (std::size_t i = 0; i < values.size(); ++i)
        for (std::size_t j = i + 1; j < values.size(); ++j)
            if (json_equal(values[i], values[j])) return false;
    return true;
}

// The events as validate_contact_events leaves them on a shared-movement route of one n-tick leg.
std::vector<ContactEvent> checked_events(const Value& events, std::int64_t n) {
    Object route{{"contactEvents", events}, {"airtimes", array({integer_value(n)})}, {"sharedMovement", boolean(true)}};
    validate_contact_events(route);
    return contact_events_from_value(at(route, "contactEvents"));
}

struct Stats {
    std::int64_t skeleton_origins = 0, duplicate_skeletons = 0, skeletons = 0, mask_work = 0, vertical_traces = 0,
                 generated = 0, entry_delay_clipped = 0;
    OrderedMap<std::int64_t> rejected;  // counts by reason, in first-seen order
    void reject(const std::string& reason) { rejected[reason] += 1; }
};

// A schedule before its sneaks: the context's fields and a unit program's climb, with the program's units.
struct Skeleton {
    LadderSchedule schedule;
    std::vector<MovementUnit> units;
};

// What the unit generators read of a schedule context.
UnitContext unit_context(const LadderSchedule& context) {
    UnitContext out;
    out.ticks = context.ticks;
    out.entry_state = context.entry_state;
    out.exit_state = context.exit_state;
    out.exit_kind = context.exit_kind;
    out.allow_primary_climb = context.allow_primary_climb;
    out.first_hit_lower_bound = context.first_hit_lower_bound;
    out.contact_events = context.contact_events;
    return out;
}

// The context merged with each variant that has a new hit mask.
class ContextSkeletons {
public:
    ContextSkeletons(LadderSchedule context, Stats& stats) : context_(std::move(context)), stats_(stats) {}

    std::optional<Skeleton> next() {
        if (!variants_) variants_.emplace(unit_context(context_));
        while (std::optional<UnitVariant> variant = variants_->next()) {
            ++stats_.skeleton_origins;
            if (std::find(seen_.begin(), seen_.end(), variant->hit) != seen_.end()) {
                ++stats_.duplicate_skeletons;
                continue;
            }
            seen_.push_back(variant->hit);
            Skeleton skeleton{context_, std::move(variant->units)};
            LadderSchedule& s = skeleton.schedule;
            s.hit = std::move(variant->hit);
            s.climb_window = variant->climb_window;
            s.stop_inputs = std::move(variant->stop_inputs);
            s.beginning_stop = variant->beginning_stop;
            s.end_stop = variant->end_stop;
            return skeleton;
        }
        return std::nullopt;
    }

private:
    LadderSchedule context_;
    Stats& stats_;
    std::optional<UnitPrograms> variants_;
    std::vector<std::vector<bool>> seen_;
};

struct MaskItem {
    std::optional<LadderSchedule> schedule;  // a candidate, else a trace with its rejection reason (if any)
    std::optional<std::string> rejection;
};

// _mask_work(skeleton, config): the vertical traces of each sneak prefix, then the sneak tails of the accepted ones.
class MaskWork {
public:
    MaskWork(Skeleton skeleton, const LadderRequest& config) : skeleton_(std::move(skeleton)), config_(config) {}

    std::optional<MaskItem> next() {
        if (!started_) start();
        // A trace was the last item: resume in the tail half of that loop pass.
        bool resume_tail = tail_due_;
        tail_due_ = false;
        while (true) {
            if (!resume_tail) {
                if (exhausted_ && tails_.empty()) return std::nullopt;
                if (!exhausted_) {
                    const std::optional<std::vector<bool>> sneak = prefixes_->next();
                    if (sneak) {
                        tail_due_ = true;
                        return trace_item(*sneak);
                    }
                    exhausted_ = true;
                }
            }
            resume_tail = false;
            if (tails_.empty()) continue;
            Tail tail = tails_.front();
            tails_.pop_front();
            const std::optional<std::vector<bool>> suffix = tail.masks->next();
            if (!suffix) continue;
            tails_.push_back(tail);
            return MaskItem{candidate(*tail.trace, *suffix), std::nullopt};
        }
    }

private:
    struct Tail {
        std::shared_ptr<const Trace> trace;
        std::shared_ptr<SneakPatterns> masks;
    };

    void start() {
        started_ = true;
        const LadderSchedule& skeleton = skeleton_.schedule;
        n_ = skeleton.ticks;
        entry_ = skeleton.entry_state;
        exit_ = skeleton.exit_state;
        for (std::int64_t t = 0; t <= n_; ++t) ladder_.push_back(entry_ <= t && t < exit_);
        const std::vector<ContactEvent>& extra = skeleton.contact_events;
        std::vector<std::int64_t> primary;
        for (std::size_t t = 0; t < skeleton.hit.size(); ++t) {
            bool actual = skeleton.hit[t];
            if (actual) primary.push_back(static_cast<std::int64_t>(t));
            for (const ContactEvent& event : extra)
                actual = actual || (event.axis != "Y" && event.offset == static_cast<std::int64_t>(t));
            actual_hits_.push_back(actual);
        }
        std::int64_t last_offset = 0;
        for (const ContactEvent& event : extra) {
            last_offset = std::max(last_offset, event.offset + 1);
            if (event.axis != "Y") continue;
            VerticalContact row;
            row.state = event.offset + 1;
            row.plane = event.plane.value();
            row.direction = event.direction;
            if (event.role == "step") row.step = true;
            vertical_.push_back(std::move(row));
        }
        min_landing_ = std::max(exit_, last_offset);
        std::vector<std::int64_t> eligible;
        for (const std::int64_t t : sneak_domain(skeleton_.units, unit_context(skeleton), primary))
            if (t < exit_) eligible.push_back(t);
        prefixes_ = std::make_unique<SneakPatterns>(n_, eligible, entry_);
        finish_ = config_.finish_at_exit;
    }

    MaskItem trace_item(const std::vector<bool>& sneak) {
        std::vector<Nullable<Num>> jump(static_cast<std::size_t>(n_));
        if (config_.jump_at_start) jump[0].value = flt(f32(.42));
        TraceOptions options;
        if (!finish_) options.target_top = config_.target_top;
        options.min_landing_state = min_landing_;
        options.occupied_y = std::make_pair(whole(config_.min_y), whole(config_.max_y));
        options.stop_on_landing = true;
        auto trace = std::make_shared<const Trace>(trace_ladder_schedule(config_.initial, ladder_, sneak, actual_hits_,
                                                                         jump, vertical_, flt(.005), options));
        const LadderSchedule& skeleton = skeleton_.schedule;
        std::optional<std::string> reason;
        const auto outside = [&] {
            for (std::size_t t = 0; t < trace->position.size(); ++t) {
                const double y = trace->position[t].value;
                if (ladder_.at(t) && !(config_.min_y <= y && y < config_.max_y)) return true;
            }
            return false;
        };
        if (std::any_of(trace->failures.begin(), trace->failures.end(),
                        [](const VerticalFailure& f) { return f.reason == "occupied_y_outside_region"; })) {
            reason = "inside_y";
        } else if (trace->status == "invalid") {
            reason = "vertical_model";
        } else if (trace->ticks < exit_) {
            reason = "early_landing";
        } else if (finish_ && trace->status != "simulated") {
            reason = "airborne_terminal_required";
        } else if (outside()) {
            reason = "inside_y";
        } else if (!exit_matches(skeleton.exit_kind, trace->position.at(static_cast<std::size_t>(exit_)).value,
                                 static_cast<double>(config_.min_y), static_cast<double>(config_.max_y))) {
            reason = skeleton.exit_kind + "_exit_y";
        } else if (!finish_ && trace->status != "landed") {
            reason = "landing_horizon";
        }
        if (!reason) {
            std::vector<std::int64_t> tail;
            for (std::int64_t t = exit_; t < trace->ticks; ++t) tail.push_back(t);
            tails_.push_back({trace, std::make_shared<SneakPatterns>(trace->ticks, tail, std::nullopt)});
        }
        return {std::nullopt, reason};
    }

    LadderSchedule candidate(Trace trace, const std::vector<bool>& suffix) const {
        LadderSchedule out = skeleton_.schedule;
        const std::int64_t ticks = trace.ticks;
        out.ticks = ticks;
        out.hit.resize(std::min<std::size_t>(static_cast<std::size_t>(ticks), out.hit.size()));
        std::vector<bool> sneak;
        for (std::size_t t = 0; t < std::min(trace.sneak.size(), suffix.size()); ++t)
            sneak.push_back(trace.sneak[t] || suffix[t]);
        out.sneak = sneak;
        out.ladder_ticks = trace.ladder_ticks;
        trace.sneak = sneak;
        trace.vertical.sneak = sneak;
        out.trace = std::move(trace);
        out.post_exit_ticks = ticks - exit_;
        out.first_clamped_input = entry_;
        out.exit_input = exit_ - 1;
        if (exit_ >= 2) out.last_climb_eligible_input.value = exit_ - 2;
        out.movement_units = materialize_generated_units(skeleton_.units, ticks, sneak);
        out.terminal = finish_ ? "airborne" : "landed";
        return out;
    }

    Skeleton skeleton_;
    const LadderRequest& config_;
    bool started_ = false, exhausted_ = false, finish_ = false, tail_due_ = false;
    std::int64_t n_ = 0, entry_ = 0, exit_ = 0, min_landing_ = 0;
    std::vector<bool> ladder_, actual_hits_;
    std::vector<VerticalContact> vertical_;
    std::unique_ptr<SneakPatterns> prefixes_;
    std::deque<Tail> tails_;
};

// _round_robin(streams): one item from each live stream in turn.
template <typename Stream, typename Item>
class RoundRobin {
public:
    explicit RoundRobin(std::vector<std::shared_ptr<Stream>> streams) : queue_(streams.begin(), streams.end()) {}

    std::optional<Item> next() {
        while (!queue_.empty()) {
            std::shared_ptr<Stream> stream = queue_.front();
            queue_.pop_front();
            std::optional<Item> value = stream->next();
            if (!value) continue;
            queue_.push_back(stream);
            return value;
        }
        return std::nullopt;
    }

private:
    std::deque<std::shared_ptr<Stream>> queue_;
};

}  // namespace

LadderRequest prepare_ladder_request(const Value& request) {
    if (!is_object(request)) fail("Expected a ladder schedule request");
    Object config = fields(request);
    static const std::set<std::string> allowed = {
        "version", "initial", "region", "entries", "targetTop", "exitKinds", "exitStates", "maxInputs", "entryDelay",
        "jumpAtStart", "allowPrimaryClimb", "maxSkeletons", "maxMaskWork", "maxSchedules", "contactVariants",
        "finishAtExit"};
    const Value& version = get_or_null(config, "version");
    if (std::any_of(config.begin(), config.end(), [](const auto& kv) { return !allowed.count(kv.first); }) ||
        !std::holds_alternative<std::int64_t>(version.data) || as_int(version) != 1)
        fail("Expected a version 1 ladder schedule request with supported fields");
    LadderRequest out;
    out.max_inputs = setdefault_integer(config, "maxInputs", 40, 1, 200);
    out.entry_delay = setdefault_integer(config, "entryDelay", 5, 0, 5);
    out.max_skeletons = setdefault_integer(config, "maxSkeletons", 2048, 1, 200000);
    out.max_mask_work = setdefault_integer(config, "maxMaskWork", 200000, 1, 2000000);
    out.max_schedules = setdefault_integer(config, "maxSchedules", 10000, 1, 200000);
    const std::int64_t n = out.max_inputs;
    out.finish_at_exit = setdefault_boolean(config, "finishAtExit", false, "finishAtExit must be boolean");
    if (!out.finish_at_exit) out.target_top = number(get_or_null(config, "targetTop"), "target top");
    const Value region_value = get_or_null(config, "region");
    if (!is_object(region_value) || fields(region_value).size() != 2 || !get(fields(region_value), "minY") ||
        !get(fields(region_value), "maxY"))
        fail("Supply one contiguous vertical ladder region");
    const Object& region = fields(region_value);
    out.min_y = integer(at(region, "minY"), "region minY", -30000000, 30000000);
    out.max_y = integer(at(region, "maxY"), "region maxY", out.min_y + 1, 30000001);
    const Value initial = get_or_null(config, "initial");
    if (!is_object(initial)) fail("Supply an initial scalar Y state");
    out.initial = initial_y_state(initial);
    out.allow_primary_climb =
        setdefault_boolean(config, "allowPrimaryClimb", true, "allowPrimaryClimb must be boolean");
    out.jump_at_start = setdefault_boolean(config, "jumpAtStart", false, "jumpAtStart must be boolean");
    if (out.jump_at_start && !out.initial.on_ground) fail("A launch jump requires initial ground");
    const Value entries_value = get_or_null(config, "entries");
    if (!is_list(entries_value) || items(entries_value).empty() || items(entries_value).size() > 64)
        fail("Supply 1 through 64 validated entry windows");
    static const std::set<std::string> entry_keys = {"family", "channel", "firstValidatedState", "firstCandidateState",
                                                     "unresolvedStates", "firstHitLowerBounds", "contactEvents"};
    std::set<std::pair<std::string, std::string>> seen;
    for (const Value& entry_value : items(entries_value)) {
        if (!is_object(entry_value) ||
            std::any_of(fields(entry_value).begin(), fields(entry_value).end(),
                        [](const auto& kv) { return !entry_keys.count(kv.first); }))
            fail("Invalid entry window");
        const Object& given = fields(entry_value);
        const Value& family = get_or_null(given, "family");
        if (!is_text(family, "front") && !is_text(family, "side")) fail("Entry family must be front or side");
        const Value* channel_value = get(given, "channel");
        const Value& channel = channel_value ? *channel_value : family;
        if (!std::holds_alternative<std::string>(channel.data) || as_text(channel).empty() ||
            seen.count({as_text(family), as_text(channel)}))
            fail("Entry channels must be unique and nonempty");
        seen.insert({as_text(family), as_text(channel)});
        LadderEntry entry;
        entry.family = as_text(family);
        entry.channel = as_text(channel);
        const Value* first = get(given, "firstValidatedState");
        if (static_cast<bool>(first) == static_cast<bool>(get(given, "firstCandidateState")))
            fail("Supply one validated or unprobed candidate entry state");
        const std::int64_t state =
            integer(first ? *first : at(given, "firstCandidateState"), "first entry state", 0, n - 1);
        (first ? entry.first_validated_state : entry.first_candidate_state) = state;
        const Value* unresolved_value = get(given, "unresolvedStates");
        const Value unresolved = unresolved_value ? *unresolved_value : array({});
        if (!is_list(unresolved) || !unique(items(unresolved))) fail("Invalid unresolved entry states");
        for (const Value& earlier : items(unresolved))
            entry.unresolved_states.push_back(integer(earlier, "unresolved earlier entry", 0, state - 1));
        const Value* bounds = get(given, "firstHitLowerBounds");
        if (bounds && !is_object(*bounds)) fail("First hit lower bounds require an entry-state mapping");
        if (bounds) {
            entry.first_hit_lower_bounds.emplace();
            for (const auto& [key, value] : fields(*bounds)) {
                if (key.empty() || !std::all_of(key.begin(), key.end(),
                                                [](char c) { return std::isdigit(static_cast<unsigned char>(c)); }))
                    fail("First hit lower bound keys require decimal entry states");
                const std::int64_t bounded = key.size() > 18 ? INT64_MAX : std::stoll(key);
                integer(integer_value(bounded), "bounded entry state", state, n - 1);
                (*entry.first_hit_lower_bounds)[key] = integer(value, "first hit lower bound", 0, n);
            }
        }
        out.entries.push_back(std::move(entry));
    }
    const Value* variants_given = get(config, "contactVariants");
    const Value variants_value = variants_given ? *variants_given : array({array({})});
    if (!is_list(variants_value) || items(variants_value).empty() || items(variants_value).size() > 256)
        fail("Supply 1 through 256 contact variants");
    for (const Value& selected : items(variants_value)) out.contact_variants.push_back(checked_events(selected, n));
    for (std::size_t i = 0; i < out.entries.size(); ++i) {
        const Value* events = get(fields(items(entries_value)[i]), "contactEvents");
        if (events) {
            out.entries[i].contact_events = checked_events(*events, n);
        } else {
            checked_events(array({}), n);
        }
    }
    const Value* kinds_given = get(config, "exitKinds");
    const Value kinds = kinds_given ? *kinds_given : array({text("side"), text("top"), text("bottom")});
    if (!is_list(kinds) || items(kinds).empty() || !unique(items(kinds)) ||
        std::any_of(items(kinds).begin(), items(kinds).end(), [](const Value& k) {
            return !is_text(k, "side") && !is_text(k, "top") && !is_text(k, "bottom");
        }))
        fail("Exit kinds must be unique side/top/bottom choices");
    for (const Value& k : items(kinds)) out.exit_kinds.push_back(as_text(k));
    const Value* states_given = get(config, "exitStates");
    Array all_states;
    for (std::int64_t s = 1; s <= n; ++s) all_states.push_back(integer_value(s));
    const Value states = states_given ? *states_given : array(all_states);
    if (!is_list(states) || items(states).empty() || !unique(items(states))) fail("Supply unique exit states");
    for (const Value& state : items(states)) out.exit_states.push_back(integer(state, "exit state", 1, n));
    return out;
}

Value generate_ladder_schedules(const Value& request, const ScheduleStops& stops) {
    const LadderRequest config = prepare_ladder_request(request);
    const std::int64_t max_inputs = config.max_inputs, delay = config.entry_delay;
    const bool finish = config.finish_at_exit;
    Stats stats;
    std::vector<LadderSchedule> contexts;
    Array windows;
    std::vector<std::int64_t> exit_states = config.exit_states;
    std::sort(exit_states.begin(), exit_states.end());
    for (const LadderEntry& entry : config.entries) {
        const std::int64_t first = entry.first_validated_state ? *entry.first_validated_state
                                                               : entry.first_candidate_state.value();
        std::vector<std::int64_t> states;
        for (std::int64_t d = 0; d <= delay; ++d)
            if (first + d < max_inputs) states.push_back(first + d);
        stats.entry_delay_clipped += delay + 1 - static_cast<std::int64_t>(states.size());
        windows.push_back(object(with(fields(codec::encode(entry)), "entryStates", codec::encode(states))));
        const std::vector<ContactEvent> own = entry.contact_events.value_or(std::vector<ContactEvent>{});
        for (const std::int64_t state : states) {
            for (const std::int64_t exit_state : exit_states) {
                if (exit_state <= state) continue;
                for (const std::string& kind : config.exit_kinds) {
                    for (const std::vector<ContactEvent>& variant : config.contact_variants) {
                        std::vector<ContactEvent> combined = own;
                        combined.insert(combined.end(), variant.begin(), variant.end());
                        if (finish && std::any_of(combined.begin(), combined.end(), [&](const ContactEvent& e) {
                                return e.offset >= exit_state;
                            }))
                            continue;
                        Array stated;
                        for (ContactEvent e : combined) {
                            e.state = e.offset + 1;
                            stated.push_back(codec::encode(e));
                        }
                        Array merged;
                        try {
                            merged = merge_contacts(stated, false);
                        } catch (const std::invalid_argument&) {
                            continue;
                        }
                        LadderSchedule context;
                        context.entry_family = entry.family;
                        context.entry_channel = entry.channel;
                        context.entry_state = state;
                        context.entry_delay = state - first;
                        context.allow_primary_climb = config.allow_primary_climb;
                        context.first_hit_lower_bound = 0;
                        if (entry.first_hit_lower_bounds)
                            if (const std::int64_t* bound = entry.first_hit_lower_bounds->find(std::to_string(state)))
                                context.first_hit_lower_bound = *bound;
                        context.exit_state = exit_state;
                        context.exit_kind = kind;
                        context.ticks = finish ? exit_state : max_inputs;
                        context.contact_events = contact_events_from_value(array(std::move(merged)));
                        contexts.push_back(std::move(context));
                    }
                }
            }
        }
    }
    std::vector<std::shared_ptr<ContextSkeletons>> sources;
    for (LadderSchedule& context : contexts)
        sources.push_back(std::make_shared<ContextSkeletons>(std::move(context), stats));
    RoundRobin<ContextSkeletons, Skeleton> stream(std::move(sources));
    std::vector<Skeleton> skeletons;
    bool skeleton_limited = false;
    const auto max_skeletons = static_cast<std::size_t>(config.max_skeletons);
    while (std::optional<Skeleton> skeleton = stream.next()) {
        if (skeletons.size() >= max_skeletons) {
            skeleton_limited = true;
            break;
        }
        skeletons.push_back(std::move(*skeleton));
    }
    stats.skeletons = static_cast<std::int64_t>(skeletons.size());
    std::vector<std::shared_ptr<MaskWork>> work;
    for (Skeleton& skeleton : skeletons) work.push_back(std::make_shared<MaskWork>(std::move(skeleton), config));
    RoundRobin<MaskWork, MaskItem> masks(std::move(work));
    Array schedules;
    std::string termination = "exhausted";
    bool work_limited = false;
    std::map<std::pair<std::int64_t, std::int64_t>, Array> groups;
    const auto max_schedules = static_cast<std::size_t>(config.max_schedules);
    while (std::optional<MaskItem> item = masks.next()) {
        if (stops.deadline_passed && stops.deadline_passed()) {
            termination = "deadline";
            work_limited = true;
            break;
        }
        if (stops.cancelled && stops.cancelled()) {
            termination = "cancelled";
            break;
        }
        if (stats.mask_work >= config.max_mask_work) {
            termination = "mask_work_limit";
            work_limited = true;
            break;
        }
        ++stats.mask_work;
        if (!item->schedule) {
            ++stats.vertical_traces;
            if (item->rejection) stats.reject(*item->rejection);
            continue;
        }
        if (schedules.size() >= max_schedules) {
            termination = "schedule_limit";
            work_limited = true;
            break;
        }
        Value schedule;
        try {
            schedule = codec::encode(own_schedule_ceilings(*item->schedule, std::nullopt));
        } catch (const std::invalid_argument&) {
            stats.reject("ladder_ceiling_successor");
            continue;
        }
        groups[{item->schedule->ticks, item->schedule->post_exit_ticks}].push_back(
            integer_value(static_cast<std::int64_t>(schedules.size())));
        schedules.push_back(std::move(schedule));
    }
    if (termination == "exhausted" && skeleton_limited) termination = "skeleton_limit";
    stats.generated = static_cast<std::int64_t>(schedules.size());
    Array timing;
    for (const auto& [key, indices] : groups)
        timing.push_back(object({{"airtime", integer_value(key.first)},
                                 {"postExitTicks", integer_value(key.second)},
                                 {"scheduleIndices", array(indices)}}));
    const Value stats_value = object({{"skeletonOrigins", integer_value(stats.skeleton_origins)},
                                      {"duplicateSkeletons", integer_value(stats.duplicate_skeletons)},
                                      {"skeletons", integer_value(stats.skeletons)},
                                      {"maskWork", integer_value(stats.mask_work)},
                                      {"verticalTraces", integer_value(stats.vertical_traces)},
                                      {"generated", integer_value(stats.generated)},
                                      {"rejected", codec::encode(stats.rejected)},
                                      {"entryDelayClipped", integer_value(stats.entry_delay_clipped)}});
    return object({{"status", text("generated")},
                   {"schedules", array(schedules)},
                   {"entryWindows", array(windows)},
                   {"stats", stats_value},
                   {"termination", text(termination)},
                   {"generationComplete", boolean(termination == "exhausted")},
                   {"heuristicDrops", boolean(skeleton_limited || work_limited)},
                   {"timingGroups", array(timing)},
                   {"validationLevel", text("vertical_schedule_only")},
                   {"horizontalSolve", text("not_run")},
                   {"horizontalRanking", text("not_run")}});
}

}  // namespace pkc
