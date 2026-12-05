#include "pkc/movement/ladder/schedules.hpp"

#include <algorithm>
#include <cctype>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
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

bool unique(const Array& values) {
    for (std::size_t i = 0; i < values.size(); ++i)
        for (std::size_t j = i + 1; j < values.size(); ++j)
            if (json_equal(values[i], values[j])) return false;
    return true;
}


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
    ContextSkeletons(LadderSchedule context, ScheduleStats& stats) : context_(std::move(context)), stats_(stats) {}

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
    ScheduleStats& stats_;
    std::optional<UnitPrograms> variants_;
    std::vector<std::vector<bool>> seen_;
};

struct MaskItem {
    std::optional<LadderSchedule> schedule;  // a candidate, else a trace with its rejection reason (if any)
    std::optional<ScheduleRejection> rejection;
};

ScheduleRejection wrong_exit(LadderExitKind kind) {
    switch (kind) {
    case LadderExitKind::bottom: return ScheduleRejection::bottom_exit_y;
    case LadderExitKind::side: return ScheduleRejection::side_exit_y;
    case LadderExitKind::top: return ScheduleRejection::top_exit_y;
    }
    throw std::logic_error("Unknown ladder exit kind");
}

// Vertical traces of each sneak prefix, then the sneak tails of the accepted ones.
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
                actual = actual || (event.axis != Axis::y && event.offset == static_cast<std::int64_t>(t));
            actual_hits_.push_back(actual);
        }
        std::int64_t last_offset = 0;
        for (const ContactEvent& event : extra) {
            last_offset = std::max(last_offset, event.offset + 1);
            if (event.axis != Axis::y) continue;
            VerticalContact row;
            row.state = event.offset + 1;
            row.plane = event.plane.value();
            row.direction = event.direction;
            if (event.role == ContactRole::step) row.step = true;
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
        std::optional<ScheduleRejection> reason;
        const auto outside = [&] {
            for (std::size_t t = 0; t < trace->position.size(); ++t) {
                const double y = trace->position[t].value;
                if (ladder_.at(t) && !(config_.min_y <= y && y < config_.max_y)) return true;
            }
            return false;
        };
        if (std::any_of(trace->failures.begin(), trace->failures.end(),
                        [](const VerticalFailure& f) {
                            return f.reason == VerticalFailureReason::occupied_y_outside_region;
                        })) {
            reason = ScheduleRejection::inside_y;
        } else if (trace->status == TraceStatus::invalid) {
            reason = ScheduleRejection::vertical_model;
        } else if (trace->ticks < exit_) {
            reason = ScheduleRejection::early_landing;
        } else if (finish_ && trace->status != TraceStatus::simulated) {
            reason = ScheduleRejection::airborne_terminal_required;
        } else if (outside()) {
            reason = ScheduleRejection::inside_y;
        } else if (!exit_matches(skeleton.exit_kind, trace->position.at(static_cast<std::size_t>(exit_)).value,
                                 static_cast<double>(config_.min_y), static_cast<double>(config_.max_y))) {
            reason = wrong_exit(skeleton.exit_kind);
        } else if (!finish_ && trace->status != TraceStatus::landed) {
            reason = ScheduleRejection::landing_horizon;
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
        out.terminal = finish_ ? LadderTerminal::airborne : LadderTerminal::landed;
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

// Yields one item from each live stream in turn.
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

std::vector<ContactEvent> checked_events(const std::vector<ContactEvent>& events, std::int64_t n) {
    std::vector<ContactEvent> checked = events;
    validate_contact_events(checked, {n}, true);
    return checked;
}

LadderRequest checked_ladder_request(LadderRequest request) {
    const std::int64_t n = check_range(request.max_inputs, "maxInputs", 1, 200);
    check_range(request.entry_delay, "entryDelay", 0, 5);
    check_range(request.max_skeletons, "maxSkeletons", 1, 200000);
    check_range(request.max_mask_work, "maxMaskWork", 1, 2000000);
    check_range(request.max_schedules, "maxSchedules", 1, 200000);
    if (!request.finish_at_exit) request.target_top = check_finite(request.target_top, "target top");
    check_range(request.min_y, "region minY", -30000000, 30000000);
    check_range(request.max_y, "region maxY", request.min_y + 1, 30000001);
    if (request.jump_at_start && !request.initial.on_ground) fail("A launch jump requires initial ground");
    if (request.entries.empty() || request.entries.size() > 64) fail("Supply 1 through 64 validated entry windows");
    std::set<std::pair<LadderEntryFamily, std::string>> seen;
    for (LadderEntry& entry : request.entries) {
        if (entry.channel.empty() || !seen.insert({entry.family, entry.channel}).second)
            fail("Entry channels must be unique and nonempty");
        if (entry.first_validated_state.has_value() == entry.first_candidate_state.has_value())
            fail("Supply one validated or unprobed candidate entry state");
        const std::int64_t state = check_range(
            entry.first_validated_state ? *entry.first_validated_state : *entry.first_candidate_state,
            "first entry state", 0, n - 1);
        if (std::set<std::int64_t>(entry.unresolved_states.begin(), entry.unresolved_states.end()).size() !=
            entry.unresolved_states.size())
            fail("Invalid unresolved entry states");
        for (const std::int64_t earlier : entry.unresolved_states)
            check_range(earlier, "unresolved earlier entry", 0, state - 1);
        if (entry.first_hit_lower_bounds)
            for (const auto& [key, bound] : entry.first_hit_lower_bounds->items) {
                if (key.empty() || !std::all_of(key.begin(), key.end(),
                                                [](char c) { return std::isdigit(static_cast<unsigned char>(c)); }))
                    fail("First hit lower bound keys require decimal entry states");
                const std::int64_t bounded = key.size() > 18 ? INT64_MAX : std::stoll(key);
                check_range(bounded, "bounded entry state", state, n - 1);
                check_range(bound, "first hit lower bound", 0, n);
            }
    }
    if (request.contact_variants.empty() || request.contact_variants.size() > 256)
        fail("Supply 1 through 256 contact variants");
    for (std::vector<ContactEvent>& variant : request.contact_variants) variant = checked_events(variant, n);
    for (LadderEntry& entry : request.entries) {
        if (entry.contact_events) {
            entry.contact_events = checked_events(*entry.contact_events, n);
        } else {
            checked_events(std::vector<ContactEvent>{}, n);
        }
    }
    const std::set<LadderExitKind> kinds(request.exit_kinds.begin(), request.exit_kinds.end());
    if (request.exit_kinds.empty() || kinds.size() != request.exit_kinds.size())
        fail("Exit kinds must be unique side/top/bottom choices");
    if (const auto& states = request.exit_states) {
        if (states->empty() || std::set<std::int64_t>(states->begin(), states->end()).size() != states->size())
            fail("Supply unique exit states");
        for (const std::int64_t state : *states) check_range(state, "exit state", 1, n);
    }
    return request;
}

LadderRequest prepare_ladder_request(const Value& request) {
    if (!is_object(request)) fail("Expected a ladder schedule request");
    const Object& config = fields(request);
    static const std::set<std::string> allowed = {
        "version", "initial", "region", "entries", "targetTop", "exitKinds", "exitStates", "maxInputs", "entryDelay",
        "jumpAtStart", "allowPrimaryClimb", "maxSkeletons", "maxMaskWork", "maxSchedules", "contactVariants",
        "finishAtExit"};
    const Value& version = get_or_null(config, "version");
    if (std::any_of(config.begin(), config.end(), [](const auto& kv) { return !allowed.count(kv.first); }) ||
        !std::holds_alternative<std::int64_t>(version.data) || as_int(version) != 1)
        fail("Expected a version 1 ladder schedule request with supported fields");
    LadderRequest out;
    const auto whole_number = [&](const char* key, std::int64_t& field) {
        if (const Value* v = get(config, key)) field = integer(*v, key, INT64_MIN, INT64_MAX);
    };
    const auto flag = [&](const char* key, bool& field, const char* message) {
        if (const Value* v = get(config, key)) {
            if (!std::holds_alternative<bool>(v->data)) fail(message);
            field = std::get<bool>(v->data);
        }
    };
    whole_number("maxInputs", out.max_inputs);
    whole_number("entryDelay", out.entry_delay);
    whole_number("maxSkeletons", out.max_skeletons);
    whole_number("maxMaskWork", out.max_mask_work);
    whole_number("maxSchedules", out.max_schedules);
    const std::int64_t n = check_range(out.max_inputs, "maxInputs", 1, 200);
    flag("finishAtExit", out.finish_at_exit, "finishAtExit must be boolean");
    if (const Value* top = get(config, "targetTop"); top && !is_null(*top) && !out.finish_at_exit)
        out.target_top = number(*top, "target top");
    const Value region_value = get_or_null(config, "region");
    if (!is_object(region_value) || fields(region_value).size() != 2 || !get(fields(region_value), "minY") ||
        !get(fields(region_value), "maxY"))
        fail("Supply one contiguous vertical ladder region");
    out.min_y = integer(at(fields(region_value), "minY"), "region minY", INT64_MIN, INT64_MAX);
    out.max_y = integer(at(fields(region_value), "maxY"), "region maxY", INT64_MIN, INT64_MAX);
    const Value initial = get_or_null(config, "initial");
    if (!is_object(initial)) fail("Supply an initial scalar Y state");
    out.initial = initial_y_state(initial);
    flag("allowPrimaryClimb", out.allow_primary_climb, "allowPrimaryClimb must be boolean");
    flag("jumpAtStart", out.jump_at_start, "jumpAtStart must be boolean");
    const Value entries_value = get_or_null(config, "entries");
    if (!is_list(entries_value)) fail("Supply 1 through 64 validated entry windows");
    static const std::set<std::string> entry_keys = {"family", "channel", "firstValidatedState", "firstCandidateState",
                                                     "unresolvedStates", "firstHitLowerBounds", "contactEvents"};
    for (const Value& entry_value : items(entries_value)) {
        if (!is_object(entry_value) ||
            std::any_of(fields(entry_value).begin(), fields(entry_value).end(),
                        [](const auto& kv) { return !entry_keys.count(kv.first); }))
            fail("Invalid entry window");
        const Object& given = fields(entry_value);
        const Value& family = get_or_null(given, "family");
        if (!is_text(family, "front") && !is_text(family, "side")) fail("Entry family must be front or side");
        const Value* channel = get(given, "channel");
        if (channel && !std::holds_alternative<std::string>(channel->data))
            fail("Entry channels must be unique and nonempty");
        LadderEntry entry;
        entry.family = codec::from_value<LadderEntryFamily>(family, "entryFamily");
        entry.channel = channel ? as_text(*channel) : std::string(codec::enum_name(entry.family));
        if (const Value* v = get(given, "firstValidatedState"))
            entry.first_validated_state = integer(*v, "first entry state", INT64_MIN, INT64_MAX);
        if (const Value* v = get(given, "firstCandidateState"))
            entry.first_candidate_state = integer(*v, "first entry state", INT64_MIN, INT64_MAX);
        if (const Value* unresolved = get(given, "unresolvedStates")) {
            if (!is_list(*unresolved) || !unique(items(*unresolved))) fail("Invalid unresolved entry states");
            for (const Value& earlier : items(*unresolved))
                entry.unresolved_states.push_back(integer(earlier, "unresolved earlier entry", INT64_MIN, INT64_MAX));
        }
        if (const Value* bounds = get(given, "firstHitLowerBounds")) {
            if (!is_object(*bounds)) fail("First hit lower bounds require an entry-state mapping");
            entry.first_hit_lower_bounds.emplace();
            for (const auto& [key, bound] : fields(*bounds))
                (*entry.first_hit_lower_bounds)[key] = integer(bound, "first hit lower bound", INT64_MIN, INT64_MAX);
        }
        if (const Value* events = get(given, "contactEvents"))
            entry.contact_events = checked_events(contact_events_from_value(*events), n);
        out.entries.push_back(std::move(entry));
    }
    if (const Value* variants = get(config, "contactVariants")) {
        if (!is_list(*variants)) fail("Supply 1 through 256 contact variants");
        out.contact_variants.clear();
        for (const Value& selected : items(*variants))
            out.contact_variants.push_back(checked_events(contact_events_from_value(selected), n));
    }
    if (const Value* kinds = get(config, "exitKinds")) {
        if (!is_list(*kinds)) fail("Exit kinds must be unique side/top/bottom choices");
        out.exit_kinds.clear();
        for (const Value& k : items(*kinds)) {
            if (!is_text(k, "side") && !is_text(k, "top") && !is_text(k, "bottom"))
                fail("Exit kinds must be unique side/top/bottom choices");
            out.exit_kinds.push_back(codec::from_value<LadderExitKind>(k, "exitKind"));
        }
    }
    if (const Value* states = get(config, "exitStates")) {
        if (!is_list(*states)) fail("Supply unique exit states");
        out.exit_states.emplace();
        for (const Value& state : items(*states))
            out.exit_states->push_back(integer(state, "exit state", INT64_MIN, INT64_MAX));
    }
    return checked_ladder_request(std::move(out));
}

LadderSchedules generate_ladder_schedules(const LadderRequest& config, const ScheduleStops& stops) {
    const std::int64_t max_inputs = config.max_inputs, delay = config.entry_delay;
    const bool finish = config.finish_at_exit;
    LadderSchedules out;
    ScheduleStats& stats = out.run.stats;
    std::vector<LadderSchedule> contexts;
    std::vector<std::int64_t> exit_states;
    if (config.exit_states) {
        exit_states = *config.exit_states;
    } else {
        for (std::int64_t state = 1; state <= max_inputs; ++state) exit_states.push_back(state);
    }
    std::sort(exit_states.begin(), exit_states.end());
    for (const LadderEntry& entry : config.entries) {
        const std::int64_t first = entry.first_validated_state ? *entry.first_validated_state
                                                               : entry.first_candidate_state.value();
        std::vector<std::int64_t> states;
        for (std::int64_t d = 0; d <= delay; ++d)
            if (first + d < max_inputs) states.push_back(first + d);
        stats.entry_delay_clipped += delay + 1 - static_cast<std::int64_t>(states.size());
        out.run.entry_windows.push_back({entry, states});
        const std::vector<ContactEvent> own = entry.contact_events.value_or(std::vector<ContactEvent>{});
        for (const std::int64_t state : states) {
            for (const std::int64_t exit_state : exit_states) {
                if (exit_state <= state) continue;
                for (const LadderExitKind kind : config.exit_kinds) {
                    for (const std::vector<ContactEvent>& variant : config.contact_variants) {
                        std::vector<ContactEvent> combined = own;
                        combined.insert(combined.end(), variant.begin(), variant.end());
                        if (finish && std::any_of(combined.begin(), combined.end(), [&](const ContactEvent& e) {
                                return e.offset >= exit_state;
                            }))
                            continue;
                        for (ContactEvent& e : combined) e.state = e.offset + 1;
                        LadderSchedule context;
                        try {
                            context.contact_events = merge_contact_events(std::move(combined));
                        } catch (const std::invalid_argument&) {
                            continue;
                        }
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
    std::vector<LadderSchedule>& schedules = out.schedules;
    GenerationTermination termination = GenerationTermination::exhausted;
    bool work_limited = false;
    std::map<std::pair<std::int64_t, std::int64_t>, std::vector<std::int64_t>> groups;
    const auto max_schedules = static_cast<std::size_t>(config.max_schedules);
    while (std::optional<MaskItem> item = masks.next()) {
        if (stops.deadline_passed && stops.deadline_passed()) {
            termination = GenerationTermination::deadline;
            work_limited = true;
            break;
        }
        if (stops.cancelled && stops.cancelled()) {
            termination = GenerationTermination::cancelled;
            break;
        }
        if (stats.mask_work >= config.max_mask_work) {
            termination = GenerationTermination::mask_work_limit;
            work_limited = true;
            break;
        }
        ++stats.mask_work;
        if (!item->schedule) {
            ++stats.vertical_traces;
            if (item->rejection) stats.rejected[std::string(codec::enum_name(*item->rejection))] += 1;
            continue;
        }
        if (schedules.size() >= max_schedules) {
            termination = GenerationTermination::schedule_limit;
            work_limited = true;
            break;
        }
        try {
            schedules.push_back(own_schedule_ceilings(std::move(*item->schedule), std::nullopt));
        } catch (const std::invalid_argument&) {
            stats.rejected[std::string(codec::enum_name(ScheduleRejection::ladder_ceiling_successor))] += 1;
            continue;
        }
        groups[{schedules.back().ticks, schedules.back().post_exit_ticks}].push_back(
            static_cast<std::int64_t>(schedules.size()) - 1);
    }
    if (termination == GenerationTermination::exhausted && skeleton_limited)
        termination = GenerationTermination::skeleton_limit;
    stats.generated = static_cast<std::int64_t>(schedules.size());
    for (auto& [key, indices] : groups) out.timing_groups.push_back({key.first, key.second, std::move(indices)});
    out.run.termination = termination;
    out.run.generation_complete = termination == GenerationTermination::exhausted;
    out.run.heuristic_drops = skeleton_limited || work_limited;
    return out;
}

}  // namespace pkc
