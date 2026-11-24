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

#include "../../schema.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/ladder/ceiling.hpp"
#include "pkc/movement/unit_generation.hpp"
#include "pkc/movement/units.hpp"
#include "pkc/movement/vertical_profiles.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

bool is_text(const Value& value, const char* expected) {
    return std::holds_alternative<std::string>(value.data) && as_text(value) == expected;
}

std::int64_t setdefault_integer(Object& config, const char* key, std::int64_t fallback, std::int64_t lo, std::int64_t hi) {
    return integer(setdefault(config, key, integer_value(fallback)), key, lo, hi);
}

bool setdefault_boolean(Object& config, const char* key, bool fallback, const char* message) {
    const Value& value = setdefault(config, key, boolean(fallback));
    if (!std::holds_alternative<bool>(value.data)) fail(message);
    return std::get<bool>(value.data);
}

bool unique(const Array& values) {
    for (std::size_t i = 0; i < values.size(); ++i)
        for (std::size_t j = i + 1; j < values.size(); ++j)
            if (py_equal(values[i], values[j])) return false;
    return true;
}

// validate_contact_events({'contactEvents': events, 'airtimes': [n], 'sharedMovement': True}): the events as the check
// leaves them (it edits them in place).
Array checked_events(const Value& events, std::int64_t n) {
    Object route{{"contactEvents", events}, {"airtimes", array({integer_value(n)})}, {"sharedMovement", boolean(true)}};
    validate_contact_events(route);
    return items(at(route, "contactEvents"));
}

std::vector<bool> flags(const Array& values) {
    std::vector<bool> out;
    for (const Value& v : values) out.push_back(py_truthy(v));
    return out;
}

Array flag_values(const std::vector<bool>& values) {
    Array out;
    for (const bool v : values) out.push_back(boolean(v));
    return out;
}

// sneak_patterns(ticks, eligible, first_clamped): seeds first, then every subset by size, as a lazy stream.
class SneakPatterns {
public:
    SneakPatterns(std::int64_t ticks, std::vector<std::int64_t> eligible, std::optional<std::int64_t> first_clamped)
        : ticks_(ticks), eligible_(std::move(eligible)), first_clamped_(first_clamped) {}

    std::optional<std::vector<bool>> next() {
        if (!started_) start();
        while (seed_ < seeds_.size()) {
            const std::vector<bool>& bits = seeds_[seed_++];
            if (seen_.insert(bits).second) return mask(bits);
        }
        while (count_ <= size_) {
            if (!chosen_) {
                chosen_.emplace();
                for (std::size_t i = 0; i < count_; ++i) chosen_->push_back(i);
            } else if (!advance()) {
                ++count_;
                chosen_.reset();
                continue;
            }
            std::vector<bool> bits(size_, false);
            for (const std::size_t i : *chosen_) bits[i] = true;
            if (!seen_.count(bits)) return mask(bits);
        }
        return std::nullopt;
    }

private:
    void start() {
        started_ = true;
        integer(integer_value(ticks_), "ticks", 1, 200);
        for (const std::int64_t tick : eligible_) integer(integer_value(tick), "Sneak input", 0, ticks_ - 1);
        if (std::set<std::int64_t>(eligible_.begin(), eligible_.end()).size() != eligible_.size())
            fail("Duplicate Sneak input");
        if (first_clamped_) integer(integer_value(*first_clamped_), "first clamped input", 0, ticks_ - 1);
        ordered_ = eligible_;
        std::sort(ordered_.rbegin(), ordered_.rend());
        const bool clamped = first_clamped_ && std::count(ordered_.begin(), ordered_.end(), *first_clamped_);
        if (clamped) {
            ordered_.erase(std::find(ordered_.begin(), ordered_.end(), *first_clamped_));
            ordered_.insert(ordered_.begin(), *first_clamped_);
        }
        size_ = ordered_.size();
        std::vector<std::int64_t> ascending = eligible_;
        std::sort(ascending.begin(), ascending.end());
        const std::set<std::int64_t> upper(ascending.begin() + static_cast<std::ptrdiff_t>(size_ / 2), ascending.end());
        const auto where = [&](auto selected) {
            std::vector<bool> bits(size_);
            for (std::size_t i = 0; i < size_; ++i) bits[i] = selected(ordered_[i]);
            return bits;
        };
        seeds_.push_back(std::vector<bool>(size_, false));
        if (clamped) {
            std::vector<bool> first(size_, false);
            first[0] = true;
            seeds_.push_back(first);
        }
        seeds_.push_back(std::vector<bool>(size_, true));
        seeds_.push_back(where([](std::int64_t t) { return t % 2 == 0; }));
        seeds_.push_back(where([](std::int64_t t) { return t % 2 != 0; }));
        seeds_.push_back(where([&](std::int64_t t) { return upper.count(t) > 0; }));
    }

    bool advance() {  // itertools.combinations' next index tuple
        std::vector<std::size_t>& c = *chosen_;
        std::size_t i = count_;
        while (i > 0 && c[i - 1] == i - 1 + size_ - count_) --i;
        if (i == 0) return false;
        ++c[i - 1];
        for (std::size_t j = i; j < count_; ++j) c[j] = c[j - 1] + 1;
        return true;
    }

    std::vector<bool> mask(const std::vector<bool>& bits) const {
        std::vector<bool> out(static_cast<std::size_t>(ticks_), false);
        for (std::size_t i = 0; i < size_; ++i)
            if (bits[i]) out[static_cast<std::size_t>(ordered_[i])] = true;
        return out;
    }

    std::int64_t ticks_;
    std::vector<std::int64_t> eligible_;
    std::optional<std::int64_t> first_clamped_;
    bool started_ = false;
    std::vector<std::int64_t> ordered_;
    std::size_t size_ = 0;
    std::vector<std::vector<bool>> seeds_;
    std::size_t seed_ = 0;
    std::set<std::vector<bool>> seen_;
    std::size_t count_ = 0;
    std::optional<std::vector<std::size_t>> chosen_;
};

struct Stats {
    std::int64_t skeleton_origins = 0, duplicate_skeletons = 0, skeletons = 0, mask_work = 0, vertical_traces = 0,
                 generated = 0, entry_delay_clipped = 0;
    Object rejected;  // insertion-ordered counts
    void reject(const std::string& reason) {
        const Value* count = get(rejected, reason);
        put(rejected, reason, integer_value(count ? as_int(*count) + 1 : 1));
    }
};

// _context_skeletons(context, stats): dict(context, **variant) for each variant with a new hit mask.
class ContextSkeletons {
public:
    ContextSkeletons(Object context, Stats& stats) : context_(std::move(context)), stats_(stats) {}

    std::optional<Value> next() {
        if (!variants_) variants_.emplace(context_);
        while (std::optional<Value> variant_value = variants_->next()) {
            const Object& variant = fields(*variant_value);
            ++stats_.skeleton_origins;
            const Value& hit = at(variant, "hit");
            if (std::any_of(seen_.begin(), seen_.end(), [&](const Value& h) { return py_equal(h, hit); })) {
                ++stats_.duplicate_skeletons;
                continue;
            }
            seen_.push_back(hit);
            Object skeleton = context_;
            for (const auto& [key, value] : variant) put(skeleton, key, value);
            return object(std::move(skeleton));
        }
        return std::nullopt;
    }

private:
    Object context_;
    Stats& stats_;
    std::optional<UnitPrograms> variants_;
    std::vector<Value> seen_;
};

struct MaskItem {
    bool schedule;  // 'schedule' (value is the candidate), else 'trace' (value is the rejection reason or null)
    Value value;
};

// _mask_work(skeleton, config): the vertical traces of each sneak prefix, then the sneak tails of the accepted ones.
class MaskWork {
public:
    MaskWork(Value skeleton, const Object& config) : skeleton_value_(std::move(skeleton)), config_(config) {}

    std::optional<MaskItem> next() {
        if (!started_) start();
        // A trace was the last item: the Python generator resumes in the tail half of that loop pass.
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
            return MaskItem{true, candidate(tail.trace, *suffix)};
        }
    }

private:
    struct Tail {
        Value trace;
        std::shared_ptr<SneakPatterns> masks;
    };

    void start() {
        started_ = true;
        const Object& skeleton = fields(skeleton_value_);
        n_ = as_int(at(skeleton, "ticks"));
        entry_ = as_int(at(skeleton, "entryState"));
        exit_ = as_int(at(skeleton, "exitState"));
        for (std::int64_t t = 0; t <= n_; ++t) ladder_.push_back(entry_ <= t && t < exit_);
        const Array extra = get(skeleton, "contactEvents") ? items(at(skeleton, "contactEvents")) : Array{};
        const Array& hit = items(at(skeleton, "hit"));
        std::vector<std::int64_t> primary;
        for (std::size_t t = 0; t < hit.size(); ++t) {
            bool actual = py_truthy(hit[t]);
            if (actual) primary.push_back(static_cast<std::int64_t>(t));
            for (const Value& e : extra) {
                const Object& event = fields(e);
                actual = actual || (as_text(at(event, "axis")) != "Y" && as_int(at(event, "offset")) == static_cast<std::int64_t>(t));
            }
            actual_hits_.push_back(boolean(actual));
        }
        std::int64_t last_offset = 0;
        for (const Value& e : extra) {
            const Object& event = fields(e);
            last_offset = std::max(last_offset, as_int(at(event, "offset")) + 1);
            if (as_text(at(event, "axis")) != "Y") continue;
            Object row{{"state", integer_value(as_int(at(event, "offset")) + 1)},
                       {"plane", at(event, "plane")},
                       {"direction", at(event, "direction")}};
            if (is_text(at(event, "role"), "step")) put(row, "step", boolean(true));
            vertical_.push_back(object(std::move(row)));
        }
        min_landing_ = std::max(exit_, last_offset);
        std::vector<std::int64_t> eligible;
        for (const std::int64_t t : sneak_domain(items(at(skeleton, "units")), skeleton, primary))
            if (t < exit_) eligible.push_back(t);
        prefixes_ = std::make_unique<SneakPatterns>(n_, eligible, entry_);
        const Object& region = fields(at(config_, "region"));
        min_y_ = as_int(at(region, "minY"));
        max_y_ = as_int(at(region, "maxY"));
        finish_ = py_truthy(at(config_, "finishAtExit"));
    }

    MaskItem trace_item(const std::vector<bool>& sneak) {
        Array jump{py_truthy(at(config_, "jumpAtStart")) ? real(f32(.42)) : kNull};
        for (std::int64_t t = 1; t < n_; ++t) jump.push_back(kNull);
        const Value trace_value = trace_ladder_schedule(
            at(config_, "initial"), array(flag_values(ladder_)), array(flag_values(sneak)), array(actual_hits_),
            array(jump), finish_ ? kNull : at(config_, "targetTop"), integer_value(min_landing_), array(vertical_),
            array({integer_value(min_y_), integer_value(max_y_)}), true, real(.005));
        const Object& trace = fields(trace_value);
        const std::string& status = as_text(at(trace, "status"));
        const std::int64_t ticks = as_int(at(trace, "ticks"));
        const Array& position = items(at(trace, "position"));
        std::optional<std::string> reason;
        const Array& failures = items(at(trace, "failures"));
        if (std::any_of(failures.begin(), failures.end(), [](const Value& f) {
                return is_text(at(fields(f), "reason"), "occupied_y_outside_region");
            })) {
            reason = "inside_y";
        } else if (status == "invalid") {
            reason = "vertical_model";
        } else if (ticks < exit_) {
            reason = "early_landing";
        } else if (finish_ && status != "simulated") {
            reason = "airborne_terminal_required";
        } else if ([&] {
                       for (std::size_t t = 0; t < position.size(); ++t) {
                           const double y = num(position[t]).value;
                           if (ladder_.at(t) && !(min_y_ <= y && y < max_y_)) return true;
                       }
                       return false;
                   }()) {
            reason = "inside_y";
        } else if (!exit_matches(as_text(at(fields(skeleton_value_), "exitKind")),
                                 num(position.at(static_cast<std::size_t>(exit_))).value, fields(at(config_, "region")))) {
            reason = as_text(at(fields(skeleton_value_), "exitKind")) + "_exit_y";
        } else if (!finish_ && status != "landed") {
            reason = "landing_horizon";
        }
        if (!reason) {
            std::vector<std::int64_t> tail;
            for (std::int64_t t = exit_; t < ticks; ++t) tail.push_back(t);
            tails_.push_back({trace_value, std::make_shared<SneakPatterns>(ticks, tail, std::nullopt)});
        }
        return {false, reason ? text(*reason) : kNull};
    }

    Value candidate(const Value& trace_value, const std::vector<bool>& suffix) const {
        const Object& skeleton = fields(skeleton_value_);
        Object trace = fields(trace_value);
        const std::int64_t ticks = as_int(at(trace, "ticks"));
        Object out;
        for (const auto& [key, value] : skeleton)
            if (key != "units") out.emplace_back(key, value);
        const Array& hit = items(at(skeleton, "hit"));
        put(out, "ticks", integer_value(ticks));
        put(out, "hit", array(Array(hit.begin(), hit.begin() + std::min<std::ptrdiff_t>(ticks, static_cast<std::ptrdiff_t>(hit.size())))));
        const Array& traced = items(at(trace, "sneak"));
        Array sneak;
        for (std::size_t t = 0; t < std::min(traced.size(), suffix.size()); ++t)
            sneak.push_back(boolean(py_truthy(traced[t]) || suffix[t]));
        put(out, "sneak", array(sneak));
        put(out, "ladderTicks", at(trace, "ladderTicks"));
        put(trace, "sneak", array(sneak));
        Object vertical = fields(at(trace, "vertical"));
        put(vertical, "sneak", array(sneak));
        put(trace, "vertical", object(std::move(vertical)));
        put(out, "trace", object(std::move(trace)));
        put(out, "postExitTicks", integer_value(ticks - exit_));
        put(out, "firstClampedInput", integer_value(entry_));
        put(out, "exitInput", integer_value(exit_ - 1));
        put(out, "lastClimbEligibleInput", exit_ >= 2 ? integer_value(exit_ - 2) : kNull);
        put(out, "movementUnits", array(materialize_generated_units(items(at(skeleton, "units")), ticks, sneak)));
        put(out, "terminal", text(finish_ ? "airborne" : "landed"));
        return object(std::move(out));
    }

    Value skeleton_value_;
    const Object& config_;
    bool started_ = false, exhausted_ = false, finish_ = false, tail_due_ = false;
    std::int64_t n_ = 0, entry_ = 0, exit_ = 0, min_landing_ = 0, min_y_ = 0, max_y_ = 0;
    std::vector<bool> ladder_;
    Array actual_hits_, vertical_;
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

Value prepare_ladder_request(const Value& request) {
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
    setdefault_integer(config, "maxInputs", 40, 1, 200);
    setdefault_integer(config, "entryDelay", 5, 0, 5);
    setdefault_integer(config, "maxSkeletons", 2048, 1, 200000);
    setdefault_integer(config, "maxMaskWork", 200000, 1, 2000000);
    setdefault_integer(config, "maxSchedules", 10000, 1, 200000);
    const std::int64_t n = as_int(at(config, "maxInputs"));
    if (!setdefault_boolean(config, "finishAtExit", false, "finishAtExit must be boolean"))
        number(get_or_null(config, "targetTop"), "target top");
    const Value region_value = get_or_null(config, "region");
    if (!is_object(region_value) || fields(region_value).size() != 2 || !get(fields(region_value), "minY") ||
        !get(fields(region_value), "maxY"))
        fail("Supply one contiguous vertical ladder region");
    const Object& region = fields(region_value);
    integer(at(region, "minY"), "region minY", -30000000, 30000000);
    integer(at(region, "maxY"), "region maxY", as_int(at(region, "minY")) + 1, 30000001);
    const Value initial = get_or_null(config, "initial");  // a copy: the setdefaults below grow `config`
    if (!is_object(initial)) fail("Supply an initial scalar Y state");
    trace_ladder_schedule(initial, array({boolean(false), boolean(false)}), array({boolean(false)}),
                          array({boolean(false)}), kNull, kNull, integer_value(0), kNull, kNull, true, real(.005));
    setdefault_boolean(config, "allowPrimaryClimb", true, "allowPrimaryClimb must be boolean");
    if (setdefault_boolean(config, "jumpAtStart", false, "jumpAtStart must be boolean") &&
        !py_truthy(get_or_null(fields(initial), "onGround")))
        fail("A launch jump requires initial ground");
    const Value entries_value = get_or_null(config, "entries");
    if (!is_list(entries_value) || items(entries_value).empty() || items(entries_value).size() > 64)
        fail("Supply 1 through 64 validated entry windows");
    static const std::set<std::string> entry_keys = {"family", "channel", "firstValidatedState", "firstCandidateState",
                                                     "unresolvedStates", "firstHitLowerBounds", "contactEvents"};
    Array entries;
    std::set<std::pair<std::string, std::string>> seen;
    for (const Value& entry_value : items(entries_value)) {
        if (!is_object(entry_value) ||
            std::any_of(fields(entry_value).begin(), fields(entry_value).end(),
                        [](const auto& kv) { return !entry_keys.count(kv.first); }))
            fail("Invalid entry window");
        Object entry = fields(entry_value);
        const Value family = get_or_null(entry, "family");  // copies: the setdefaults grow `entry`
        if (!is_text(family, "front") && !is_text(family, "side")) fail("Entry family must be front or side");
        const Value channel = setdefault(entry, "channel", family);
        if (!std::holds_alternative<std::string>(channel.data) || as_text(channel).empty() ||
            seen.count({as_text(family), as_text(channel)}))
            fail("Entry channels must be unique and nonempty");
        seen.insert({as_text(family), as_text(channel)});
        if (static_cast<bool>(get(entry, "firstValidatedState")) == static_cast<bool>(get(entry, "firstCandidateState")))
            fail("Supply one validated or unprobed candidate entry state");
        const Value* first = get(entry, "firstValidatedState");
        const std::int64_t state = integer(first ? *first : at(entry, "firstCandidateState"), "first entry state", 0, n - 1);
        const Value unresolved = setdefault(entry, "unresolvedStates", array({}));
        if (!is_list(unresolved) || !unique(items(unresolved))) fail("Invalid unresolved entry states");
        for (const Value& earlier : items(unresolved)) integer(earlier, "unresolved earlier entry", 0, state - 1);
        const Value* bounds = get(entry, "firstHitLowerBounds");
        if (bounds && !is_object(*bounds)) fail("First hit lower bounds require an entry-state mapping");
        if (bounds)
            for (const auto& [key, value] : fields(*bounds)) {
                if (key.empty() || !std::all_of(key.begin(), key.end(), [](char c) { return std::isdigit(static_cast<unsigned char>(c)); }))
                    fail("First hit lower bound keys require decimal entry states");
                const std::int64_t bounded = key.size() > 18 ? INT64_MAX : std::stoll(key);
                integer(integer_value(bounded), "bounded entry state", state, n - 1);
                integer(value, "first hit lower bound", 0, n);
            }
        entries.push_back(object(std::move(entry)));
    }
    const Value variants_value = setdefault(config, "contactVariants", array({array({})}));
    if (!is_list(variants_value) || items(variants_value).empty() || items(variants_value).size() > 256)
        fail("Supply 1 through 256 contact variants");
    Array variants;
    for (const Value& selected : items(variants_value)) variants.push_back(array(checked_events(selected, n)));
    for (Value& entry_value : entries) {
        Object entry = fields(entry_value);
        if (const Value* events = get(entry, "contactEvents")) {
            put(entry, "contactEvents", array(checked_events(*events, n)));
            entry_value = object(std::move(entry));
        } else {
            checked_events(array({}), n);
        }
    }
    put(config, "entries", array(entries));
    put(config, "contactVariants", array(variants));
    const Value kinds = setdefault(config, "exitKinds", array({text("side"), text("top"), text("bottom")}));
    if (!is_list(kinds) || items(kinds).empty() || !unique(items(kinds)) ||
        std::any_of(items(kinds).begin(), items(kinds).end(), [](const Value& k) {
            return !is_text(k, "side") && !is_text(k, "top") && !is_text(k, "bottom");
        }))
        fail("Exit kinds must be unique side/top/bottom choices");
    Array all_states;
    for (std::int64_t s = 1; s <= n; ++s) all_states.push_back(integer_value(s));
    const Value& states = setdefault(config, "exitStates", array(all_states));
    if (!is_list(states) || items(states).empty() || !unique(items(states))) fail("Supply unique exit states");
    for (const Value& state : items(states)) integer(state, "exit state", 1, n);
    return object(std::move(config));
}

Value generate_ladder_schedules(const Value& request, const ScheduleStops& stops) {
    const Value config_value = prepare_ladder_request(request);
    const Object& config = fields(config_value);
    const std::int64_t max_inputs = as_int(at(config, "maxInputs")), delay = as_int(at(config, "entryDelay"));
    const bool finish = py_truthy(at(config, "finishAtExit"));
    Stats stats;
    std::vector<Object> contexts;
    Array windows;
    std::vector<std::int64_t> exit_states;
    for (const Value& s : items(at(config, "exitStates"))) exit_states.push_back(as_int(s));
    std::sort(exit_states.begin(), exit_states.end());
    for (const Value& entry_value : items(at(config, "entries"))) {
        const Object& entry = fields(entry_value);
        const Value* validated = get(entry, "firstValidatedState");
        const std::int64_t first = as_int(validated ? *validated : at(entry, "firstCandidateState"));
        Array states;
        for (std::int64_t d = 0; d <= delay; ++d)
            if (first + d < max_inputs) states.push_back(integer_value(first + d));
        stats.entry_delay_clipped += delay + 1 - static_cast<std::int64_t>(states.size());
        windows.push_back(object(with(entry, "entryStates", array(states))));
        const Array own = get(entry, "contactEvents") ? items(at(entry, "contactEvents")) : Array{};
        const Value* bounds = get(entry, "firstHitLowerBounds");
        for (const Value& state_value : states) {
            const std::int64_t state = as_int(state_value);
            for (const std::int64_t exit_state : exit_states) {
                if (exit_state <= state) continue;
                for (const Value& kind : items(at(config, "exitKinds"))) {
                    for (const Value& variant : items(at(config, "contactVariants"))) {
                        Array combined = own;
                        for (const Value& e : items(variant)) combined.push_back(e);
                        if (finish && std::any_of(combined.begin(), combined.end(), [&](const Value& e) {
                                return as_int(at(fields(e), "offset")) >= exit_state;
                            }))
                            continue;
                        Array stated;
                        for (const Value& e : combined)
                            stated.push_back(object(with(fields(e), "state", integer_value(as_int(at(fields(e), "offset")) + 1))));
                        Array merged;
                        try {
                            merged = merge_contacts(stated, false);
                        } catch (const std::invalid_argument&) {
                            continue;
                        }
                        const Value* bound = bounds ? get(fields(*bounds), std::to_string(state)) : nullptr;
                        contexts.push_back({{"entryFamily", at(entry, "family")},
                                            {"entryChannel", at(entry, "channel")},
                                            {"entryState", integer_value(state)},
                                            {"entryDelay", integer_value(state - first)},
                                            {"allowPrimaryClimb", at(config, "allowPrimaryClimb")},
                                            {"firstHitLowerBound", bound ? *bound : integer_value(0)},
                                            {"exitState", integer_value(exit_state)},
                                            {"exitKind", kind},
                                            {"ticks", integer_value(finish ? exit_state : max_inputs)},
                                            {"contactEvents", array(merged)}});
                    }
                }
            }
        }
    }
    std::vector<std::shared_ptr<ContextSkeletons>> sources;
    for (Object& context : contexts) sources.push_back(std::make_shared<ContextSkeletons>(std::move(context), stats));
    RoundRobin<ContextSkeletons, Value> stream(std::move(sources));
    std::vector<Value> skeletons;
    bool skeleton_limited = false;
    const std::size_t max_skeletons = static_cast<std::size_t>(as_int(at(config, "maxSkeletons")));
    while (std::optional<Value> skeleton = stream.next()) {
        if (skeletons.size() >= max_skeletons) {
            skeleton_limited = true;
            break;
        }
        skeletons.push_back(std::move(*skeleton));
    }
    stats.skeletons = static_cast<std::int64_t>(skeletons.size());
    std::vector<std::shared_ptr<MaskWork>> work;
    for (const Value& skeleton : skeletons) work.push_back(std::make_shared<MaskWork>(skeleton, config));
    RoundRobin<MaskWork, MaskItem> masks(std::move(work));
    Array schedules;
    std::string termination = "exhausted";
    bool work_limited = false;
    std::map<std::pair<std::int64_t, std::int64_t>, Array> groups;
    const std::int64_t max_mask_work = as_int(at(config, "maxMaskWork"));
    const std::size_t max_schedules = static_cast<std::size_t>(as_int(at(config, "maxSchedules")));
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
        if (stats.mask_work >= max_mask_work) {
            termination = "mask_work_limit";
            work_limited = true;
            break;
        }
        ++stats.mask_work;
        if (!item->schedule) {
            ++stats.vertical_traces;
            if (!is_null(item->value)) stats.reject(as_text(item->value));
            continue;
        }
        if (schedules.size() >= max_schedules) {
            termination = "schedule_limit";
            work_limited = true;
            break;
        }
        Value schedule;
        try {
            schedule = own_schedule_ceilings(item->value, kNull);
        } catch (const std::invalid_argument&) {
            stats.reject("ladder_ceiling_successor");
            continue;
        }
        const Object& s = fields(schedule);
        groups[{as_int(at(s, "ticks")), as_int(at(s, "postExitTicks"))}].push_back(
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
                                      {"rejected", object(stats.rejected)},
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
