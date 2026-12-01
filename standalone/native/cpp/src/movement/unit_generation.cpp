#include "pkc/movement/unit_generation.hpp"

#include <algorithm>
#include <initializer_list>
#include <set>
#include <utility>

#include "../codec.hpp"
#include "../program_records.hpp"
#include "../schema.hpp"
#include "../value_ops.hpp"
#include "pkc/movement/units.hpp"

namespace pkc {
namespace {

std::int64_t field(const Object& context, std::string_view key) { return as_int(at(context, key)); }

Array range_values(std::int64_t start, std::int64_t end) {
    Array out;
    for (std::int64_t t = start; t < end; ++t) out.push_back(integer_value(t));
    return out;
}

// _unit(kind, context, start, end, **parameters)
Value unit_of(const std::string& kind, const Object& context, std::int64_t start, std::int64_t end, Object parameters = {}) {
    Object unit = fields(codec::encode(movement_unit(kind, start, end)));
    for (auto& field : parameters) unit.push_back(std::move(field));
    if (is_ladder_type(kind)) {
        put(unit, "region", get_or_null(context, "regionId"));
        put(unit, "occupiedStates", array({integer_value(std::max(field(context, "entryState"), start)),
                                           integer_value(std::min(field(context, "exitState"), end))}));
        put(unit, "sneakInputs", array({}));
    }
    return object(std::move(unit));
}

Value plain_choice(Value unit) { return object({{"unit", std::move(unit)}, {"primaryHitInputs", array({})}}); }

// The ticks a horizontal contact event forces into a ladder unit: {offset} for entry <= offset + 1 < exit.
std::set<std::int64_t> forced_ticks(const Object& context) {
    std::set<std::int64_t> forced;
    const std::int64_t entry = field(context, "entryState"), leave = field(context, "exitState");
    if (const Value* events = get(context, "contactEvents"))
        for (const Value& e : items(*events)) {
            const Object& event = fields(e);
            const std::int64_t offset = as_int(at(event, "offset"));
            if (as_text(at(event, "axis")) != "Y" && entry <= offset + 1 && offset + 1 < leave) forced.insert(offset);
        }
    return forced;
}

void normal_generate(const Object& context, const UnitOptions& options, Array& out) {
    const std::int64_t start = options.start.value_or(0);
    const Array ends = options.ends ? *options.ends : (get(context, "ends") ? items(at(context, "ends")) : Array{});
    for (const Value& end : ends)
        if (as_int(end) > start) out.push_back(plain_choice(unit_of("normal", context, start, as_int(end))));
}

void fall_generate(const Object& context, const UnitOptions& options, Array& out) {
    const std::int64_t start = options.start.value_or(0), leave = field(context, "exitState");
    const std::set<std::int64_t> forced = forced_ticks(context);
    const Array ends = options.ends ? *options.ends : range_values(start + 1, leave + 1);
    for (const Value& end_value : ends) {
        const std::int64_t end = as_int(end_value);
        if (end <= start) continue;
        if (std::any_of(forced.begin(), forced.end(), [&](std::int64_t t) { return start <= t && t < end; })) continue;
        out.push_back(plain_choice(unit_of("ladder_fall", context, start, end)));
    }
}

// LadderClimbGenerator._choice(context, primary, window, beginning, ending): null when the climb does not fit.
Value climb_choice(const Object& context, const std::vector<std::int64_t>& primary, const Value& window, bool beginning,
                   bool ending) {
    const std::int64_t entry = field(context, "entryState"), leave = field(context, "exitState");
    std::set<std::int64_t> merged = forced_ticks(context);
    merged.insert(primary.begin(), primary.end());
    const std::vector<std::int64_t> actual(merged.begin(), merged.end());
    if (actual.empty() || actual.back() - actual.front() + 1 != static_cast<std::int64_t>(actual.size())) return kNull;
    std::int64_t first = actual.front(), end = actual.back() + 1;
    if (!is_null(window)) {
        first = as_int(items(window)[0]);
        end = as_int(items(window)[1]);
    }
    first = std::min(first, actual.front());
    end = std::max(end, actual.back() + 1);
    if (first < std::max<std::int64_t>(0, entry - 1) || end > leave - 1) return kNull;
    Array stops;
    for (std::int64_t t = first; t < end; ++t)
        if (!merged.count(t)) stops.push_back(integer_value(t));
    if (stops.size() > 2) return kNull;
    for (const Value& t : stops)
        if (as_int(t) != first && as_int(t) != end - 1) return kNull;
    const std::int64_t unit_end = end == leave - 1 ? leave : end;
    if (as_text(at(context, "exitKind")) == "top" && unit_end != leave) return kNull;
    Array hits, primary_values;
    for (const std::int64_t t : actual) hits.push_back(integer_value(t));
    for (const std::int64_t t : primary) primary_values.push_back(integer_value(t));
    Value unit = unit_of("ladder_climb", context, first, unit_end,
                         {{"hitWindow", array({integer_value(first), integer_value(end)})},
                          {"stopInputs", array(stops)},
                          {"hitInputs", array(hits)}});
    return object({{"unit", std::move(unit)},
                   {"primaryHitInputs", array(primary_values)},
                   {"climbWindow", window},
                   {"beginningStop", boolean(beginning)},
                   {"endStop", boolean(ending)}});
}

// LadderClimbGenerator.generate outside open mode, lazily: each (first, end, variant) is built only when reached.
class ClimbStream {
public:
    ClimbStream(const Object& context, const UnitOptions& options) : context_(context), options_(options) {}

    std::optional<Value> next() {
        if (!started_) {
            started_ = true;
            const Value* allow = get(context_, "allowPrimaryClimb");
            if (!options_.contact_only && allow && !is_truthy(*allow)) done_ = true;
            if (options_.contact_only) {
                done_ = true;
                Value choice = climb_choice(context_, {}, kNull, false, false);
                if (!is_null(choice)) return choice;
                return std::nullopt;
            }
            leave_ = field(context_, "exitState");
            if (options_.start) {
                firsts_.push_back(*options_.start);
            } else {
                const Value* bound = get(context_, "firstHitLowerBound");
                const std::int64_t lowest = std::max(
                    {std::int64_t{0}, field(context_, "entryState") - 1, bound ? as_int(*bound) : std::int64_t{0}});
                for (std::int64_t first = lowest; first < leave_ - 1; ++first) firsts_.push_back(first);
            }
        }
        while (!done_) {
            if (variant_ < variants_.size()) {
                const Object& variant = fields(variants_[variant_++]);
                std::vector<std::int64_t> primary;
                const Array& hit = items(at(variant, "hit"));
                for (std::size_t t = 0; t < hit.size(); ++t)
                    if (is_truthy(hit[t])) primary.push_back(static_cast<std::int64_t>(t));
                if (primary.empty()) continue;
                Value choice = climb_choice(context_, primary, at(variant, "climbWindow"),
                                            is_truthy(at(variant, "beginningStop")), is_truthy(at(variant, "endStop")));
                if (!is_null(choice)) return choice;
            } else if (limit_ < limits_.size()) {
                variants_ = climb_variants(first_, as_int(limits_[limit_++]), field(context_, "ticks"));
                variant_ = 0;
            } else if (first_index_ < firsts_.size()) {
                first_ = firsts_[first_index_++];
                limits_.clear();
                if (options_.ends) {
                    limits_ = *options_.ends;
                } else if (as_text(at(context_, "exitKind")) == "top") {
                    limits_.push_back(integer_value(leave_ - 1));
                } else {
                    for (std::int64_t end = leave_ - 1; end > first_; --end) limits_.push_back(integer_value(end));
                }
                limit_ = 0;
                variants_.clear();
                variant_ = 0;
            } else {
                done_ = true;
            }
        }
        return std::nullopt;
    }

private:
    const Object& context_;
    UnitOptions options_;
    bool started_ = false, done_ = false;
    std::int64_t leave_ = 0, first_ = 0;
    std::vector<std::int64_t> firsts_;
    std::size_t first_index_ = 0, limit_ = 0, variant_ = 0;
    Array limits_, variants_;
};

void climb_generate(const Object& context, const UnitOptions& options, Array& out) {
    ClimbStream stream(context, options);
    while (std::optional<Value> choice = stream.next()) out.push_back(std::move(*choice));
}

Array units_of(const Array& choices) {
    Array out;
    for (const Value& c : choices) out.push_back(at(fields(c), "unit"));
    return out;
}

Array joined(std::initializer_list<const Array*> parts) {
    Array out;
    for (const Array* part : parts) out.insert(out.end(), part->begin(), part->end());
    return out;
}

}  // namespace

Array generate_unit_choices(const std::string& kind, const Object& context, const UnitOptions& options) {
    Array out;
    if (kind == "normal") {
        normal_generate(context, options, out);
    } else if (kind == "ladder_fall") {
        fall_generate(context, options, out);
    } else if (kind == "ladder_climb") {
        climb_generate(context, options, out);
    } else {
        fail("Unsupported movement generator: " + kind);
    }
    return out;
}

Array climb_variants(std::int64_t first, std::int64_t end, std::int64_t ticks) {
    integer(integer_value(ticks), "ticks", 1, 200);
    integer(integer_value(first), "first climb input", 0, ticks - 1);
    integer(integer_value(end), "exclusive climb end", first + 1, ticks);
    Array variants;
    for (const auto& [beginning, ending] :
         std::initializer_list<std::pair<bool, bool>>{{false, false}, {true, false}, {false, true}, {true, true}}) {
        if (beginning && ending && end - first < 3) continue;
        Array stops, hit;
        if (beginning) stops.push_back(integer_value(first));
        if (ending) stops.push_back(integer_value(end - 1));
        for (std::int64_t t = 0; t < ticks; ++t)
            hit.push_back(boolean(first <= t && t < end && !(beginning && t == first) && !(ending && t == end - 1)));
        variants.push_back(object({{"beginningStop", boolean(beginning)},
                                   {"endStop", boolean(ending)},
                                   {"stopInputs", array(stops)},
                                   {"climbWindow", array({integer_value(first), integer_value(end)})},
                                   {"hit", array(hit)}}));
    }
    return variants;
}

Array climb_variants(const Value& first, const Value& end, const Value& ticks) {
    const std::int64_t n = integer(ticks, "ticks", 1, 200);
    const std::int64_t from = integer(first, "first climb input", 0, n - 1);
    return climb_variants(from, integer(end, "exclusive climb end", from + 1, n), n);
}

struct UnitPrograms::State {
    Object context;
    bool started = false;
    int phase = 0;  // 0: falls, 1: contact-only climbs, 2: primary climbs
    std::int64_t n = 0, entry = 0, leave = 0, first = 0;
    Array before, after, falls;
    std::size_t fall = 0;
    std::optional<ClimbStream> climbs;

    Array normal(std::int64_t start, std::int64_t end) const {
        return units_of(generate_unit_choices("normal", context, {start, Array{integer_value(end)}, false}));
    }
    Array fall_units(std::int64_t start, std::int64_t end) const {
        return units_of(generate_unit_choices("ladder_fall", context, {start, Array{integer_value(end)}, false}));
    }
};

UnitPrograms::UnitPrograms(Object context) : state_(std::make_unique<State>()) { state_->context = std::move(context); }
UnitPrograms::~UnitPrograms() = default;

std::optional<Value> UnitPrograms::next() {
    State& s = *state_;
    if (!s.started) {
        s.started = true;
        s.n = field(s.context, "ticks");
        s.entry = field(s.context, "entryState");
        s.leave = field(s.context, "exitState");
        integer(integer_value(s.n), "movement generation ticks", 1, 200);
        s.first = std::max<std::int64_t>(0, s.entry - 1);
        s.before = s.normal(0, s.first);
        s.after = s.normal(s.leave, s.n);
        if (as_text(at(s.context, "exitKind")) != "top")
            s.falls = generate_unit_choices("ladder_fall", s.context, {s.first, Array{integer_value(s.leave)}, false});
        else
            s.phase = 1;
    }
    while (true) {
        if (s.phase == 0) {
            if (s.fall < s.falls.size()) {
                const Array middle{at(fields(s.falls[s.fall++]), "unit")};
                return object({{"units", array(joined({&s.before, &middle, &s.after}))},
                               {"hit", array(Array(static_cast<std::size_t>(s.n), boolean(false)))},
                               {"climbWindow", kNull},
                               {"stopInputs", array({})},
                               {"beginningStop", boolean(false)},
                               {"endStop", boolean(false)}});
            }
            s.phase = 1;
        }
        if (!s.climbs) s.climbs.emplace(s.context, UnitOptions{std::nullopt, std::nullopt, s.phase == 1});
        std::optional<Value> choice_value = s.climbs->next();
        if (!choice_value) {
            if (s.phase == 2) return std::nullopt;
            s.phase = 2;
            s.climbs.reset();
            continue;
        }
        const Object& choice = fields(*choice_value);
        const Object& unit = fields(at(choice, "unit"));
        const std::int64_t start = as_int(at(unit, "start")), end = as_int(at(unit, "end"));
        const Array leading = s.fall_units(s.first, start), trailing = s.fall_units(end, s.leave);
        if ((s.first < start && leading.empty()) || (end < s.leave && trailing.empty())) continue;
        std::set<std::int64_t> primary;
        for (const Value& t : items(at(choice, "primaryHitInputs"))) primary.insert(as_int(t));
        Array hit;
        for (std::int64_t t = 0; t < s.n; ++t) hit.push_back(boolean(primary.count(t) > 0));
        const Value& window = at(choice, "climbWindow");
        Array stops;
        if (is_truthy(window))
            for (std::int64_t t = as_int(items(window)[0]); t < as_int(items(window)[1]); ++t)
                if (!primary.count(t)) stops.push_back(integer_value(t));
        const Array middle{at(choice, "unit")};
        return object({{"units", array(joined({&s.before, &leading, &middle, &trailing, &s.after}))},
                       {"hit", array(hit)},
                       {"climbWindow", window},
                       {"stopInputs", array(stops)},
                       {"beginningStop", at(choice, "beginningStop")},
                       {"endStop", at(choice, "endStop")}});
    }
}

Array generate_unit_programs(const Object& context) {
    UnitPrograms programs(context);
    Array out;
    while (std::optional<Value> program = programs.next()) out.push_back(std::move(*program));
    return out;
}

Array materialize_generated_units(const Array& units, std::int64_t ticks, const Array& sneak) {
    Array selected;
    for (const Value& template_value : units) {
        Object unit = fields(template_value);
        const std::int64_t start = as_int(at(unit, "start"));
        if (start >= ticks) continue;
        const std::int64_t end = std::min(as_int(at(unit, "end")), ticks);
        put(unit, "end", integer_value(end));
        Array inputs;
        for (std::int64_t t = start; t < end; ++t)
            if (is_truthy(sneak.at(static_cast<std::size_t>(t)))) inputs.push_back(integer_value(t));
        put(unit, "sneakInputs", array(inputs));
        selected.push_back(object(std::move(unit)));
    }
    return selected;
}

std::vector<std::int64_t> sneak_domain(const Array& units, const Object& context, const std::vector<std::int64_t>& primary) {
    std::set<std::int64_t> selected;
    const std::set<std::int64_t> hits(primary.begin(), primary.end());
    for (const Value& unit_value : units) {
        const Object& unit = fields(unit_value);
        const std::string& type = as_text(at(unit, "type"));
        const std::int64_t start = as_int(at(unit, "start")), end = as_int(at(unit, "end"));
        if (type == "normal" || type == "ladder_fall") {
            for (std::int64_t t = start; t < end; ++t) selected.insert(t);
        } else if (type == "ladder_climb") {
            const std::int64_t entry = field(context, "entryState");
            for (std::int64_t t = start; t < end; ++t)
                if (!hits.count(t) || t == entry) selected.insert(t);
        } else if (type != "ceiling" && type != "stepping") {
            fail("Unknown movement type '" + type + "'");
        }
    }
    return {selected.begin(), selected.end()};
}

}  // namespace pkc
