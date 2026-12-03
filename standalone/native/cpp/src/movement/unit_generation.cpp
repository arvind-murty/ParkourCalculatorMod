#include "pkc/movement/unit_generation.hpp"

#include <algorithm>
#include <initializer_list>
#include <set>
#include <utility>

#include "../schema.hpp"
#include "../program_records.hpp"
#include "pkc/movement/units.hpp"

namespace pkc {
namespace {

std::vector<std::int64_t> range_values(std::int64_t start, std::int64_t end) {
    std::vector<std::int64_t> out;
    for (std::int64_t t = start; t < end; ++t) out.push_back(t);
    return out;
}

// _unit(kind, context, start, end): a ladder unit adds its region, occupied states and (no) sneak inputs.
MovementUnit unit_of(MovementType kind, const UnitContext& context, std::int64_t start, std::int64_t end) {
    MovementUnit unit = movement_unit(kind, start, end);
    if (is_ladder_type(kind)) {
        unit.region = context.region_id;
        unit.occupied_states =
            std::vector<std::int64_t>{std::max(context.entry_state, start), std::min(context.exit_state, end)};
        unit.sneak_inputs = std::vector<std::int64_t>{};
    }
    return unit;
}

UnitChoice plain_choice(MovementUnit unit) { return {std::move(unit), {}}; }

// The ticks a horizontal contact event forces into a ladder unit: {offset} for entry <= offset + 1 < exit.
std::set<std::int64_t> forced_ticks(const UnitContext& context) {
    std::set<std::int64_t> forced;
    for (const ContactEvent& e : context.contact_events)
        if (e.axis != Axis::y && context.entry_state <= e.offset + 1 && e.offset + 1 < context.exit_state)
            forced.insert(e.offset);
    return forced;
}

void normal_generate(const UnitContext& context, const UnitOptions& options, std::vector<UnitChoice>& out) {
    const std::int64_t start = options.start.value_or(0);
    const std::vector<std::int64_t> ends =
        options.ends ? *options.ends : context.ends.value_or(std::vector<std::int64_t>{});
    for (std::int64_t end : ends)
        if (end > start) out.push_back(plain_choice(unit_of(MovementType::normal, context, start, end)));
}

void fall_generate(const UnitContext& context, const UnitOptions& options, std::vector<UnitChoice>& out) {
    const std::int64_t start = options.start.value_or(0), leave = context.exit_state;
    const std::set<std::int64_t> forced = forced_ticks(context);
    const std::vector<std::int64_t> ends = options.ends ? *options.ends : range_values(start + 1, leave + 1);
    for (std::int64_t end : ends) {
        if (end <= start) continue;
        if (std::any_of(forced.begin(), forced.end(), [&](std::int64_t t) { return start <= t && t < end; })) continue;
        out.push_back(plain_choice(unit_of(MovementType::ladder_fall, context, start, end)));
    }
}

// LadderClimbGenerator._choice(context, primary, window, beginning, ending): none when the climb does not fit.
std::optional<UnitChoice> climb_choice(const UnitContext& context, const std::vector<std::int64_t>& primary,
                                       const Nullable<ClimbWindow>& window, bool beginning, bool ending) {
    const std::int64_t entry = context.entry_state, leave = context.exit_state;
    std::set<std::int64_t> merged = forced_ticks(context);
    merged.insert(primary.begin(), primary.end());
    const std::vector<std::int64_t> actual(merged.begin(), merged.end());
    if (actual.empty() || actual.back() - actual.front() + 1 != static_cast<std::int64_t>(actual.size()))
        return std::nullopt;
    std::int64_t first = actual.front(), end = actual.back() + 1;
    if (window.value) std::tie(first, end) = std::pair{(*window.value)[0], (*window.value)[1]};
    first = std::min(first, actual.front());
    end = std::max(end, actual.back() + 1);
    if (first < std::max<std::int64_t>(0, entry - 1) || end > leave - 1) return std::nullopt;
    std::vector<std::int64_t> stops;
    for (std::int64_t t = first; t < end; ++t)
        if (!merged.count(t)) stops.push_back(t);
    if (stops.size() > 2) return std::nullopt;
    for (std::int64_t t : stops)
        if (t != first && t != end - 1) return std::nullopt;
    const std::int64_t unit_end = end == leave - 1 ? leave : end;
    if (context.exit_kind == LadderExitKind::top && unit_end != leave) return std::nullopt;
    MovementUnit unit = unit_of(MovementType::ladder_climb, context, first, unit_end);
    unit.hit_window = std::vector<std::int64_t>{first, end};
    unit.stop_inputs = std::move(stops);
    unit.hit_inputs = actual;
    return UnitChoice{std::move(unit), primary, window, beginning, ending};
}

// LadderClimbGenerator.generate outside open mode, lazily: each (first, end, variant) is built only when reached.
class ClimbStream {
public:
    ClimbStream(const UnitContext& context, const UnitOptions& options) : context_(context), options_(options) {}

    std::optional<UnitChoice> next() {
        if (!started_) {
            started_ = true;
            if (!options_.contact_only && context_.allow_primary_climb && !*context_.allow_primary_climb) done_ = true;
            if (options_.contact_only) {
                done_ = true;
                return climb_choice(context_, {}, {}, false, false);
            }
            leave_ = context_.exit_state;
            if (options_.start) {
                firsts_.push_back(*options_.start);
            } else {
                const std::int64_t lowest =
                    std::max({std::int64_t{0}, context_.entry_state - 1, context_.first_hit_lower_bound.value_or(0)});
                for (std::int64_t first = lowest; first < leave_ - 1; ++first) firsts_.push_back(first);
            }
        }
        while (!done_) {
            if (variant_ < variants_.size()) {
                const ClimbVariant& variant = variants_[variant_++];
                std::vector<std::int64_t> primary;
                for (std::size_t t = 0; t < variant.hit.size(); ++t)
                    if (variant.hit[t]) primary.push_back(static_cast<std::int64_t>(t));
                if (primary.empty()) continue;
                if (std::optional<UnitChoice> choice = climb_choice(context_, primary, {variant.climb_window},
                                                                    variant.beginning_stop, variant.end_stop))
                    return choice;
            } else if (limit_ < limits_.size()) {
                variants_ = climb_variants(first_, limits_[limit_++], context_.ticks);
                variant_ = 0;
            } else if (first_index_ < firsts_.size()) {
                first_ = firsts_[first_index_++];
                limits_.clear();
                if (options_.ends) {
                    limits_ = *options_.ends;
                } else if (context_.exit_kind == LadderExitKind::top) {
                    limits_.push_back(leave_ - 1);
                } else {
                    for (std::int64_t end = leave_ - 1; end > first_; --end) limits_.push_back(end);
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
    const UnitContext& context_;
    UnitOptions options_;
    bool started_ = false, done_ = false;
    std::int64_t leave_ = 0, first_ = 0;
    std::vector<std::int64_t> firsts_, limits_;
    std::size_t first_index_ = 0, limit_ = 0, variant_ = 0;
    std::vector<ClimbVariant> variants_;
};

std::vector<MovementUnit> units_of(const std::vector<UnitChoice>& choices) {
    std::vector<MovementUnit> out;
    for (const UnitChoice& c : choices) out.push_back(c.unit);
    return out;
}

std::vector<MovementUnit> joined(std::initializer_list<const std::vector<MovementUnit>*> parts) {
    std::vector<MovementUnit> out;
    for (const auto* part : parts) out.insert(out.end(), part->begin(), part->end());
    return out;
}

}  // namespace

std::vector<UnitChoice> generate_unit_choices(MovementType kind, const UnitContext& context,
                                              const UnitOptions& options) {
    std::vector<UnitChoice> out;
    if (kind == MovementType::normal) {
        normal_generate(context, options, out);
    } else if (kind == MovementType::ladder_fall) {
        fall_generate(context, options, out);
    } else if (kind == MovementType::ladder_climb) {
        ClimbStream stream(context, options);
        while (std::optional<UnitChoice> choice = stream.next()) out.push_back(std::move(*choice));
    } else {
        fail("Unsupported movement generator: " + std::string(codec::enum_name(kind)));
    }
    return out;
}

std::vector<ClimbVariant> climb_variants(std::int64_t first, std::int64_t end, std::int64_t ticks) {
    integer(integer_value(ticks), "ticks", 1, 200);
    integer(integer_value(first), "first climb input", 0, ticks - 1);
    integer(integer_value(end), "exclusive climb end", first + 1, ticks);
    std::vector<ClimbVariant> variants;
    for (const auto& [beginning, ending] :
         std::initializer_list<std::pair<bool, bool>>{{false, false}, {true, false}, {false, true}, {true, true}}) {
        if (beginning && ending && end - first < 3) continue;
        ClimbVariant variant{beginning, ending, {}, {first, end}, {}};
        if (beginning) variant.stop_inputs.push_back(first);
        if (ending) variant.stop_inputs.push_back(end - 1);
        for (std::int64_t t = 0; t < ticks; ++t)
            variant.hit.push_back(first <= t && t < end && !(beginning && t == first) && !(ending && t == end - 1));
        variants.push_back(std::move(variant));
    }
    return variants;
}

struct UnitPrograms::State {
    UnitContext context;
    bool started = false;
    int phase = 0;  // 0: falls, 1: contact-only climbs, 2: primary climbs
    std::int64_t n = 0, entry = 0, leave = 0, first = 0;
    std::vector<MovementUnit> before, after;
    std::vector<UnitChoice> falls;
    std::size_t fall = 0;
    std::optional<ClimbStream> climbs;

    std::vector<MovementUnit> normal(std::int64_t start, std::int64_t end) const {
        return units_of(generate_unit_choices(MovementType::normal, context,
                                              {start, std::vector<std::int64_t>{end}, false}));
    }
    std::vector<MovementUnit> fall_units(std::int64_t start, std::int64_t end) const {
        return units_of(generate_unit_choices(MovementType::ladder_fall, context,
                                              {start, std::vector<std::int64_t>{end}, false}));
    }
};

UnitPrograms::UnitPrograms(UnitContext context) : state_(std::make_unique<State>()) {
    state_->context = std::move(context);
}
UnitPrograms::~UnitPrograms() = default;

std::optional<UnitVariant> UnitPrograms::next() {
    State& s = *state_;
    if (!s.started) {
        s.started = true;
        s.n = s.context.ticks;
        s.entry = s.context.entry_state;
        s.leave = s.context.exit_state;
        integer(integer_value(s.n), "movement generation ticks", 1, 200);
        s.first = std::max<std::int64_t>(0, s.entry - 1);
        s.before = s.normal(0, s.first);
        s.after = s.normal(s.leave, s.n);
        if (s.context.exit_kind != LadderExitKind::top)
            s.falls = generate_unit_choices(MovementType::ladder_fall, s.context,
                                            {s.first, std::vector<std::int64_t>{s.leave}, false});
        else
            s.phase = 1;
    }
    while (true) {
        if (s.phase == 0) {
            if (s.fall < s.falls.size()) {
                const std::vector<MovementUnit> middle{s.falls[s.fall++].unit};
                return UnitVariant{joined({&s.before, &middle, &s.after}),
                                   std::vector<bool>(static_cast<std::size_t>(s.n), false),
                                   {},
                                   {},
                                   false,
                                   false};
            }
            s.phase = 1;
        }
        if (!s.climbs) s.climbs.emplace(s.context, UnitOptions{std::nullopt, std::nullopt, s.phase == 1});
        std::optional<UnitChoice> choice = s.climbs->next();
        if (!choice) {
            if (s.phase == 2) return std::nullopt;
            s.phase = 2;
            s.climbs.reset();
            continue;
        }
        const std::int64_t start = choice->unit.start, end = choice->unit.end;
        const std::vector<MovementUnit> leading = s.fall_units(s.first, start), trailing = s.fall_units(end, s.leave);
        if ((s.first < start && leading.empty()) || (end < s.leave && trailing.empty())) continue;
        const std::set<std::int64_t> primary(choice->primary_hit_inputs.begin(), choice->primary_hit_inputs.end());
        std::vector<bool> hit;
        for (std::int64_t t = 0; t < s.n; ++t) hit.push_back(primary.count(t) > 0);
        const Nullable<ClimbWindow> window = choice->climb_window.value_or(Nullable<ClimbWindow>{});
        std::vector<std::int64_t> stops;
        if (window.value)
            for (std::int64_t t = (*window.value)[0]; t < (*window.value)[1]; ++t)
                if (!primary.count(t)) stops.push_back(t);
        const std::vector<MovementUnit> middle{choice->unit};
        return UnitVariant{joined({&s.before, &leading, &middle, &trailing, &s.after}),
                           std::move(hit),
                           window,
                           std::move(stops),
                           choice->beginning_stop.value(),
                           choice->end_stop.value()};
    }
}

std::vector<UnitVariant> generate_unit_programs(const UnitContext& context) {
    UnitPrograms programs(context);
    std::vector<UnitVariant> out;
    while (std::optional<UnitVariant> program = programs.next()) out.push_back(std::move(*program));
    return out;
}

std::vector<MovementUnit> materialize_generated_units(const std::vector<MovementUnit>& units, std::int64_t ticks,
                                                      const std::vector<bool>& sneak) {
    std::vector<MovementUnit> selected;
    for (MovementUnit unit : units) {
        if (unit.start >= ticks) continue;
        unit.end = std::min(unit.end, ticks);
        std::vector<std::int64_t> inputs;
        for (std::int64_t t = unit.start; t < unit.end; ++t)
            if (sneak.at(static_cast<std::size_t>(t))) inputs.push_back(t);
        unit.sneak_inputs = std::move(inputs);
        selected.push_back(std::move(unit));
    }
    return selected;
}

std::vector<std::int64_t> sneak_domain(const std::vector<MovementUnit>& units, const UnitContext& context,
                                       const std::vector<std::int64_t>& primary) {
    std::set<std::int64_t> selected;
    const std::set<std::int64_t> hits(primary.begin(), primary.end());
    for (const MovementUnit& unit : units) {
        if (unit.type == MovementType::normal || unit.type == MovementType::ladder_fall) {
            for (std::int64_t t = unit.start; t < unit.end; ++t) selected.insert(t);
        } else if (unit.type == MovementType::ladder_climb) {
            for (std::int64_t t = unit.start; t < unit.end; ++t)
                if (!hits.count(t) || t == context.entry_state) selected.insert(t);
        } else if (unit.type != MovementType::ceiling && unit.type != MovementType::stepping) {
            fail("Unknown movement type '" + std::string(codec::enum_name(unit.type)) + "'");
        }
    }
    return {selected.begin(), selected.end()};
}

}  // namespace pkc
