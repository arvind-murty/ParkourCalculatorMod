// movement/generation.py's timeline generators (the normal, ladder_fall and ladder_climb generators outside open mode),
// generate_unit_programs, materialize_generated_units and sneak_domain, plus ladder/schedules.climb_variants, on JSON
// contexts (the context keys these generators read).
#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "pkc/value.hpp"

namespace pkc {

struct UnitOptions {  // generate_choices(kind, context, **options)
    std::optional<std::int64_t> start;  // absent or None: the generator's default (0, or every first climb input)
    std::optional<Array> ends;
    bool contact_only = false;
};

// GENERATORS[kind].generate(context, **options) outside open mode, each choice checked to be of `kind`.
Array generate_unit_choices(const std::string& kind, const Object& context, const UnitOptions& options);
// ladder/schedules.climb_variants(first, end, ticks); the Value overload checks its arguments as the Python does (a
// bool is not an int).
Array climb_variants(std::int64_t first, std::int64_t end, std::int64_t ticks);
Array climb_variants(const Value& first, const Value& end, const Value& ticks);
// generate_unit_programs(context): every variant, in the Python's order.
Array generate_unit_programs(const Object& context);
// The same variants as a lazy stream, built as the Python generator is consumed.
class UnitPrograms {
public:
    explicit UnitPrograms(Object context);
    ~UnitPrograms();
    std::optional<Value> next();

private:
    struct State;
    std::unique_ptr<State> state_;
};
Array materialize_generated_units(const Array& units, std::int64_t ticks, const Array& sneak);
// sneak_domain(units, context, primary): sorted.
std::vector<std::int64_t> sneak_domain(const Array& units, const Object& context, const std::vector<std::int64_t>& primary);

}  // namespace pkc
