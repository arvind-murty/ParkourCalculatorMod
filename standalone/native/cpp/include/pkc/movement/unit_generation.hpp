// The timeline generators (the normal, ladder_fall and ladder_climb generators outside open mode), the unit programs,
// their materialization and the sneak domain, plus the ladder climb variants, on JSON contexts (the context keys these
// generators read).
#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "pkc/value.hpp"

namespace pkc {

struct UnitOptions {
    std::optional<std::int64_t> start;  // unset: the generator's default (0, or every first climb input)
    std::optional<Array> ends;
    bool contact_only = false;
};

// The choices of generator `kind` outside open mode, each checked to be of `kind`.
Array generate_unit_choices(const std::string& kind, const Object& context, const UnitOptions& options);
// The climb variants from `first` to `end` over `ticks`; the Value overload checks that its arguments are integers (a
// bool is not one).
Array climb_variants(std::int64_t first, std::int64_t end, std::int64_t ticks);
Array climb_variants(const Value& first, const Value& end, const Value& ticks);
// Every unit program variant of `context`, in generation order.
Array generate_unit_programs(const Object& context);
// The same variants as a lazy stream, built as it is consumed.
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
