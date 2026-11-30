// Ladder transfers on JSON values (the paths without an entry probe, which no caller passes), with the program seed of
// movement/contacts.hpp.
#pragma once

#include <cstdint>
#include <functional>

#include "pkc/movement/contacts.hpp"
#include "pkc/value.hpp"

namespace pkc {

Value episode_from_event(const Value& event, std::int64_t offset = 0);
Value open_program(const Value& event);
// recompose(prefix, episodes, target_top, max_inputs, sneak=sneak, contacts=contacts); null sneak or contacts: the
// prefix's.
Value recompose(const Value& prefix, const Value& episodes, const Value& target_top, std::int64_t max_inputs,
                const Value& sneak, const Value& contacts);
// The program's contact seed within `horizon` (movement/contacts.hpp).
Value program_seed(const Value& program, std::int64_t horizon);

struct AppendOptions {  // append_ladder_programs' keyword arguments
    Value toward;
    std::int64_t max_inputs = 200, max_entry = 14, max_programs = 16, max_contact_variants = 16, max_events = 3,
                 min_climb_inputs = 0;
    Array solids;
};
Value append_ladder_programs(const Value& prefix, const Value& column, const Value& wall, const AppendOptions& options,
                             const ContactStops& stops);
// finish_programs(prefix, target_top, solids, ...): {programs: [...] in yield order, report: {...}}.
Value finish_programs(const Value& prefix, const Value& target_top, const Array& solids, std::int64_t max_inputs,
                      std::int64_t max_contact_variants, std::int64_t max_events, const ContactStops& stops);

struct ChainOptions {  // iter_chain_programs' keyword arguments
    std::int64_t max_inputs = 200, max_entry = 14, max_interactions = 12, max_programs = 16, max_prefixes = 64,
                 max_pending = 256, max_contact_variants = 16, max_events = 3, min_climb_inputs = 0;
    // Tests only, unset in production: the extension generator in place of append_ladder_programs.
    std::function<Value(const Value& prefix, const Value& column, const Value& wall, const AppendOptions& options,
                        const ContactStops& stops)>
        append_programs{};
};
// iter_chain_programs(first, regions, solids, target, ...): {programs: [...] in yield order, report: {...}}.
Value iter_chain_programs(const Value& first, const Array& regions, const Array& solids, const Value& target,
                          const ChainOptions& options, const ContactStops& stops);

}  // namespace pkc
