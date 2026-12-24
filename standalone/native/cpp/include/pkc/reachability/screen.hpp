// Branch conditioning of interaction envelopes.
#pragma once

#include <vector>

#include "pkc/envelopes.hpp"
#include "pkc/program.hpp"
#include "pkc/value.hpp"

namespace pkc {

struct ConditionedEnvelopes {
    Envelopes envelopes;
    ReachVerdict proof;
};

// `envelopes` conditioned on `extra_rows`. Envelopes with a model are rebuilt over it with the rows added, the result
// carrying its model; the rebuild's travel check treats the rows as a child's, starting at the earliest state they
// bind.
ConditionedEnvelopes condition_envelopes(const Envelopes& envelopes, const std::vector<ConstraintRow>& extra_rows);

}  // namespace pkc
