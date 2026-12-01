// Branch conditioning of interaction envelopes.
#pragma once

#include <vector>

#include "pkc/envelopes.hpp"
#include "pkc/program.hpp"
#include "pkc/value.hpp"

namespace pkc {

struct ConditionedEnvelopes {
    Envelopes envelopes;
    Value proof;  // {ruledOut, reason, ...}
};

// `envelopes` conditioned on `extra_rows`; `objective` may be null. Envelopes with a model are rebuilt over it with the
// rows added, the result carrying its model.
ConditionedEnvelopes condition_envelopes(const Envelopes& envelopes, const std::vector<ConstraintRow>& extra_rows,
                                         bool refine, const Objective* objective);

}  // namespace pkc
