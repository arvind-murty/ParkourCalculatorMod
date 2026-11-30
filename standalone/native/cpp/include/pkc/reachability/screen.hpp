// Branch conditioning of interaction envelopes.
#pragma once

#include "pkc/value.hpp"

namespace pkc {

// `envelopes` conditioned on `extra_rows`, as {envelopes, proof}; `objective` may be null. Envelopes with a model are rebuilt over it with the rows added, the result carrying its model.
Value condition_envelopes(const Value& envelopes, const Array& extra_rows, bool refine, const Value* objective);

}  // namespace pkc
