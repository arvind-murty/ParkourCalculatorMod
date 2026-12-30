// Where the transfers off a launch end, and in how many ticks at least, without the table's rows: the same targets and ticks
// as transfer_table's when the player may start anywhere on the face at any speed (choices_from_anywhere), at a small part of
// the cost. For whoever needs to know what leads where on a whole map before it makes a move.
#pragma once

#include <cstdint>
#include <map>
#include <memory>

#include "pkc/scene/scene.hpp"
#include "pkc/spatial/surfaces.hpp"

namespace pkc {

class TransferTargets {
public:
    // `scene` has its face table and outlives this.
    explicit TransferTargets(const Scene& scene);
    ~TransferTargets();

    // Every launch a transfer off `launch` ends on, with the fewest ticks of any there; a supported launch's run tick back
    // onto its own face counts. `fastest`: the most speed the player leaves the face with (kFastest but for their own start).
    std::map<Launch, std::int64_t> of(const Launch& launch, double fastest);

private:
    struct Known;  // what doesn't depend on the launch's height, kept from one launch to the next
    std::unique_ptr<Known> known_;
};

}  // namespace pkc
