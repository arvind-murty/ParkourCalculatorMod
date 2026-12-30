// What transfers a launch has, before any row: its starts with the faces each lands on and when, its ground moves, and the
// blips off a landing. Heights and rounded distances between whole faces decide it. The transfer table writes the rows
// (transfer_table.cpp); transfer_targets.cpp asks what is in reach without them.
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <tuple>
#include <utility>
#include <vector>

#include "pkc/movement/transfer_table.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/spatial/surfaces.hpp"

namespace pkc {

// The vertical traces a launch's transfers follow, each simulated once from rest at the launch's feet.
class TransferTraces {
public:
    using Shared = std::shared_ptr<const Trace>;

    // A jump that meets `ceiling`.
    const Shared& bounced(double feet, const VerticalContact& ceiling);
    // A jump with a case on its first input's state, through its landing on height `onto` (`ticks` is its airtime); null
    // when it doesn't land there.
    const Shared& cased(double feet, const VerticalContact& start, double onto);
    // A slab boost with its landing.
    const Shared& boosted(double feet, const VerticalContact& start);
    // Whether a blip-family case holds at the landing tick `landing` of `trace` by its own vertical rule (vertical_step, as
    // the replay applies it there).
    bool blips(const Trace& trace, std::int64_t landing, const VerticalContact& contact);

private:
    std::map<std::pair<double, double>, Shared> bounced_, boosted_;
    std::map<std::tuple<double, int, double, double, double>, Shared> cased_;
    std::map<std::tuple<double, double, bool, int, double, double>, bool> blips_;
};

// A landing's airtime and the trace that found it, whose landing tick is airtime - 1.
struct Landed {
    std::int64_t airtime = 0;
    std::shared_ptr<const Trace> trace;
};

// The faces a launch's flights can meet (FaceTable's, by kind) and what else the outline asks about a face.
struct NearFaces {
    std::vector<const Face*> landing, walk_off, ceiling;
    std::function<bool(const Face& face, Takeoff takeoff, std::int64_t airtime)> within;  // within_reach of the launch face
    std::function<bool(const Face& face, double y)> cornered;  // whether it has a convex corner at feet height y
};
// By the scene's face table; no ceilings when the scene allows no ceiling hit.
NearFaces near_faces(const Scene& scene, const SceneGeometry& geometry, const Launch& launch);

// A start with the faces it lands on, each within reach at its own airtime. `via`, `hit` and `vertical` as AirborneStart's.
struct StartOutline {
    StartKind kind = StartKind::jump;
    const Face* via = nullptr;
    std::optional<std::int64_t> hit;
    std::vector<VerticalContact> vertical;
    std::vector<std::pair<const Face*, Landed>> landings;
};
struct TransferOutline {
    std::vector<StartOutline> starts;
    std::vector<std::pair<GroundKind, const Face*>> ground;  // the kind and the step neighbour stepped onto
};
// Whether a kind has a way in, a corner or a way off isn't asked, but for a corner jump cancel's corner.
TransferOutline outline_transfers(const SceneGeometry& geometry, const Launch& launch, const NearFaces& near, TransferTraces& traces);

// The case's contact of a ground move or a start on the first input's state, at the take-off height `feet`.
VerticalContact case_contact(MovementCase movement_case, double feet);

// One face's step neighbours above it, by height: a rule about heights is asked once for all of a height.
using TopsAbove = std::map<double, std::vector<const Face*>>;
TopsAbove tops_above(const Face& lower);

// A blip-family ending from the landing `landed` on `lower`: at its landing tick the player steps onto, or past a corner
// of, a step neighbour above it. Whether the neighbour has a way in or a corner there isn't asked.
struct BlipOutline {
    EndingKind kind;
    VerticalContact contact;
    const std::vector<const Face*>* higher;  // of `above`
    // Where it ends: standing on the higher face, or on a pretend face over one of the two (retained_launch), at the height
    // the landing tick starts at.
    bool over_higher, supported;
    double feet;
};
std::vector<BlipOutline> outline_blips(const Face& lower, const TopsAbove& above, const Landed& landed, TransferTraces& traces);

}  // namespace pkc
