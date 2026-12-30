// The transfer table: every way to leave a launch for another face, as a tree of starts and their endings.
// Each airborne start (how the player leaves the ground) lists its endings (how its flight ends) with their fastest
// airtimes; moves that rise from the launch without an airborne start are listed apart. It holds geometry and each
// move's one vertical trace (from rest at the launch's feet: generation never simulates a move itself): it
// takes the face reachability table's faces (SceneGeometry::reachable) and keeps each landing only where the face
// table's reach formula (within_reach) reaches the face at the landing's own airtime; reach from an actual arrival is
// generation's. Generation builds every choice from a grounded state from it (movement/generation), each start with its
// ending as one whole move, and the faster take-off search reads it, through InteractionGate::transfers, which keeps
// one table per launch.
//
// Every node lists its variants (a rectangle, a way off or into a face, a corner, or a combination of them), each as
// that choice's rows, which generation copies (every row's part variant), with ticks counted from the transfer's state
// 0 (the start's first input) and in generation's order: an entry's crossed edge's row first (side_variants reads it),
// a corner's X edge's row first. A whole transfer's rows are a start variant's, then an ending variant's. A node
// without rows has one empty variant (a jump; a pretend launch's walk-off); a node generation can build no variant of
// is not listed. Expansion keeps everything that needs the arrival: reach, the walk-off's drop rule and the order
// inside its leave sets, side tagging and backward verdicts.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/spatial/surfaces.hpp"

namespace pkc {

// One variant: its rows, the rectangle generation's landing rules and backward verdict judge (a landing's or ceiling
// hit's rectangle, or the rectangle a grind, step, slab boost, blip or blip-up ends in; none for a walk-off way, a
// corner, which corner_after judges from its rows, or an empty variant), the span [crossing_begin, crossing_end)
// of its rows that is its way in or corner: side_variants reads the span's first row as the side's entry and every
// other row as what the move's sides share (empty for a variant without a way in or corner), a walk-off way's
// side off the launch face (its landing group's order reads its region) and the launch rectangle it leaves from (a
// walk-off from a supported launch and a run step only: generation takes the variants of the rectangle the player last
// stood in).
struct TransferVariant {
    std::vector<ConstraintRow> rows;
    std::optional<Region> judged;
    std::size_t crossing_begin = 0, crossing_end = 0;
    std::optional<FaceSide> way;
    std::optional<Region> launch;
};

// How a transfer leaves the launch into the air: a normal jump; a jump hitting the underside `via` (ceiling) or
// grinding it (grind); a corner jump cancel past the step neighbour `via`; a walk-off, with no jump; a slab boost onto
// the step neighbour `via` that steps up again on its landing tick there (its plain landing is a ground move).
enum class StartKind { jump, ceiling, grind, corner_jump_cancel, walk_off, slab_boost };

// How an airborne start's flight ends: landing on a top, or a blip, blip-up, corner blip or corner blip-up from a
// lower face `via` onto (or past) its step neighbour `higher` on the landing's grounded tick.
enum class EndingKind { land, blip, blip_up, corner_blip, corner_blip_up };

// A move from the launch onto a step neighbour with no airborne start: a slab boost, a normal step up, or a normal step
// onto a top as high as the launch (level_step), taken from over neither face: the run tick before it carried the
// player off the launch, still grounded, and short of the neighbour (over it, the crossing is a walk-off's landing). A
// step over is the same onto a top lower by less than kRestFall: it ends at the launch's height, a pretend face over it.
enum class GroundKind { slab_boost, step, level_step, step_over };

// How a transfer leaves its launch face after its run ticks: a jump (any jumping start, a slab boost included), a
// walk-off (a fall, a one-input crossing or step-up included, and a level step or step over, which leave the face by a
// run tick as they do), a walking step-up, or a low one, by at most a jump tick's rise: too little for a slab boost to
// cover it.
enum class StartClass { jumping, walk_off, step, low_step };
StartClass start_class(StartKind kind);
StartClass step_class(double rise);  // a step's, ending `rise` above the feet

// One variant of an ending: its rows (a landing rectangle; a blip family's lower rectangle, then its way into the
// higher top and that top's rectangle, or its corner) and the variants of its start it pairs with, by index in
// ascending order: those whose rows hold together with its own (rows_bound_regions), each in its landing group, judged
// against its first rectangle (the landing rectangle, a blip family's lower rectangle) by leave_class: a walk-off by
// its way off the launch face, a grind's or slab boost's entry by the face edge it crosses inward, a corner jump cancel
// by the corner's X edge, the launch face's far side for backward. Side is the default: a start with no crossing (a
// jump, a ceiling hit, a pretend launch's walk-off) lists every variant as side. Forward and side are tried together,
// backward only when neither has a variant the arrival reaches (the drop rule, at expansion). An ending variant no
// start variant pairs with is left out, and so is an ending left with no variant.
struct EndingVariant : TransferVariant {
    std::vector<std::size_t> forward, side, backward;
};

// One ending of an airborne start: where the player ends (`target`, the launch its next move leaves from: a top's face
// at its plane, standing on it, or a blip-up's or corner case's pretend face, retained_launch) and the fastest airtime
// there: every input from the start's first input (the jump input, or a walk-off's walk-off input, grounded with its Y
// phase already falling) through the landing input (reach_radius). A blip-family ending lands on its grounded tick as
// a landing on `via` would, so it has that landing's airtime. `height` is the feet's height on the landing tick
// (airtime - 1), where a blip-family case's event meets its faces. `vertical` is its own vertical contact (the landing,
// or the blip-family case on the grounded tick's state) and `trace` the whole move's vertical trace, simulated once
// here from rest at the launch's feet through `airtime` inputs with its start's contacts and its own: every variant
// of every start variant shares it.
struct FlightEnding {
    EndingKind kind = EndingKind::land;
    std::optional<std::string> via, higher;  // a blip-family ending's lower face and step neighbour
    Launch target;
    std::int64_t airtime = 0;
    double height = 0;
    std::vector<EndingVariant> variants;
    std::vector<VerticalContact> vertical;
    std::shared_ptr<const Trace> trace;
};

// One airborne start and its endings, ordered by kind, via, higher, then target. Its variants: a ceiling hit's
// rectangle of the underside; a grind's way into the underside with the rectangle it borders; a corner jump cancel's
// corner; a walk-off's way off the launch face; a slab boost's way into its top with the rectangle it borders. A
// ceiling hit's `hit` is the input it meets the underside on (its contact on the next state). `vertical` is its own
// vertical contacts: a ceiling hit's contact, a grind's, corner jump cancel's or slab boost's case on the jump input's
// state; none for a jump or walk-off.
struct AirborneStart {
    StartKind kind = StartKind::jump;
    std::optional<std::string> via;
    std::vector<FlightEnding> endings;
    std::vector<TransferVariant> variants;
    std::optional<std::int64_t> hit;
    std::vector<VerticalContact> vertical;
};

// One ground move onto its target's face (a step neighbour of the launch's face), with its airtime: 2 for a slab boost,
// 1 for a normal step (its one grounded input). Its variants: a way into the target with the top rectangle it borders,
// and for a level step or step over a way off the launch on the same state.
// `vertical` is its case's contact (and a slab boost's landing on the top) and `trace` its vertical trace from rest at
// the launch's feet, which every variant shares.
struct GroundMove {
    GroundKind kind = GroundKind::slab_boost;
    Launch target;
    std::int64_t airtime = 0;
    std::vector<TransferVariant> variants;
    std::vector<VerticalContact> vertical;
    std::shared_ptr<const Trace> trace;
};
StartClass start_class(const GroundMove& move);

// The starts, ordered by kind then via (a start with no ending is left out, and a start lists only the variants some
// ending variant pairs with), and the ground moves, by kind then target. `run_tick` is a supported launch's run tick's
// trace (no jump, landing back on the launch's own top on its first descent, the next state); null for a pretend face.
// `run_step` is the level step back onto a supported launch's own face, over a notch or gap between two of its
// rectangles: a kind of run tick, no transfer (generation picks the rectangles); none for a face of one rectangle.
struct TransferTable {
    std::vector<AirborneStart> starts;
    std::vector<GroundMove> ground;
    std::shared_ptr<const Trace> run_tick;
    std::optional<GroundMove> run_step;
};

// Every transfer from `launch` with its feet. Ceiling and grind starts only when the scene allows ceiling hits;
// walk-offs onto faces other than a supported launch's own (a pretend face's player falls onto the face under it).
TransferTable transfer_table(const Scene& scene, const SceneGeometry& geometry, const Launch& launch);

// The region a move's rows hold the player in at each state (held_regions, movement/cases).
using HeldRegions = std::vector<std::pair<std::int64_t, Region>>;
// The state of a transfer's launch rectangle: the tick before its first input.
inline constexpr std::int64_t kBeforeStart = -1;

// What is in reach when the player may start anywhere on the launch face, asked before a variant's rows are written: a
// large face has millions of variants and few in reach. `jumping`: whether the transfer's first input jumps. Both may
// only say no to what is impossible, and to a variant when they do to a part of it.
struct TransferReach {
    std::function<bool(bool jumping, const HeldRegions& held)> from_launch;  // each region, from one rectangle of the face
    std::function<bool(bool jumping, const HeldRegions& held)> all_along;    // each later region from each earlier one
};
// The table with only the variants, and pairs of a start's and an ending's, in `reach`. A step onto another top, a slab
// boost, a blip and a blip up have a variant for each edge of that top, not for each way in and rectangle
// (entered_by_edge); a walk-off, a level step and a step over have one for each edge they leave by (ways_off_by_edge). Each
// airborne start goes to `take` when it is done, in the table's order, and the table returned has none, so that no two are
// held at once.
TransferTable transfer_table(const Scene& scene, const SceneGeometry& geometry, const Launch& launch,
                             const TransferReach& reach, const std::function<void(const AirborneStart&)>& take);

}  // namespace pkc
