// Minimum held ticks: the natural-fit test, the held set and the strat list a ladder solves.
// A strat is run ticks, then jumps on the held faces, before the jump onto the anchor.
// Index: docs/design/ANCHOR_POLICY_DECISIONS.md#heuristics-index.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <tuple>
#include <vector>

#include "pkc/movement/airtimes.hpp"
#include "pkc/program.hpp"
#include "pkc/spatial/cells.hpp"
#include "pkc/spatial/surfaces.hpp"

namespace pkc {

inline constexpr double kNaturalFitFactor = .7;  // a strat fits when its room exceeds this share of its travel

// The room from the decision point to q, the held set's point nearest the anchor's guide set, against the travel of
// full acceleration toward g, the guide set's point nearest q: the strat fits when the room exceeds
// kNaturalFitFactor of the travel. A hop back onto its launch face is the strat of one jump with that face alone held.
struct NaturalFit {
    std::array<double, 2> q{}, g{};  // x, z
    double room{}, travel{};
    bool fits = false;
};

// The natural fit of a strat from the solved decision `point` and `velocity` (x, z), on the held faces' `held` regions,
// toward the anchor's guide set `anchor_set` (its x and z), over the strat's held ticks' `magnitudes` and `frictions`.
// Along an edge of nearest points, the one nearest the decision point is q.
NaturalFit natural_fit(const std::vector<double>& point, const std::vector<double>& velocity,
                       const std::vector<Region>& held, const std::vector<NumBox>& anchor_set,
                       const std::vector<double>& magnitudes, const std::vector<double>& frictions);

// A strat's held ticks as the coefficient compiler's schedule: each run tick on the ground, each jump its jump tick on
// the ground then its airborne ticks.
struct StratTicks {
    std::vector<bool> grounded, jump;
};
StratTicks strat_ticks(std::int64_t run_ticks, const std::vector<std::int64_t>& airtimes);

// The longest airtime that joins a face to the take-off face (interim, with held_set's joining rule).
inline constexpr std::int64_t kJoinAirtime = 3;

// A jump between held faces, as the airtime table gives it from `from`.
struct HeldJump {
    std::string from;
    JumpKind kind = JumpKind::jump;
    std::optional<std::string> via;
    std::string to;
    std::int64_t airtime = 0;
};

// The take-off face and the faces joined to it, the jumps between them (a strat's jumps) and the steps up between
// them (a strat's run ticks may step up).
struct HeldSet {
    std::vector<std::string> faces;  // the take-off face first, then the joined faces in table order
    std::vector<HeldJump> jumps;     // by held face, then as the airtime table orders them
    std::vector<std::tuple<std::string, std::string>> steps;  // [from, onto], by held face, then in held face order
};

// A face's airtime table, its feet at the face's plane (InteractionGate::airtimes).
using AirtimeTable = std::function<const std::vector<LaunchJump>&(const Face& launch)>;

// The held set of `take_off`: the faces a step up onto a step neighbour, a slab boost or another jump of at most
// kJoinAirtime joins to it, in either direction, not grown further; walk-offs never join. A jump counts only where a
// flight of its airtime reaches the face (flight_reaches), and only for the movement `types` searched. The `anchor`
// never joins: landing on it ends a strat. Its steps are every step up between two held faces.
// Interim: joining by steps and short jumps is an ad hoc rule until a more robust one replaces it (deferred S12).
HeldSet held_set(const SceneGeometry& geometry, const std::string& take_off, const std::string& anchor,
                 const AirtimeTable& airtimes, const std::vector<MovementType>& types);

// A strat: run ticks, some of them steps up along a path of held faces, then a chain of jumps between held faces (the
// first leaving the face the steps end on, else the root's), before the jump onto the anchor. Its length is its held
// ticks. Where the steps sit among the run ticks is not part of the strat: every placement is one of its variants.
struct Strat {
    std::int64_t run_ticks = 0;  // steps included
    std::vector<std::string> steps;  // the faces stepped onto, in order
    std::vector<HeldJump> jumps;
    std::int64_t length = 0;  // run ticks + airtimes
    bool fits = false;
    bool end = false;  // the one strat built without fitting: the shortest with one jump more than any fitting strat
};

// The strats a ladder from `root_face` builds, in the order it solves them: shortest first, then fewer run ticks, then
// the faces stepped onto, then the jumps' airtimes in order, their kinds and faces. Steps follow a path of steps up
// from the root's face (each step between two faces at most once, as steps only go up), each needing one run tick; the
// chains start on the path's last face. A strat with k jumps takes run ticks (its steps' included) only while it stays
// shorter than the shortest strat of k + 1 jumps on any path; every strat must pass `fits`, and a chain is extended
// only while it fits. Then the end strat: with n the most jumps of a fitting strat, the shortest chain of n + 1 jumps
// from the root's face, marked `end` when it does not fit. No strat is longer than `horizon`.
std::vector<Strat> strat_list(const std::string& root_face, const HeldSet& held,
                              const std::function<bool(const Strat&)>& fits, std::int64_t horizon);

// Whether a strat's next move fits naturally, judged on that move alone: its run ticks (steps included) and its jump.
using MoveFits = std::function<bool(std::int64_t run_ticks, const std::optional<HeldJump>& jump)>;

// The strats one move longer than a prefix, each as a whole strat. Only jump landings are prefixes, so `prefix` is
// either the root (no jumps; `face` the root's face) or a strat whose last jump landed on `face`.
struct StratExtensions {
    std::vector<Strat> fitting;  // in solve order
    std::vector<Strat> unfit;    // the jumps with no run ticks before them that do not fit, in solve order
};

// From the root, the first moves: run ticks, some of them steps up along a path of held faces (the steps' own run
// ticks at least), then nothing (one run tick at least) or one jump from the face the steps end on. A strat with run
// ticks stays shorter than the shortest strat of one more jump on any path (the run-tick cap), and a jump that does
// not fit with its fewest run ticks takes no more. From a jump landing, each jump from `face`, with no run ticks. No
// strat is longer than `horizon`.
StratExtensions strat_extensions(const HeldSet& held, const Strat& prefix, const std::string& face,
                                 const MoveFits& fits, std::int64_t horizon);

}  // namespace pkc
