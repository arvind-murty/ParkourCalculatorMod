// The sweep: a natural jump's heading turned off its aim, left and right, to find the headings a player would also
// consider: around an obstacle the aimed jump hits, or toward more room on its landing region.
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "pkc/frame/natural_jump.hpp"

namespace pkc::frame {

// A failed scene check of a jump. With a face it hit that face's cover rectangle on the move from state `tick` to
// tick + 1 of the jump's own positions, moving along `axis`; `corners` are the ends of that rectangle at the jump's
// feet height ([x, z], face_corners). Without a face the check failed without hitting anything. The reason is the
// scene check's, or the caller's own name for a failure it sets aside.
struct SweepHit {
    std::optional<std::string> face;
    std::optional<std::int64_t> rectangle, tick, axis;
    std::string reason;
    std::vector<std::array<double, 2>> corners;
};

// One heading: its turn (radians off the aimed heading), the jump's fit, fit tick and distance, and its hit (a hit
// with a face); scene_reason is a failed check's reason when it hit nothing.
struct SweepOption {
    double turn{}, heading{}, fit{};
    std::optional<std::int64_t> fit_tick;
    double distance{};
    std::optional<SweepHit> hit;
    std::optional<std::string> scene_reason;
};

enum class SweepTrigger { obstacle, landing, best_fit };

// A side's stop: the option, why the walk stopped there and the corner it turns around. An obstacle stop names the
// face it cleared and every corner of the hit its path touches.
struct SweepStop {
    SweepOption option;
    SweepTrigger trigger = SweepTrigger::obstacle;
    std::optional<std::array<double, 2>> corner;
    std::optional<std::string> cleared;
    std::optional<std::vector<std::array<double, 2>>> touched;
};

struct SweepSide {
    std::vector<SweepStop> stops;
    std::vector<SweepOption> samples;
};

struct Sweep {
    SweepOption aimed;
    SweepSide left, right;
};

// The aimed natural jump (natural_jump) and, per side, its heading turned by 5, 10, ..., 90 degrees (left turns
// counterclockwise: the heading grows from +X toward +Z). It presents options and never picks among them by score;
// fit, turn, distance and airtime are for the caller to weigh.
// - start, coefficients, target, rows: as natural_jump.
// - hit: the scene check of a natural_jump_at result, nullopt when nothing is in the way.
// Each side walks its samples from the aimed option and ends at the first option that is clear (no hit) with fit 1,
// turning further only costing aim; its stops, in turn order:
// - obstacle: the previous option hits and the sample is clear; refined by 3 bisection steps to the clear end, with
//   `cleared` (the face the last hitting heading hit) and the corner of that hit nearest where that heading, which
//   barely hits, clips it: the corner the cleared path goes around; and `touched`, every corner of the hit the cleared
//   path passes within the refinement's own error (a path flush along a face touches both its ends).
// - landing: the previous option (or obstacle stop) is clear with fit below 1 and the sample is clear with fit 1;
//   refined by 3 bisection steps to the clear fit-1 end; the corner is the stop's state at the tick whose region
//   bound the unfit end (the landing region's edge, or a ceiling's).
// - best_fit: the side never reaches a clear fit-1 option: its clear sample of highest fit (the nearest turn on
//   ties), with its state at its fit tick as the corner; left out when a stop already sits at that heading.
// An aimed jump that is clear with fit 1 has no stops.
Sweep sweep(const JumpStart& start, const Model& coefficients, std::array<double, 2> target,
            const std::vector<ConstraintRow>& rows,
            const std::function<std::optional<SweepHit>(const NaturalJump& jump)>& hit);

}  // namespace pkc::frame
