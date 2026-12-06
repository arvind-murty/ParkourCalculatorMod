// The passages an obstacle encounter's faces describe, the sides they are made of, and their gates on a plan; the
// constraint generator builds them and the route evidence reads them.
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <tuple>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/spatial/surfaces.hpp"

namespace pkc {

using SideKey = std::vector<std::tuple<Axis, std::int64_t, double>>;  // [axis, direction, plane] per bound

enum class EncounterAxis { x, xz, y, z };

constexpr EncounterAxis encounter_axis(Axis axis) {
    return axis == Axis::x ? EncounterAxis::x : axis == Axis::y ? EncounterAxis::y : EncounterAxis::z;
}

constexpr std::optional<Axis> single_axis(EncounterAxis axis) {
    switch (axis) {
        case EncounterAxis::x: return Axis::x;
        case EncounterAxis::y: return Axis::y;
        case EncounterAxis::z: return Axis::z;
        case EncounterAxis::xz: return std::nullopt;
    }
    return std::nullopt;
}

// A cluster side an encounter can touch; its region's unbounded edges are null.
struct EncounterSide {
    SideKey key;
    std::vector<SideBound> bounds;
    std::vector<std::int64_t> owners;
    std::array<std::optional<double>, 4> region;
    EncounterAxis axis = EncounterAxis::x;  // X, Z, Y, or XZ for a corner
    std::int64_t direction = 0;
    std::optional<double> plane;
};

// How many switches between consecutive faces stay horizontal, involve the vertical, and in all.
struct BlockageCounts {
    std::int64_t horizontal = 0, vertical = 0, total = 0;
};

// A passage switch on a plan: its leg, the offset from that leg's jump and the movement phase (0 Y, 1 X, 2 Z).
struct PhaseReference {
    std::int64_t leg = 0, offset = 0, phase = 0;
};

// One encounter's passage over its stretch: the faces it passes in order and the phases it switches at.
// A passage's kind by its horizontal blockages (vertical_passage none, cross_neo one, wide_neo two, long_neo more), or
// plain passage for one a variant observed.
enum class PassageKind { cross_neo, long_neo, passage, vertical_passage, wide_neo };

struct Passage {
    std::int64_t leg = 0, cluster_id = 0;
    std::vector<std::int64_t> members;
    std::string block_id;
    std::array<std::int64_t, 2> segment{};
    std::vector<EncounterSide> faces;
    std::vector<std::int64_t> gates, switch_phases;  // each switch's tick, and its phase 3 * tick + Y/X/Z
    std::vector<std::tuple<std::int64_t, std::int64_t, SideKey>> phase_spans;  // [first, last phase, face]
    std::vector<EncounterSide> entry_faces, exit_faces;
    PassageKind kind = PassageKind::passage;
    BlockageCounts blockage_counts;
    std::int64_t blockage_count = 0;
    std::optional<std::vector<PhaseReference>> phase_references;  // set once a plan places the switches
};

// One switch of a passage on a plan: its block and leg, the plan states the switch spans, its movement phase, the
// face axes it switches between ("X->Z") and whether the vertical takes part.
struct GateEvent {
    std::string block_id;
    std::int64_t leg = 0, first_state = 0, second_state = 0, phase = 0;
    std::string type, kind;
};

// A block's blockage counts summed over the passages through it.
struct BlockageUsage {
    std::string block_id;
    std::int64_t horizontal = 0, vertical = 0, total = 0;
};

}  // namespace pkc
