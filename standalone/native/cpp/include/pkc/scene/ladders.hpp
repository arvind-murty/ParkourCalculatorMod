// Ladder columns, regions and climb constraints.
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "pkc/numerics/model.hpp"
#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/value.hpp"

namespace pkc {

// A ladder column (one cell wide) or region: its X/Z span [x, maxX) by [z, maxZ) (a column's maxX and maxZ are
// absent: one cell) and its heights [minY, maxY); a region that is not one box lists its rectangular volumes. Ids are
// tuple texts such as "(1, 2, 3)".
struct LadderRegion {
    std::string id;
    std::int64_t x = 0, z = 0, min_y = 0, max_y = 0;
    std::optional<std::int64_t> max_x, max_z;
    std::optional<std::vector<LadderRegion>> volumes;
};

// A solid of a climb wall, by its index among the scene's solids.
struct WallPart {
    std::int64_t solid_index = 0;
    Box box;
};

// A wall a climb presses against: the plane on `axis` faced from `direction`, and the solids in it. The fall-only
// context (mode "fall_only") has no parts.
struct ClimbWall {
    std::optional<std::string> mode;
    std::string axis;
    std::int64_t direction = 0;
    Num plane;
    std::vector<WallPart> parts;
};

// A face of a ladder region a schedule enters through (with its family, front or side, and channel name) or leaves
// through: the plane on `axis` crossed moving in `direction`.
struct LadderFace {
    std::optional<std::string> family, channel;
    std::string axis;
    std::int64_t direction = 0;
    Num plane;
};

// A ladder schedule's constraints: the occupancy, entry, exit and wall rows, the climb's wall contacts, and their
// scene contacts with the finite wall corridor each climb tick uses.
struct ScheduleConstraints {
    std::vector<ConstraintRow> rows;
    std::vector<HorizontalContact> contacts;
    Array scene_contacts;
};

std::vector<LadderRegion> ladder_columns(const std::vector<BlockCell>& cells);
std::vector<LadderRegion> ladder_regions(const std::vector<BlockCell>& cells);
// The region's X/Z rectangles [x0, x1, z0, z1] at height y.
std::vector<std::array<Num, 4>> region_rectangles(const LadderRegion& region, double y);
bool region_contains(const LadderRegion& region, const std::array<Num, 3>& position);
std::array<Num, 2> region_axis(const LadderRegion& region, const std::string& axis);  // [lo, hi]
std::vector<ClimbWall> climb_walls(const LadderRegion& region, const std::vector<Box>& solids);
std::vector<ClimbWall> movement_contexts(const LadderRegion& region, const std::vector<Box>& solids, bool include_fall);
std::vector<LadderFace> entry_channels(const LadderRegion& region, const ClimbWall& wall);
// The row keeping state `state` on the outer side of `face`.
ConstraintRow face_outside_row(const LadderFace& face, std::int64_t state, const std::string& name);
ScheduleConstraints schedule_constraints(const Value& schedule, const LadderRegion& region, const ClimbWall& wall,
                                         const LadderFace& entry_face, const std::optional<LadderFace>& exit_face,
                                         std::int64_t start);
// The region's faces, nearest the X/Z target first.
std::vector<LadderFace> exit_faces(const LadderRegion& region, const std::array<Num, 2>& target);

}  // namespace pkc
