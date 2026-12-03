// Ladder columns, regions and climb constraints. Ids are tuple texts such as "(1, 2, 3)"; columns are integer cells,
// planes come from solids.
#include "pkc/scene/ladders.hpp"

#include <algorithm>
#include <map>
#include <set>
#include <tuple>

#include "../schema.hpp"
#include "../program_records.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

const double kHalfWidth = f32(0.6) / 2;
const double kBodyHeight = f32(1.8);

std::string tuple_text(std::initializer_list<std::int64_t> values) {  // "(a, b, ...)"
    std::string out = "(";
    bool first = true;
    for (auto v : values) {
        out += (first ? "" : ", ") + std::to_string(v);
        first = false;
    }
    return out + ")";
}

LadderRegion column(std::int64_t x, std::int64_t z, std::int64_t lo, std::int64_t hi) {
    LadderRegion region;
    region.id = tuple_text({x, lo, z});
    region.x = x;
    region.z = z;
    region.min_y = lo;
    region.max_y = hi;
    return region;
}

std::vector<LadderRegion> columns_of(const std::vector<BlockCell>& cells) {
    std::map<std::pair<std::int64_t, std::int64_t>, std::set<std::int64_t>> grouped;
    for (const auto& c : cells) grouped[{c[0], c[2]}].insert(c[1]);
    std::vector<LadderRegion> columns;
    for (const auto& [xz, heights] : grouped) {
        std::optional<std::int64_t> start, previous;
        for (auto y : heights) {
            if (previous && y != *previous + 1) {
                columns.push_back(column(xz.first, xz.second, *start, *previous + 1));
                start.reset();
            }
            if (!start) start = y;
            previous = y;
        }
        if (start) columns.push_back(column(xz.first, xz.second, *start, *previous + 1));
    }
    return columns;
}

std::vector<LadderRegion> rectangular_regions(const std::vector<BlockCell>& cells) {
    std::vector<LadderRegion> regions;
    for (LadderRegion c : columns_of(cells)) {
        c.max_x = c.x + 1;
        c.max_z = c.z + 1;
        regions.push_back(std::move(c));
    }
    bool changed = true;
    while (changed) {
        changed = false;
        for (std::size_t i = 0; i < regions.size() && !changed; ++i) {
            LadderRegion& a = regions[i];
            for (std::size_t j = i + 1; j < regions.size(); ++j) {
                const LadderRegion& b = regions[j];
                if (a.min_y != b.min_y || a.max_y != b.max_y) continue;
                const bool along_x = a.z == b.z && a.max_z == b.max_z && (a.max_x == b.x || b.max_x == a.x);
                const bool along_z = a.x == b.x && a.max_x == b.max_x && (a.max_z == b.z || b.max_z == a.z);
                if (along_x || along_z) {
                    const std::int64_t x = std::min(a.x, b.x), mx = std::max(*a.max_x, *b.max_x);
                    const std::int64_t z = std::min(a.z, b.z), mz = std::max(*a.max_z, *b.max_z);
                    a.x = x;
                    a.max_x = mx;
                    a.z = z;
                    a.max_z = mz;
                    a.id = tuple_text({x, a.min_y, z, mx, a.max_y, mz});
                    regions.erase(regions.begin() + j);
                    changed = true;
                    break;
                }
            }
        }
    }
    return regions;
}

std::pair<Num, Num> axis_range(const LadderRegion& region, Axis axis) {
    const std::int64_t lo = axis == Axis::x ? region.x : region.z;
    const std::optional<std::int64_t>& hi = axis == Axis::x ? region.max_x : region.max_z;
    return {whole(lo), whole(hi ? *hi : lo + 1)};
}

std::vector<std::array<Num, 4>> rectangles(const LadderRegion& region, double y) {
    std::vector<std::array<Num, 4>> out;
    auto visit = [&](const LadderRegion& c) {
        if (!(static_cast<double>(c.min_y) <= y && y < static_cast<double>(c.max_y))) return;
        const auto [x0, x1] = axis_range(c, Axis::x);
        const auto [z0, z1] = axis_range(c, Axis::z);
        out.push_back({x0, x1, z0, z1});
    };
    if (region.volumes) {
        for (const LadderRegion& v : *region.volumes) visit(v);
    } else {
        visit(region);
    }
    return out;
}

LadderFace face(Axis axis, std::int64_t direction, const Num& plane) {
    return {std::nullopt, std::nullopt, axis, direction, plane};
}

}  // namespace

std::vector<LadderRegion> ladder_columns(const std::vector<BlockCell>& cells) { return columns_of(cells); }

std::vector<LadderRegion> ladder_regions(const std::vector<BlockCell>& cells) {
    std::set<BlockCell> remaining(cells.begin(), cells.end());
    std::vector<LadderRegion> regions;
    while (!remaining.empty()) {
        const BlockCell first = *remaining.begin();
        remaining.erase(remaining.begin());
        std::set<BlockCell> component{first};
        std::vector<BlockCell> pending{first};
        while (!pending.empty()) {
            const BlockCell c = pending.back();
            pending.pop_back();
            const BlockCell neighbours[6] = {{c[0] - 1, c[1], c[2]}, {c[0] + 1, c[1], c[2]}, {c[0], c[1] - 1, c[2]},
                                             {c[0], c[1] + 1, c[2]}, {c[0], c[1], c[2] - 1}, {c[0], c[1], c[2] + 1}};
            for (const auto& n : neighbours)
                if (remaining.erase(n)) {
                    component.insert(n);
                    pending.push_back(n);
                }
        }
        const std::vector<BlockCell> sorted(component.begin(), component.end());
        std::vector<LadderRegion> volumes = rectangular_regions(sorted);
        if (volumes.size() == 1) {
            regions.push_back(std::move(volumes[0]));
            continue;
        }
        std::string id = "region:[";
        for (std::size_t i = 0; i < sorted.size(); ++i)
            id += (i ? ", " : "") + tuple_text({sorted[i][0], sorted[i][1], sorted[i][2]});
        id += "]";
        std::int64_t x0 = sorted[0][0], x1 = x0, y0 = sorted[0][1], y1 = y0, z0 = sorted[0][2], z1 = z0;
        for (const auto& c : sorted) {
            x0 = std::min(x0, c[0]); x1 = std::max(x1, c[0]);
            y0 = std::min(y0, c[1]); y1 = std::max(y1, c[1]);
            z0 = std::min(z0, c[2]); z1 = std::max(z1, c[2]);
        }
        LadderRegion region{id, x0, z0, y0, y1 + 1, x1 + 1, z1 + 1, std::move(volumes)};
        regions.push_back(std::move(region));
    }
    return regions;
}

std::vector<std::array<Num, 4>> region_rectangles(const LadderRegion& region, double y) {
    return rectangles(region, y);
}

bool region_contains(const LadderRegion& region, const std::array<Num, 3>& position) {
    const double x = position[0].value, z = position[2].value;
    for (const auto& b : rectangles(region, position[1].value))
        if (b[0].value <= x && x < b[1].value && b[2].value <= z && z < b[3].value) return true;
    return false;
}

std::array<Num, 2> region_axis(const LadderRegion& region, Axis axis) {
    const auto [lo, hi] = axis_range(region, axis);
    return {lo, hi};
}

std::vector<ClimbWall> climb_walls(const LadderRegion& region, const std::vector<Box>& solids) {
    std::vector<ClimbWall> walls;  // in first-seen order of (axis, direction, plane)
    const double max_y = static_cast<double>(region.max_y), min_y = static_cast<double>(region.min_y);
    for (std::size_t index = 0; index < solids.size(); ++index) {
        const Box& box = solids[index];
        if (box[1].value >= max_y + kBodyHeight || box[4].value <= min_y) continue;
        for (const auto& [named_axis, a, tangent] : {std::tuple<Axis, int, int>{Axis::x, 0, 2}, {Axis::z, 2, 0}}) {
            Axis axis = named_axis;
            const Num c = whole(axis == Axis::x ? region.x : region.z);
            const Num cell_tangent = whole(axis == Axis::x ? region.z : region.x);
            const Num tangent_hi = axis_range(region, axis == Axis::x ? Axis::z : Axis::x).second;
            if (box[tangent].value >= tangent_hi.value + kHalfWidth ||
                box[tangent + 3].value <= cell_tangent.value - kHalfWidth)
                continue;
            for (std::int64_t direction : {-1, 1}) {
                const Num plane = direction > 0 ? sub(box[a], flt(kHalfWidth)) : add(box[a + 3], flt(kHalfWidth));
                if (c.value <= plane.value && plane.value < axis_range(region, axis).second.value) {
                    auto found = std::find_if(walls.begin(), walls.end(), [&](const ClimbWall& w) {
                        return w.axis == axis && w.direction == direction && w.plane.value == plane.value;
                    });
                    if (found == walls.end()) {
                        walls.push_back({std::nullopt, axis, direction, plane, {}});
                        found = walls.end() - 1;
                    }
                    found->parts.push_back({static_cast<std::int64_t>(index), box});
                }
            }
        }
    }
    return walls;
}

std::vector<ClimbWall> movement_contexts(const LadderRegion& region, const std::vector<Box>& solids,
                                         bool include_fall) {
    std::vector<ClimbWall> contexts = climb_walls(region, solids);
    if (include_fall) {
        const auto [lo, hi] = axis_range(region, Axis::x);
        contexts.push_back({ClimbWallMode::fall_only, Axis::x, 1, flt(add(lo, hi).value / 2), {}});
    }
    return contexts;
}

std::vector<LadderFace> entry_channels(const LadderRegion& region, const ClimbWall& wall) {
    std::vector<LadderFace> result;
    auto channel = [&](LadderEntryFamily family, Axis axis, std::int64_t direction) {
        const auto [lo, hi] = axis_range(region, axis);
        const std::string name =
            std::string(codec::enum_name(family)) + ":" + std::string(codec::enum_name(axis)) + ":" +
            std::to_string(direction);
        result.push_back({family, name, axis, direction, direction > 0 ? hi : lo});
    };
    if (wall.mode == ClimbWallMode::fall_only) {
        for (Axis axis : {Axis::x, Axis::z})
            for (std::int64_t direction : {-1, 1}) channel(LadderEntryFamily::side, axis, direction);
        return result;
    }
    const Axis side = wall.axis == Axis::x ? Axis::z : Axis::x;
    channel(LadderEntryFamily::front, wall.axis, -wall.direction);
    channel(LadderEntryFamily::side, side, -1);
    channel(LadderEntryFamily::side, side, 1);
    return result;
}

ConstraintRow face_outside_row(const LadderFace& face, std::int64_t state, const std::string& name) {
    return {face.direction > 0 ? Comparison::greater_equal : Comparison::less_equal, coordinate_mode(face.axis), name,
            add(face.plane, mul(whole(face.direction), flt(kSolverMargin))), state};
}

ScheduleConstraints schedule_constraints(const LadderSchedule& schedule, const LadderRegion& region,
                                         const ClimbWall& wall, const LadderFace& entry_face,
                                         const std::optional<LadderFace>& exit_face, std::int64_t start) {
    const Num margin = flt(kSolverMargin);
    ScheduleConstraints out;
    const std::vector<Num>& ys = schedule.trace.position;
    const std::vector<bool>& ladder = schedule.ladder_ticks;
    const std::int64_t first_state = schedule.constraint_start.value_or(0);
    const std::int64_t end_state = schedule.constraint_end.value_or(static_cast<std::int64_t>(ys.size()));
    auto row = [&](Axis axis, std::int64_t t1, Comparison cmp, const Num& rhs, const char* name) {
        out.rows.push_back({cmp, coordinate_mode(axis), name, rhs, t1});
    };
    auto touches = [](const WallPart& part, double y) {
        return y < part.box[4].value && y + kBodyHeight > part.box[1].value;
    };
    const std::size_t pairs = std::min(ys.size(), ladder.size());
    // The chosen corridor of `choices` at `index` (0 when none is chosen), checked against the `count` there are.
    const auto chosen = [](const std::optional<OrderedMap<std::int64_t>>& choices, std::size_t index,
                           std::size_t count, const char* message) {
        const std::int64_t* found = choices ? choices->find(std::to_string(index)) : nullptr;
        const std::int64_t choice = found ? *found : 0;
        if (choice < 0 || choice >= static_cast<std::int64_t>(count)) fail(message);
        return static_cast<std::size_t>(choice);
    };
    for (std::size_t state = 0; state < pairs; ++state) {
        const auto s = static_cast<std::int64_t>(state);
        if (s < first_state || s >= end_state) continue;
        const Num y = ys[state];
        const std::int64_t at_state = start + s;
        if (ladder[state]) {
            const auto rects = rectangles(region, y.value);
            if (rects.empty()) fail("Ladder occupancy has no cells at this height");
            const auto& b =
                rects[chosen(schedule.corridor_choices, state, rects.size(), "Invalid exact ladder corridor choice")];
            for (const auto& [axis, lo, hi] : {std::tuple<Axis, Num, Num>{Axis::x, b[0], b[1]},
                                               std::tuple<Axis, Num, Num>{Axis::z, b[2], b[3]}}) {
                row(axis, at_state, Comparison::greater_equal, add(lo, margin), "ladder:inside");
                row(axis, at_state, Comparison::less_equal, sub(hi, margin), "ladder:inside");
            }
        } else if (s < schedule.entry_state) {
            out.rows.push_back(face_outside_row(entry_face, at_state, "ladder:before_entry"));
        } else if (static_cast<double>(region.min_y) <= y.value && y.value < static_cast<double>(region.max_y) &&
                   exit_face) {
            out.rows.push_back(face_outside_row(*exit_face, at_state, "ladder:after_exit"));
        }
        if (std::any_of(wall.parts.begin(), wall.parts.end(), [&](const WallPart& p) { return touches(p, y.value); }))
            row(wall.axis, at_state, wall.direction > 0 ? Comparison::less_equal : Comparison::greater_equal,
                wall.plane, "ladder:wall_avoid");
    }
    const std::vector<bool>& hits = schedule.hit;
    for (std::size_t tick = 0; tick < hits.size(); ++tick) {
        if (!hits[tick]) continue;
        const Num y = ys.at(tick + 1);
        std::vector<const Box*> touching;
        for (const WallPart& part : wall.parts)
            if (touches(part, y.value)) touching.push_back(&part.box);
        if (touching.empty()) fail("Selected climb has no finite wall at its Y stage");
        const std::int64_t axis = wall.axis == Axis::x ? 0 : 1;
        const std::int64_t state = start + static_cast<std::int64_t>(tick) + 1;
        out.contacts.push_back({state, axis, wall.plane, whole(wall.direction)});
        const Axis tangent = axis == 0 ? Axis::z : Axis::x;
        const int a = axis == 0 ? 2 : 0;
        const std::int64_t stage = axis == 0 ? static_cast<std::int64_t>(tick) : static_cast<std::int64_t>(tick) + 1;
        std::stable_sort(touching.begin(), touching.end(),
                         [&](const Box* x, const Box* y2) { return (*x)[a].value < (*y2)[a].value; });
        struct Corridor {
            Num lo, hi;
            std::vector<Box> boxes;
        };
        std::vector<Corridor> corridors;
        for (const Box* box : touching) {
            const Num lo = sub((*box)[a], flt(kHalfWidth)), hi = add((*box)[a + 3], flt(kHalfWidth));
            if (!corridors.empty() && lo.value < corridors.back().hi.value) {
                if (hi.value > corridors.back().hi.value) corridors.back().hi = hi;  // max(prior, hi)
                corridors.back().boxes.push_back(*box);
            } else {
                corridors.push_back({lo, hi, {*box}});
            }
        }
        const Corridor& corridor =
            corridors[chosen(schedule.face_corridor_choices, tick, corridors.size(), "Invalid finite wall corridor")];
        SceneContact& scene = out.scene_contacts.emplace_back();
        scene.state = state;
        scene.axis = axis == 0 ? 0 : 2;
        scene.plane = wall.plane;
        scene.direction = wall.direction;
        scene.boxes = corridor.boxes;
        row(tangent, start + stage, Comparison::greater_equal, add(corridor.lo, margin), "ladder:finite_face");
        row(tangent, start + stage, Comparison::less_equal, sub(corridor.hi, margin), "ladder:finite_face");
    }
    return out;
}

std::vector<LadderFace> exit_faces(const LadderRegion& region, const std::array<Num, 2>& target) {
    std::vector<std::pair<double, LadderFace>> faces;
    for (Axis axis : {Axis::x, Axis::z})
        for (std::int64_t sign : {-1, 1}) {
            const auto [lo, hi] = axis_range(region, axis);
            const Num plane = sign > 0 ? hi : lo;
            const double t = target[axis == Axis::x ? 0 : 1].value;
            const double key = std::abs(t - plane.value) - static_cast<double>(sign) * (t - plane.value);
            faces.emplace_back(key, face(axis, sign, plane));
        }
    std::stable_sort(faces.begin(), faces.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    std::vector<LadderFace> out;
    for (auto& f : faces) out.push_back(std::move(f.second));
    return out;
}

}  // namespace pkc
