// Ladder columns, regions and climb constraints. Ids are tuple texts such as "(1, 2, 3)"; columns are integer cells,
// planes come from solids.
#include "pkc/scene/ladders.hpp"

#include <algorithm>
#include <map>
#include <set>
#include <tuple>

#include "../schema.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

const double kHalfWidth = f32(0.6) / 2;
const double kBodyHeight = f32(1.8);

Num n_of(const Value& v) {
    if (auto* i = std::get_if<std::int64_t>(&v.data)) return whole(*i);
    if (auto* d = std::get_if<double>(&v.data)) return flt(*d);
    fail("expected a number");
}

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
    return {tuple_text({x, lo, z}), x, z, lo, hi};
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

std::pair<Num, Num> axis_range(const LadderRegion& region, const std::string& axis) {
    const std::int64_t lo = axis == "X" ? region.x : region.z;
    const std::optional<std::int64_t>& hi = axis == "X" ? region.max_x : region.max_z;
    return {whole(lo), whole(hi ? *hi : lo + 1)};
}

std::vector<std::array<Num, 4>> rectangles(const LadderRegion& region, double y) {
    std::vector<std::array<Num, 4>> out;
    auto visit = [&](const LadderRegion& c) {
        if (!(static_cast<double>(c.min_y) <= y && y < static_cast<double>(c.max_y))) return;
        const auto [x0, x1] = axis_range(c, "X");
        const auto [z0, z1] = axis_range(c, "Z");
        out.push_back({x0, x1, z0, z1});
    };
    if (region.volumes) {
        for (const LadderRegion& v : *region.volumes) visit(v);
    } else {
        visit(region);
    }
    return out;
}

LadderFace face(const std::string& axis, std::int64_t direction, const Num& plane) {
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
        LadderRegion region{id, x0, z0, y0, y1 + 1, x1 + 1, z1 + 1};
        region.volumes = std::move(volumes);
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

std::array<Num, 2> region_axis(const LadderRegion& region, const std::string& axis) {
    const auto [lo, hi] = axis_range(region, axis);
    return {lo, hi};
}

std::vector<ClimbWall> climb_walls(const LadderRegion& region, const std::vector<Box>& solids) {
    std::vector<ClimbWall> walls;  // in first-seen order of (axis, direction, plane)
    const double max_y = static_cast<double>(region.max_y), min_y = static_cast<double>(region.min_y);
    for (std::size_t index = 0; index < solids.size(); ++index) {
        const Box& box = solids[index];
        if (box[1].value >= max_y + kBodyHeight || box[4].value <= min_y) continue;
        for (const auto& [axis, a, tangent] : {std::tuple<std::string, int, int>{"X", 0, 2}, {"Z", 2, 0}}) {
            const Num c = whole(axis == "X" ? region.x : region.z);
            const Num cell_tangent = whole(axis == "X" ? region.z : region.x);
            const Num tangent_hi = axis_range(region, axis == "X" ? "Z" : "X").second;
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
        const auto [lo, hi] = axis_range(region, "X");
        contexts.push_back({"fall_only", "X", 1, flt(add(lo, hi).value / 2), {}});
    }
    return contexts;
}

std::vector<LadderFace> entry_channels(const LadderRegion& region, const ClimbWall& wall) {
    std::vector<LadderFace> result;
    auto channel = [&](const char* family, const std::string& axis, std::int64_t direction) {
        const auto [lo, hi] = axis_range(region, axis);
        result.push_back({family, std::string(family) + ":" + axis + ":" + std::to_string(direction), axis, direction,
                          direction > 0 ? hi : lo});
    };
    if (wall.mode == "fall_only") {
        for (const char* axis : {"X", "Z"})
            for (std::int64_t direction : {-1, 1}) channel("side", axis, direction);
        return result;
    }
    const std::string side = wall.axis == "X" ? "Z" : "X";
    channel("front", wall.axis, -wall.direction);
    channel("side", side, -1);
    channel("side", side, 1);
    return result;
}

ConstraintRow face_outside_row(const LadderFace& face, std::int64_t state, const std::string& name) {
    return {face.direction > 0 ? "GE" : "LE", face.axis, name,
            add(face.plane, mul(whole(face.direction), flt(kSolverMargin))), state};
}

ScheduleConstraints schedule_constraints(const Value& schedule_value, const LadderRegion& region, const ClimbWall& wall,
                                         const LadderFace& entry_face, const std::optional<LadderFace>& exit_face,
                                         std::int64_t start) {
    const Object& schedule = fields(schedule_value);
    const Num margin = flt(kSolverMargin);
    ScheduleConstraints out;
    const Array& ys = items(at(fields(at(schedule, "trace")), "position"));
    const Array& ladder = items(at(schedule, "ladderTicks"));
    const Value* constraint_start = get(schedule, "constraintStart");
    const Value* constraint_end = get(schedule, "constraintEnd");
    const std::int64_t first_state = constraint_start ? as_int(*constraint_start) : 0;
    const std::int64_t end_state = constraint_end ? as_int(*constraint_end) : static_cast<std::int64_t>(ys.size());
    auto row = [&](const std::string& mode, std::int64_t t1, const char* cmp, const Num& rhs, const char* name) {
        out.rows.push_back({cmp, mode, name, rhs, t1});
    };
    auto touches = [](const WallPart& part, double y) {
        return y < part.box[4].value && y + kBodyHeight > part.box[1].value;
    };
    const std::size_t pairs = std::min(ys.size(), ladder.size());
    const Value* corridor_choices = get(schedule, "corridorChoices");
    for (std::size_t state = 0; state < pairs; ++state) {
        const auto s = static_cast<std::int64_t>(state);
        if (s < first_state || s >= end_state) continue;
        const Num y = n_of(ys[state]);
        const std::int64_t at_state = start + s;
        if (is_truthy(ladder[state])) {
            const auto rects = rectangles(region, y.value);
            if (rects.empty()) fail("Ladder occupancy has no cells at this height");
            Value choice = integer_value(0);
            if (corridor_choices)
                if (const Value* c = get(fields(*corridor_choices), std::to_string(state))) choice = *c;
            if (!std::holds_alternative<std::int64_t>(choice.data) || as_int(choice) < 0 ||
                as_int(choice) >= static_cast<std::int64_t>(rects.size()))
                fail("Invalid exact ladder corridor choice");
            const auto& b = rects[as_int(choice)];
            for (const auto& [axis, lo, hi] : {std::tuple<std::string, Num, Num>{"X", b[0], b[1]},
                                               std::tuple<std::string, Num, Num>{"Z", b[2], b[3]}}) {
                row(axis, at_state, "GE", add(lo, margin), "ladder:inside");
                row(axis, at_state, "LE", sub(hi, margin), "ladder:inside");
            }
        } else if (s < as_int(at(schedule, "entryState"))) {
            out.rows.push_back(face_outside_row(entry_face, at_state, "ladder:before_entry"));
        } else if (static_cast<double>(region.min_y) <= y.value && y.value < static_cast<double>(region.max_y) &&
                   exit_face) {
            out.rows.push_back(face_outside_row(*exit_face, at_state, "ladder:after_exit"));
        }
        if (std::any_of(wall.parts.begin(), wall.parts.end(), [&](const WallPart& p) { return touches(p, y.value); }))
            row(wall.axis, at_state, wall.direction > 0 ? "LE" : "GE", wall.plane, "ladder:wall_avoid");
    }
    const Array& hits = items(at(schedule, "hit"));
    const Value* face_choices = get(schedule, "faceCorridorChoices");
    for (std::size_t tick = 0; tick < hits.size(); ++tick) {
        if (!is_truthy(hits[tick])) continue;
        const Num y = n_of(ys.at(tick + 1));
        std::vector<const Box*> touching;
        for (const WallPart& part : wall.parts)
            if (touches(part, y.value)) touching.push_back(&part.box);
        if (touching.empty()) fail("Selected climb has no finite wall at its Y stage");
        const std::int64_t axis = wall.axis == "X" ? 0 : 1;
        const std::int64_t state = start + static_cast<std::int64_t>(tick) + 1;
        out.contacts.push_back({state, axis, wall.plane, whole(wall.direction)});
        const std::string tangent = axis == 0 ? "Z" : "X";
        const int a = axis == 0 ? 2 : 0;
        const std::int64_t stage = axis == 0 ? static_cast<std::int64_t>(tick) : static_cast<std::int64_t>(tick) + 1;
        std::stable_sort(touching.begin(), touching.end(),
                         [&](const Box* x, const Box* y2) { return (*x)[a].value < (*y2)[a].value; });
        struct Corridor {
            Num lo, hi;
            Array boxes;
        };
        std::vector<Corridor> corridors;
        for (const Box* box : touching) {
            const Num lo = sub((*box)[a], flt(kHalfWidth)), hi = add((*box)[a + 3], flt(kHalfWidth));
            Array listed;
            for (const Num& v : *box) listed.push_back(value(v));
            if (!corridors.empty() && lo.value < corridors.back().hi.value) {
                if (hi.value > corridors.back().hi.value) corridors.back().hi = hi;  // max(prior, hi)
                corridors.back().boxes.push_back(array(std::move(listed)));
            } else {
                corridors.push_back({lo, hi, {array(std::move(listed))}});
            }
        }
        Value choice = integer_value(0);
        if (face_choices)
            if (const Value* c = get(fields(*face_choices), std::to_string(tick))) choice = *c;
        if (!std::holds_alternative<std::int64_t>(choice.data) || as_int(choice) < 0 ||
            as_int(choice) >= static_cast<std::int64_t>(corridors.size()))
            fail("Invalid finite wall corridor");
        const Corridor& chosen = corridors[as_int(choice)];
        out.scene_contacts.push_back(object({{"state", integer_value(state)},
                                             {"axis", integer_value(axis == 0 ? 0 : 2)},
                                             {"plane", value(wall.plane)},
                                             {"direction", integer_value(wall.direction)},
                                             {"boxes", array(chosen.boxes)}}));
        row(tangent, start + stage, "GE", add(chosen.lo, margin), "ladder:finite_face");
        row(tangent, start + stage, "LE", sub(chosen.hi, margin), "ladder:finite_face");
    }
    return out;
}

std::vector<LadderFace> exit_faces(const LadderRegion& region, const std::array<Num, 2>& target) {
    std::vector<std::pair<double, LadderFace>> faces;
    for (const char* axis : {"X", "Z"})
        for (std::int64_t sign : {-1, 1}) {
            const auto [lo, hi] = axis_range(region, axis);
            const Num plane = sign > 0 ? hi : lo;
            const double t = target[std::string(axis) == "X" ? 0 : 1].value;
            const double key = std::abs(t - plane.value) - static_cast<double>(sign) * (t - plane.value);
            faces.emplace_back(key, face(axis, sign, plane));
        }
    std::stable_sort(faces.begin(), faces.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    std::vector<LadderFace> out;
    for (auto& f : faces) out.push_back(std::move(f.second));
    return out;
}

}  // namespace pkc
