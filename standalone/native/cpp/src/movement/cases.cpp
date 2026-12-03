// Stepping and ceiling case geometry and the contact generators' helpers.
#include "pkc/movement/cases.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <set>
#include <tuple>

#include "../schema.hpp"
#include "pkc/reachability/service.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

const double kHalfWidth = f32(0.6) / 2;  // half the player's width

const Box& solid_of(const GenerationContext& context, const Support& block) {
    return context_scene(context).collision_scene.value().solids.at(block.solid_index.value());
}

std::vector<ContactOption> faces(const GenerationContext& context, const Support& block, Axis axis,
                                 std::int64_t sign) {
    return context_geometry(context).contact_options(axis == Axis::x ? 0 : axis == Axis::y ? 1 : 2, sign, flt(0.),
                                                    {block.solid_index.value()});
}

double height(const GenerationContext& context, const Support& block, double y) {
    const auto box = expanded_box(solid_of(context, block));
    return std::min(std::max(y, box[1].value + 1e-7), box[4].value - 1e-7);
}

std::vector<ConstraintRow> tangent_rows(const Box& box, Axis axis, std::int64_t state) {
    const std::size_t a = axis == Axis::x ? 0 : 2;
    return {ConstraintRow{Comparison::greater_equal, coordinate_mode(axis), "case:finite", add(sub(box[a], flt(kHalfWidth)), flt(kSolverMargin)), state},
            ConstraintRow{Comparison::less_equal, coordinate_mode(axis), "case:finite", sub(add(box[a + 3], flt(kHalfWidth)), flt(kSolverMargin)), state}};
}

Box side_run(const Box& box, const std::vector<Box>& boxes, Axis axis, std::int64_t sign,
             Axis along) {
    const std::size_t s = axis == Axis::x ? 0 : 2, a = along == Axis::x ? 0 : 2;
    auto plane = [&](const Box& b) { return sign > 0 ? b[s + 3].value : b[s].value; };
    Num lo = box[a], hi = box[a + 3];
    for (bool grown = true; grown;) {
        grown = false;
        for (const Box& b : boxes) {
            if (plane(b) == plane(box) && b[a].value <= hi.value && b[a + 3].value >= lo.value &&
                (b[a].value < lo.value || b[a + 3].value > hi.value)) {
                if (b[a].value < lo.value) lo = b[a];  // min()/max() keep the first of equals
                if (b[a + 3].value > hi.value) hi = b[a + 3];
                grown = true;
            }
        }
    }
    Box result = box;
    result[a] = lo;
    result[a + 3] = hi;
    return result;
}

std::vector<ConstraintRow> named_rows(std::vector<ConstraintRow> rows, const std::string& name) {
    for (auto& row : rows) row.name = name;
    return rows;
}

}  // namespace

ConstraintRow outside_row(const Box& box, Axis axis, std::int64_t sign, std::int64_t state,
                          const std::string& name) {
    const std::size_t a = axis == Axis::x ? 0 : 2;
    const Num rhs = sign > 0 ? add(add(box[a + 3], flt(kHalfWidth)), flt(kSolverMargin))
                             : sub(sub(box[a], flt(kHalfWidth)), flt(kSolverMargin));
    return ConstraintRow{sign > 0 ? Comparison::greater_equal : Comparison::less_equal, coordinate_mode(axis), name, rhs, state};
}

bool exposed_side(const GenerationContext& context, const Support& block, Axis axis, std::int64_t sign,
                  double y) {
    y = height(context, block, y);
    const std::size_t lo = axis == Axis::x ? 0 : 1, hi = axis == Axis::x ? 2 : 3;
    for (const ContactOption& option : faces(context, block, axis, sign))
        for (const Rect& r : option.regions)
            if (r[lo].value <= y && y < r[hi].value) return true;
    return false;
}

bool convex_corner(const GenerationContext& context, const Support& block, std::int64_t x_direction,
                   std::int64_t z_escape, double y) {
    const auto box = expanded_box(solid_of(context, block));
    y = height(context, block, y);
    const double x = x_direction > 0 ? box[0].value : box[3].value, z = z_escape > 0 ? box[5].value : box[2].value;
    bool x_side = false, z_side = false;
    for (const ContactOption& o : faces(context, block, Axis::x, -x_direction))
        for (const Rect& r : o.regions)
            x_side = x_side || (r[0].value <= y && y < r[2].value && r[1].value <= z && z <= r[3].value);
    if (!x_side) return false;
    for (const ContactOption& o : faces(context, block, Axis::z, z_escape))
        for (const Rect& r : o.regions)
            z_side = z_side || (r[1].value <= y && y < r[3].value && r[0].value <= x && x <= r[2].value);
    return z_side;
}

std::vector<ConstraintRow> corner_rows(const Box& box, std::int64_t first, std::int64_t second,
                                       std::int64_t x_direction, std::int64_t z_escape,
                                       const std::vector<Box>& boxes_given) {
    const std::vector<Box> boxes = boxes_given.empty() ? std::vector<Box>{box} : boxes_given;
    std::vector<ConstraintRow> result{outside_row(box, Axis::x, -x_direction, first),
                                      outside_row(box, Axis::z, z_escape, second)};
    for (auto& r : tangent_rows(side_run(box, boxes, Axis::x, -x_direction, Axis::z), Axis::z, first)) result.push_back(r);
    ConstraintRow cross = outside_row(box, Axis::x, -x_direction, second);
    cross.cmp = x_direction > 0 ? Comparison::greater_equal : Comparison::less_equal;
    // Flipped from the outside side (face - margin) to the margin past the face.
    cross.rhs = add(cross.rhs, flt(x_direction * 2 * kSolverMargin));
    cross.name = "case:cross_x";
    result.push_back(std::move(cross));
    for (auto& r : tangent_rows(side_run(box, boxes, Axis::z, z_escape, Axis::x), Axis::x, second)) result.push_back(r);
    return result;
}

std::vector<std::pair<std::vector<ConstraintRow>, std::vector<RegionChoice>>> top_choices(
    const GenerationContext& context, const FaceOption& face, const std::string& owner, std::int64_t state,
    const std::string& name, bool jumping) {
    auto option = reachable_option(context, face, state, jumping,
                                   {owner, name == "case:lower_landing" ? "lower landing" : "top"});
    if (!option) return {};
    std::vector<ConstraintRow> rows = named_rows(finite_rows(1, bounding_region(option->regions), state), name);
    std::vector<RegionChoice> choices;
    if (option->regions.size() > 1 && context.region_items) {
        RegionChoice choice{state, owner, option->surface, {}};
        for (const auto& region : option->regions)
            choice.options.push_back(named_rows(finite_rows(1, region, 0, state), name));
        choices.push_back(std::move(choice));
    }
    return {{std::move(rows), std::move(choices)}};
}

std::vector<std::vector<ConstraintRow>> ceiling_clearances(const GenerationContext& context, double feet, double top,
                                                           bool jumping) {
    const Scene& scene = context_scene(context);
    std::map<std::int64_t, const Support*> blocks;  // {solidIndex: block}: the last block of a solid
    for (const Support& b : scene.blocks) blocks[*b.solid_index] = &b;
    const std::vector<Box>& solids = scene.collision_scene.value().solids;
    std::vector<std::vector<ConstraintRow>> choices;
    for (const auto& option : scene_contact_options(scene, context_geometry(context), 1, -1)) {
        const double plane = option.plane.value;
        if (!(feet <= plane && plane < top) || !candidate_option(context, option, CandidateSolids::ceiling_solids))
            continue;
        std::vector<std::string> ids;
        for (std::int64_t i : option.members) ids.push_back(blocks.at(i)->id);
        std::sort(ids.begin(), ids.end());
        std::string owner;
        for (const auto& id : ids) owner += (owner.empty() ? "" : "+") + id;
        const GateLabel label{owner, "take-off ceiling"};
        bool reachable = false;  // the first reachable region stops the queries
        for (const Region& r : option.regions) {
            if (bounds_allowed_many(context, {Box{r[0], whole(0), r[1], r[2], whole(0), r[3]}}, 0, label, jumping,
                                    {MovementPhase::y})[0]) {
                reachable = true;
                break;
            }
        }
        if (!reachable) continue;
        std::vector<ConstraintRow> rows;
        std::set<std::tuple<Axis, std::int64_t, double>> sides;
        for (std::int64_t index : option.members)
            for (Axis axis : {Axis::x, Axis::z})
                for (std::int64_t sign : {-1, 1})
                    if (exposed_side(context, *blocks.at(index), axis, sign, plane)) {
                        ConstraintRow row = outside_row(solids.at(index), axis, sign, 0, "ceiling_clear:" + owner);
                        if (sides.insert({axis, sign, row.rhs.value}).second) rows.push_back(std::move(row));
                    }
        choices.push_back(std::move(rows));
    }
    // The cartesian product of the choices: one row from each ceiling's set, the last ceiling varying fastest.
    std::vector<std::vector<ConstraintRow>> product{{}};
    for (const auto& rows : choices) {
        std::vector<std::vector<ConstraintRow>> next;
        for (const auto& prefix : product)
            for (const auto& row : rows) {
                std::vector<ConstraintRow> extended = prefix;
                extended.push_back(row);
                next.push_back(std::move(extended));
            }
        product = std::move(next);
    }
    return product;
}

std::vector<double> corner_ledges(const GenerationContext& context, const Box& box, std::int64_t x_direction,
                                  std::int64_t z_escape, double feet, const std::vector<Box>& boxes) {
    double lo = -INFINITY, hi = INFINITY;
    std::optional<double> z;
    for (const ConstraintRow& r : corner_rows(box, 0, 1, x_direction, z_escape, boxes)) {
        if (*r.t1 != 1) continue;
        if (r.mode == ConstraintMode::x && r.cmp == Comparison::greater_equal) lo = std::max(lo, r.rhs.value);
        if (r.mode == ConstraintMode::x && r.cmp == Comparison::less_equal) hi = std::min(hi, r.rhs.value);
        if (r.mode == ConstraintMode::z && !z) z = r.rhs.value;
    }
    std::set<double> planes;
    for (const auto& option : context_top_faces(context))
        if (option.plane.value <= feet)
            for (const Region& r : option.regions)
                if (r[0].value <= hi && r[2].value >= lo && r[1].value <= *z && *z <= r[3].value)
                    planes.insert(option.plane.value);
    return {planes.begin(), planes.end()};
}

ContactEvent contact_event(const FaceOption& option, Axis axis, std::int64_t direction,
                           std::int64_t offset, ContactRole role, std::optional<std::string> block_id) {
    ContactEvent event;
    event.leg = 0;
    event.offset = offset;
    event.axis = axis;
    event.direction = direction;
    event.plane = option.plane;
    event.boxes = option.boxes;
    event.surface = Nullable<std::string>{option.surface};
    event.regions = option.regions;
    event.role = role;
    event.block_id = std::move(block_id);
    return event;
}

std::vector<RegionChoice> region_choices(const GenerationContext& context, const ContactEvent& event,
                                         const std::string& owner) {
    const std::vector<Region>& regions = event.regions.value();
    if (regions.size() == 1 || !context.region_items) return {};
    Axis axis = event.axis;
    const std::int64_t offset =
        event.offset + (axis == Axis::z || (axis == Axis::y && event.role == ContactRole::step));
    RegionChoice choice{offset, owner, event.surface.value().value.value(), {}};
    for (const Region& r : regions)
        choice.options.push_back(finite_rows(axis == Axis::x ? 0 : axis == Axis::y ? 1 : 2, r, 0, offset));
    return {std::move(choice)};
}

std::optional<FaceOption> reachable_option(const GenerationContext& context, const FaceOption& option,
                                           std::int64_t tick, bool jumping, const GateLabel& label) {
    FaceOption kept = option;
    kept.regions.clear();
    for (const Region& r : option.regions) {  // each region's reachability, then its O10 check
        if (bounds_allowed_many(context, {Box{r[0], whole(0), r[1], r[2], whole(0), r[3]}}, tick, label, jumping,
                                {MovementPhase::y})[0] &&
            !behind_decision(context, r, tick, jumping, label))
            kept.regions.push_back(r);
    }
    if (kept.regions.empty()) return std::nullopt;
    return kept;
}

}  // namespace pkc
