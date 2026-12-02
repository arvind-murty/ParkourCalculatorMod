// Route contact events.
#include "pkc/movement/contact_combinations.hpp"

#include <array>
#include <map>
#include <string>
#include <vector>

#include "../schema.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

const double kHalfWidth = f32(0.6) / 2;  // half the player's width
const double kBodyHeight = f32(1.8);     // the player's height
constexpr int kTangentAxes[3][2] = {{1, 2}, {0, 2}, {0, 1}};  // each axis's two tangent axes

int axis_index(Axis axis) { return axis == Axis::x ? 0 : axis == Axis::y ? 1 : 2; }

}  // namespace

Region expanded_face(const Box& box, int axis, const Num& clearance) {
    Num half = flt(kHalfWidth);
    std::array<Num, 6> expanded = {sub(box[0], half), sub(box[1], flt(kBodyHeight)), sub(box[2], half),
                                   add(box[3], half), box[4], add(box[5], half)};
    int u = kTangentAxes[axis][0], v = kTangentAxes[axis][1];
    Num shrink_u = u == 1 ? whole(0) : clearance, shrink_v = v == 1 ? whole(0) : clearance;
    return {add(expanded[u], shrink_u), add(expanded[v], shrink_v), sub(expanded[u + 3], shrink_u),
            sub(expanded[v + 3], shrink_v)};
}

std::vector<ContactEvent> merge_contact_events(std::vector<ContactEvent> events) {
    const auto surface = [](const ContactEvent& e) { return e.surface ? e.surface->value : std::nullopt; };
    const auto plane = [](const ContactEvent& e) { return e.plane ? std::optional(e.plane->value) : std::nullopt; };
    std::map<std::pair<std::int64_t, Axis>, std::size_t> merged;
    for (std::size_t i = 0; i < events.size(); ++i) {
        auto [found, inserted] = merged.try_emplace({events[i].offset, events[i].axis}, i);
        if (inserted) continue;
        const ContactEvent& previous = events[found->second];
        if (plane(previous) != plane(events[i]) || previous.direction != events[i].direction ||
            surface(previous) != surface(events[i]))
            fail("Conflicting contacts on one input axis");
    }
    std::vector<ContactEvent> result;
    result.reserve(merged.size());
    for (const auto& [slot, index] : merged) result.push_back(std::move(events[index]));
    return result;
}

void validate_contact_events(std::vector<ContactEvent>& events, const std::vector<std::int64_t>& airtimes,
                             bool shared_movement) {
    const auto in_range = [](std::int64_t value, const char* name, std::int64_t lower, std::int64_t upper) {
        if (value < lower || value > upper) fail(std::string(name) + " is out of range");
    };
    for (ContactEvent& event : events) {
        if (event.axis != Axis::x && event.axis != Axis::y && event.axis != Axis::z) fail("A contact event requires an X/Y/Z face");
        if (!event.leg) fail("contact leg is out of range");
        in_range(*event.leg, "contact leg", 0, static_cast<std::int64_t>(airtimes.size()) - 1);
        const std::int64_t duration = airtimes[static_cast<std::size_t>(*event.leg)];
        in_range(event.offset, "contact input", 0, duration - 1);
        if (event.direction != -1 && event.direction != 1) fail("Contact direction must be -1 or 1");
        const int axis = axis_index(event.axis);
        if (event.box) {
            event.boxes = std::vector<Box>{*event.box};
            event.surface = Nullable<std::string>{};
            event.regions = std::vector<Region>{expanded_face(*event.box, axis, flt(kSolverMargin))};
            event.box.reset();
        }
        if (!event.boxes || event.boxes->empty()) fail("A contact needs its actual finite collision boxes");
        const double width = axis == 1 ? kBodyHeight : kHalfWidth;
        for (const Box& b : *event.boxes) {
            for (int a = 0; a < 3; ++a)
                if (b[a].value >= b[a + 3].value) fail("Contact box must have positive volume");
            Num plane = event.direction > 0 ? sub(b[axis], flt(width))
                                            : add(b[axis + 3], axis == 1 ? whole(0) : flt(width));
            if (!event.plane || event.plane->value != plane.value)
                fail("Contact plane must match its actual finite face");
        }
        if (!event.regions || event.regions->empty()) fail("A contact needs at least one finite region");
        for (const Region& r : *event.regions)
            if (r[0].value > r[2].value || r[1].value > r[3].value)
                fail("A contact region must be a finite tangent rectangle");
        if (!event.role) event.role = "contact";
        const std::string& role = *event.role;
        if (role != "contact" && role != "reversal" && role != "climb" && role != "ceiling" && role != "landing" &&
            role != "step")
            fail("Unsupported contact role");
        if (((role == "reversal" || role == "climb") && axis == 1) ||
            ((role == "ceiling" || role == "landing" || role == "step") && axis != 1))
            fail("Contact role does not match its axis");
        if ((role == "ceiling" && event.direction != 1) ||
            ((role == "landing" || role == "step") && event.direction != -1))
            fail("Contact role does not match its direction");
        for (std::int64_t t : event.avoid_offsets.value_or(std::vector<std::int64_t>{}))
            in_range(t, "contact avoidance input", 0, duration);
        for (const auto* rows : {&event.avoid_before, &event.avoid_after}) {
            if (!*rows) continue;
            for (const ConstraintRow& row : **rows) {
                if (row.mode != ConstraintMode::x && row.mode != ConstraintMode::z)
                    fail("Contact avoidance requires positional rows");
                if (!row.t1) fail("avoidance state is out of range");
                in_range(*row.t1, "avoidance state", 0, duration);
            }
        }
    }
    if (!events.empty() && !shared_movement) fail("Contact combinations require shared movement compilation");
    // Events on one input slot (leg, offset, axis) must agree, as merging them would require.
    const auto surface = [](const ContactEvent& e) { return e.surface ? e.surface->value : std::nullopt; };
    for (std::size_t i = 0; i < events.size(); ++i)
        for (std::size_t j = 0; j < i; ++j) {
            const ContactEvent &a = events[j], &b = events[i];
            if (a.leg != b.leg || a.offset != b.offset || a.axis != b.axis) continue;
            if (a.plane->value != b.plane->value || a.direction != b.direction || surface(a) != surface(b))
                fail("Conflicting contacts on one input axis");
            break;  // the first event on this slot is the one merged into
        }
}

Region bounding_region(const std::vector<Region>& regions) {
    auto pick = [&](int k, bool smallest) {
        Num best = regions.at(0)[k];
        for (std::size_t i = 1; i < regions.size(); ++i) {
            const Num& candidate = regions[i][k];
            if (smallest ? candidate.value < best.value : candidate.value > best.value) best = candidate;
        }
        return best;
    };
    return {pick(0, true), pick(1, true), pick(2, false), pick(3, false)};
}

namespace {
std::vector<ConstraintRow> finite_rows(int axis, const Region& region, const ConstraintRow& at) {
    std::vector<ConstraintRow> rows;
    for (int k = 0; k < 2; ++k) {
        int a = kTangentAxes[axis][k];
        if (a == 1) continue;
        for (Comparison cmp : {Comparison::greater_equal, Comparison::less_equal}) {
            bool le = cmp == Comparison::less_equal;
            ConstraintRow row = at;
            row.cmp = cmp;
            row.mode = coordinate_mode(static_cast<Axis>(a));
            row.name = "contact:region";
            row.rhs = region.at(k + 2 * le);
            rows.push_back(std::move(row));
        }
    }
    return rows;
}
}  // namespace

std::vector<ConstraintRow> finite_rows(int axis, const Region& region, std::int64_t t1) {
    ConstraintRow at;
    at.t1 = t1;
    return finite_rows(axis, region, at);
}

std::vector<ConstraintRow> finite_rows(int axis, const Region& region, std::int64_t leg, std::int64_t offset) {
    ConstraintRow at;
    at.leg = leg;
    at.offset = offset;
    return finite_rows(axis, region, at);
}

CompiledContacts compile_contact_events(const Route& route, const std::vector<PlanEvent>& events, std::int64_t ticks) {
    CompiledContacts out;
    const Num margin = flt(kSolverMargin);
    for (const ContactEvent& event : route.contact_events) {
        const std::int64_t leg = *event.leg;
        if (leg >= static_cast<std::int64_t>(events.size())) continue;
        if (!events[leg].landing.value) continue;
        const std::int64_t jump = events[leg].jump;
        const std::int64_t tick = jump + event.offset;
        const int axis = axis_index(event.axis);
        const bool step = event.role == "step";
        const Num& plane = *event.plane;
        const std::int64_t direction = event.direction;
        SceneContact& scene = out.scene.emplace_back();
        scene.state = tick + 1;
        scene.axis = axis;
        scene.plane = plane;
        scene.direction = direction;
        scene.boxes = *event.boxes;
        scene.regions = event.regions;
        if (step) scene.step = true;
        if (axis == 1) {
            VerticalContact vertical{tick + 1, direction, plane};
            if (step) vertical.step = true;
            out.vertical.push_back(std::move(vertical));
        } else {
            out.horizontal.push_back({tick + 1, axis / 2, plane, whole(direction)});
        }
        const std::int64_t region_offset = event.offset + (event.axis == Axis::z || (event.axis == Axis::y && step));
        for (auto& row : finite_rows(axis, bounding_region(*event.regions), jump + region_offset))
            out.rows.push_back(std::move(row));
        const Comparison away = direction > 0 ? Comparison::less_equal : Comparison::greater_equal;
        if (axis != 1)
            for (std::int64_t avoid : event.avoid_offsets.value_or(std::vector<std::int64_t>{}))
                out.rows.push_back(ConstraintRow{away, coordinate_mode(event.axis), "contact:avoid", plane, jump + avoid});
        for (const auto* rows : {&event.avoid_before, &event.avoid_after}) {
            if (!*rows) continue;
            for (ConstraintRow row : **rows) {
                *row.t1 += jump;
                row.name = "contact:avoidance";
                out.rows.push_back(std::move(row));
            }
        }
        if (event.role == "reversal" && tick + 2 <= ticks)
            out.rows.push_back(ConstraintRow{away, coordinate_mode(event.axis), "contact:reverse",
                                             sub(plane, mul(whole(direction), margin)), tick + 2});
    }
    return out;
}

FaceOption face_option(const ContactOption& option, const std::vector<Box>& solids) {
    FaceOption out{option.surface, option.plane, option.members, {}, option.regions};
    for (std::int64_t m : option.members) out.boxes.push_back(solids.at(m));
    return out;
}

std::vector<FaceOption> scene_contact_options(const Scene& scene, const SceneGeometry& geometry, int axis,
                                              std::int64_t sign, std::optional<std::vector<std::int64_t>> members) {
    if (!members) {
        members.emplace();
        for (const Support& b : scene.blocks) members->push_back(*b.solid_index);
    }
    const double clearance = kSolverMargin;
    const std::vector<Box>& solids = scene.collision_scene.value().solids;
    std::vector<FaceOption> out;
    for (const ContactOption& option : geometry.contact_options(axis, sign, flt(clearance), *members))
        out.push_back(face_option(option, solids));
    return out;
}

SolidOwners solid_owners(const Scene& scene) {
    SolidOwners result;
    for (const Support& b : scene.blocks) result[*b.solid_index].insert(b.source_block.value_or(b.id));
    return result;
}

std::string face_name(const FaceOption& option, const SolidOwners& owners) {
    std::set<std::string> names;  // byte order is code-point order for UTF-8
    for (auto member : option.members)
        if (auto found = owners.find(member); found != owners.end()) names.insert(found->second.begin(), found->second.end());
    std::string joined;
    for (const auto& name : names) joined += (joined.empty() ? "" : "+") + name;
    return joined;
}

std::set<std::string> face_owners(const std::vector<FaceOption>& top_faces, const SolidOwners& owners,
                                  const std::optional<std::string>& name) {
    if (!name) return {};
    std::set<std::string> found;
    for (const auto& option : top_faces)
        if (face_name(option, owners) == *name)
            for (auto member : option.members)
                if (auto o = owners.find(member); o != owners.end()) found.insert(o->second.begin(), o->second.end());
    if (found.empty()) found.insert(*name);
    return found;
}

}  // namespace pkc
