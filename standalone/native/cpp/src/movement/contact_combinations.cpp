// Route contact events.
#include "pkc/movement/contact_combinations.hpp"

#include <array>
#include <map>
#include <string>
#include <vector>

#include "../schema.hpp"
#include "pkc/heuristics/stepping.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

const double kHalfWidth = f32(0.6) / 2;  // half the player's width
const double kBodyHeight = f32(1.8);     // the player's height
constexpr int kTangentAxes[3][2] = {{1, 2}, {0, 2}, {0, 1}};  // each axis's two tangent axes

int axis_index(Axis axis) { return axis == Axis::x ? 0 : axis == Axis::y ? 1 : 2; }

}  // namespace

Region expanded_face(const Box& box, int axis, double clearance) {
    double half = kHalfWidth;
    std::array<double, 6> expanded = {box[0] - half, box[1] - kBodyHeight, box[2] - half,
                                   box[3] + half, box[4], box[5] + half};
    int u = kTangentAxes[axis][0], v = kTangentAxes[axis][1];
    double shrink_u = u == 1 ? 0. : clearance, shrink_v = v == 1 ? 0. : clearance;
    return {expanded[u] + shrink_u, expanded[v] + shrink_v, expanded[u + 3] - shrink_u,
            expanded[v + 3] - shrink_v};
}

std::vector<ContactEvent> merge_contact_events(std::vector<ContactEvent> events) {
    const auto plane = [](const ContactEvent& e) { return e.plane ? std::optional(*e.plane) : std::nullopt; };
    std::map<std::pair<std::int64_t, Axis>, std::size_t> merged;
    for (std::size_t i = 0; i < events.size(); ++i) {
        auto [found, inserted] = merged.try_emplace({events[i].offset, events[i].axis}, i);
        if (inserted) continue;
        const ContactEvent& previous = events[found->second];
        if (plane(previous) != plane(events[i]) || previous.direction != events[i].direction ||
            previous.face != events[i].face)
            fail("Conflicting contacts on one input axis");
    }
    std::vector<ContactEvent> result;
    result.reserve(merged.size());
    for (const auto& [slot, index] : merged) result.push_back(std::move(events[index]));
    return result;
}

void validate_contact_events(std::vector<ContactEvent>& events, std::int64_t duration, bool shared_movement) {
    const auto in_range = [](std::int64_t value, const char* name, std::int64_t lower, std::int64_t upper) {
        if (value < lower || value > upper) fail(std::string(name) + " is out of range");
    };
    for (ContactEvent& event : events) {
        if (event.axis != Axis::x && event.axis != Axis::y && event.axis != Axis::z) fail("A contact event requires an X/Y/Z face");
        in_range(event.offset, "contact input", 0, duration - 1);
        if (event.direction != -1 && event.direction != 1) fail("Contact direction must be -1 or 1");
        const int axis = axis_index(event.axis);
        if (event.box) {
            event.boxes = std::vector<Box>{*event.box};
            event.regions = std::vector<Region>{expanded_face(*event.box, axis, kSolverMargin)};
            event.box.reset();
        }
        if (!event.face && (!event.boxes || event.boxes->empty()))
            fail("A contact needs its face or its actual finite collision boxes");
        const double width = axis == 1 ? kBodyHeight : kHalfWidth;
        for (const Box& b : event.boxes.value_or(std::vector<Box>{})) {
            for (int a = 0; a < 3; ++a)
                if (b[a] >= b[a + 3]) fail("Contact box must have positive volume");
            double plane = event.direction > 0 ? b[axis] - width
                                            : b[axis + 3] + (axis == 1 ? 0. : width);
            if (!event.plane || *event.plane != plane)
                fail("Contact plane must match its actual finite face");
        }
        // A contact without a face of the table (its boxes only) needs its regions; a face's are its program's rows.
        if (!event.face && (!event.regions || event.regions->empty())) fail("A contact needs at least one finite region");
        for (const Region& r : event.regions.value_or(std::vector<Region>{}))
            if (r[0] > r[2] || r[1] > r[3])
                fail("A contact region must be a finite tangent rectangle");
        if (!event.role) event.role = ContactRole::contact;
        const ContactRole role = *event.role;
        if (((role == ContactRole::reversal || role == ContactRole::climb) && axis == 1) ||
            ((role == ContactRole::ceiling || role == ContactRole::landing || role == ContactRole::step) && axis != 1))
            fail("Contact role does not match its axis");
        if ((role == ContactRole::ceiling && event.direction != 1) ||
            ((role == ContactRole::landing || role == ContactRole::step) && event.direction != -1))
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
    // Events on one input slot (offset, axis) must agree, as merging them would require.
    for (std::size_t i = 0; i < events.size(); ++i)
        for (std::size_t j = 0; j < i; ++j) {
            const ContactEvent &a = events[j], &b = events[i];
            if (a.offset != b.offset || a.axis != b.axis) continue;
            if (*a.plane != *b.plane || a.direction != b.direction || a.face != b.face)
                fail("Conflicting contacts on one input axis");
            break;  // the first event on this slot is the one merged into
        }
}

Region bounding_region(const std::vector<Region>& regions) {
    auto pick = [&](int k, bool smallest) {
        double best = regions.at(0)[k];
        for (std::size_t i = 1; i < regions.size(); ++i) {
            double candidate = regions[i][k];
            if (smallest ? candidate < best : candidate > best) best = candidate;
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
            row.name = kContactRows;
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

std::int64_t contact_region_offset(const ContactEvent& event) {
    const bool step = event.role == ContactRole::step;
    return event.offset + (event.axis == Axis::z || (event.axis == Axis::y && step));
}

std::vector<ConstraintRow> contact_region_rows(const ContactEvent& event) {
    if (!event.regions) return {};
    return finite_rows(axis_index(event.axis), bounding_region(*event.regions), contact_region_offset(event));
}

std::optional<Region> named_rectangle(const std::vector<ConstraintRow>& rows, std::int64_t state,
                                      const std::string& name) {
    std::vector<ConstraintRow> held;
    for (const ConstraintRow& r : rows)
        if (r.name == name && r.t1 == state && (!r.t2 || *r.t2 == state) && r.mode != ConstraintMode::y)
            held.push_back(r);
    if (held.empty()) return std::nullopt;
    return rows_region(held);
}

std::optional<Region> contact_rectangle(const std::vector<ConstraintRow>& rows, const std::vector<CaseEvent>& cases,
                                        const ContactEvent& event) {
    const std::int64_t state = contact_region_offset(event);
    if (std::optional<Region> own = named_rectangle(rows, state, kContactRows)) return own;
    for (const CaseEvent& c : cases) {
        const Stepping s = stepping(c);
        if (s.after == After::top && s.face == event.face && s.state == state)
            return named_rectangle(rows, state, region_rows(After::top));
    }
    return std::nullopt;
}

CompiledContacts compile_contact_events(const Route& route) {
    CompiledContacts out;
    const double margin = kSolverMargin;
    const std::int64_t ticks = route.profile.profile.duration;
    for (const ContactEvent& event : route.profile.profile.contact_events) {
        const std::int64_t tick = event.offset;
        const int axis = axis_index(event.axis);
        const bool step = event.role == ContactRole::step;
        double plane = *event.plane;
        const std::int64_t direction = event.direction;
        SceneContact& scene = out.scene.emplace_back();
        scene.state = tick + 1;
        scene.axis = axis;
        scene.plane = plane;
        scene.direction = direction;
        scene.face = event.face;
        scene.boxes = event.boxes;  // ladder geometry
        scene.regions = event.regions;
        if (step) scene.step = true;
        if (axis == 1) {
            VerticalContact vertical{tick + 1, direction, plane};
            if (step) vertical.step = true;
            out.vertical.push_back(std::move(vertical));
        } else {
            out.horizontal.push_back({tick + 1, axis / 2, plane, static_cast<double>(direction), event.past, event.most});
        }
        // A generated contact's rectangle rows are its program's own: this compiles only ladder and authored regions.
        for (auto& row : contact_region_rows(event)) out.rows.push_back(std::move(row));
        const Comparison away = direction > 0 ? Comparison::less_equal : Comparison::greater_equal;
        if (axis != 1)
            for (std::int64_t avoid : event.avoid_offsets.value_or(std::vector<std::int64_t>{}))
                out.rows.push_back(ConstraintRow{away, coordinate_mode(event.axis), "contact:avoid", plane, avoid});
        for (const auto* rows : {&event.avoid_before, &event.avoid_after}) {
            if (!*rows) continue;
            for (ConstraintRow row : **rows) {
                row.name = "contact:avoidance";
                out.rows.push_back(std::move(row));
            }
        }
        if (event.role == ContactRole::reversal && tick + 2 <= ticks)
            out.rows.push_back(ConstraintRow{away, coordinate_mode(event.axis), "contact:reverse",
                                             plane - static_cast<double>(direction) * margin, tick + 2});
    }
    return out;
}

}  // namespace pkc
