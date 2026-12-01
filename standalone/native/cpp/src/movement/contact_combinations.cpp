// Route contact events.
#include "pkc/movement/contact_combinations.hpp"

#include <array>
#include <map>
#include <string>
#include <tuple>
#include <vector>

#include "../codec.hpp"
#include "../schema.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

const double kHalfWidth = f32(0.6) / 2;  // half the player's width
const double kBodyHeight = f32(1.8);     // the player's height
constexpr int kTangentAxes[3][2] = {{1, 2}, {0, 2}, {0, 1}};  // each axis's two tangent axes

int axis_index(const std::string& axis) { return axis == "X" ? 0 : axis == "Y" ? 1 : 2; }

Array listed(const Object& event, const char* key) {
    const Value* value = get(event, key);
    return value ? items(*value) : Array{};
}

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

Array merge_contacts(const Array& contacts, bool scene, std::optional<std::int64_t> axis) {
    static const char* kKeys[] = {"plane", "direction", "step", "case", "lowerHeight",
                                  "higherHeight", "clearance", "movementCase"};
    struct Entry {
        Value first;
        std::optional<Object> merged;  // first's fields once a scene union extends them
    };
    // Keyed by (state, axis): the axis is a number (route contacts) or a name (contact events).
    struct KeyLess {
        bool operator()(const std::pair<std::int64_t, Value>& a, const std::pair<std::int64_t, Value>& b) const {
            if (a.first != b.first) return a.first < b.first;
            double x, y;
            if (numeric(a.second, x) && numeric(b.second, y)) return x < y;
            return as_text(a.second) < as_text(b.second);
        }
    };
    std::map<std::pair<std::int64_t, Value>, Entry, KeyLess> merged;
    for (const auto& contact_value : contacts) {
        const auto& contact = fields(contact_value);
        std::pair<std::int64_t, Value> key{as_int(at(contact, "state")), axis ? integer_value(*axis) : at(contact, "axis")};
        auto [found, inserted] = merged.try_emplace(key, Entry{contact_value, std::nullopt});
        if (inserted) continue;
        Entry& entry = found->second;
        const Object& previous = entry.merged ? *entry.merged : fields(entry.first);
        bool conflict = false;
        for (const char* k : kKeys) conflict |= !json_equal(get_or_null(previous, k), get_or_null(contact, k));
        if (!scene) conflict |= !json_equal(get_or_null(previous, "surface"), get_or_null(contact, "surface"));
        if (conflict) fail("Conflicting contacts on one input axis");
        if (scene) {
            if (!entry.merged) entry.merged = fields(entry.first);
            for (const char* field : {"boxes", "regions"}) {
                Array union_values = items(get_or_insert(*entry.merged, field, array({})));
                if (const Value* extra = get(contact, field))
                    for (const auto& v : items(*extra))
                        if (!contains(union_values, v)) union_values.push_back(v);
                put(*entry.merged, field, array(std::move(union_values)));
            }
        }
    }
    Array result;
    result.reserve(merged.size());
    for (auto& [key, entry] : merged) result.push_back(entry.merged ? object(std::move(*entry.merged)) : entry.first);
    return result;
}

std::vector<ContactEvent> merge_contact_events(std::vector<ContactEvent> events) {
    const auto surface = [](const ContactEvent& e) { return e.surface ? e.surface->value : std::nullopt; };
    const auto plane = [](const ContactEvent& e) { return e.plane ? std::optional(e.plane->value) : std::nullopt; };
    std::map<std::pair<std::int64_t, std::string>, std::size_t> merged;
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

void validate_contact_events(Object& route) {
    const Value& listed_events = get_or_insert(route, "contactEvents", array({}));
    if (!is_list(listed_events)) fail("contactEvents must be a list");
    Array events = items(listed_events);
    const Array& airtimes = items(at(route, "airtimes"));
    std::vector<std::tuple<std::int64_t, std::int64_t, std::string>> keys;  // merge key per event
    for (auto& event_value : events) {
        if (!is_object(event_value)) fail("A contact event requires an X/Y/Z face");
        Object event = fields(event_value);
        const auto* axis_text = std::get_if<std::string>(&get_or_null(event, "axis").data);
        if (!axis_text || (*axis_text != "X" && *axis_text != "Y" && *axis_text != "Z"))
            fail("A contact event requires an X/Y/Z face");
        const std::string axis_name = *axis_text;
        std::int64_t leg = integer(get_or_null(event, "leg"), "contact leg", 0, airtimes.size() - 1);
        std::int64_t duration = as_int(airtimes[leg]);
        std::int64_t offset = integer(get_or_null(event, "offset"), "contact input", 0, duration - 1);
        const auto* direction_value = std::get_if<std::int64_t>(&get_or_null(event, "direction").data);
        if (!direction_value || (*direction_value != -1 && *direction_value != 1))
            fail("Contact direction must be -1 or 1");
        const std::int64_t direction = *direction_value;  // copied: the edits below can move the event's fields
        int axis = axis_index(axis_name);
        if (const Value* box = get(event, "box")) {
            Value held = *box;
            erase(event, "box");
            put(event, "boxes", array({held}));
            put(event, "surface", kNull);
            put(event, "regions",
                array({codec::encode(expanded_face(codec::from_value<Box>(held, "box"), axis, flt(kSolverMargin)))}));
        }
        const Value* boxes = get(event, "boxes");
        if (!boxes || !is_list(*boxes) || items(*boxes).empty()) fail("A contact needs its actual finite collision boxes");
        double width = axis == 1 ? kBodyHeight : kHalfWidth;
        for (const auto& box_value : items(*boxes)) {
            if (!is_list(box_value) || items(box_value).size() != 6) fail("A contact needs an actual finite collision box");
            const Array& box = items(box_value);
            std::array<Num, 6> b;
            for (int i = 0; i < 6; ++i) b[i] = number(box[i], "contact box");
            for (int a = 0; a < 3; ++a)
                if (b[a].value >= b[a + 3].value) fail("Contact box must have positive volume");
            Num plane = direction > 0 ? sub(b[axis], flt(width)) : add(b[axis + 3], axis == 1 ? whole(0) : flt(width));
            if (!json_equal(get_or_null(event, "plane"), value(plane))) fail("Contact plane must match its actual finite face");
        }
        const Value* regions = get(event, "regions");
        if (!regions || !is_list(*regions) || items(*regions).empty()) fail("A contact needs at least one finite region");
        for (const auto& region_value : items(*regions)) {
            if (!is_list(region_value) || items(region_value).size() != 4 ||
                num(items(region_value)[0]).value > num(items(region_value)[2]).value ||
                num(items(region_value)[1]).value > num(items(region_value)[3]).value)
                fail("A contact region must be a finite tangent rectangle");
            for (const auto& v : items(region_value)) number(v, "contact region");
        }
        const std::string role = as_text(get_or_insert(event, "role", text("contact")));
        if (role != "contact" && role != "reversal" && role != "climb" && role != "ceiling" && role != "landing" &&
            role != "step")
            fail("Unsupported contact role");
        if (((role == "reversal" || role == "climb") && axis == 1) ||
            ((role == "ceiling" || role == "landing" || role == "step") && axis != 1))
            fail("Contact role does not match its axis");
        if ((role == "ceiling" && direction != 1) || ((role == "landing" || role == "step") && direction != -1))
            fail("Contact role does not match its direction");
        for (const auto& t : listed(event, "avoidOffsets")) integer(t, "contact avoidance input", 0, duration);
        Array rows = listed(event, "avoidBefore");
        for (const auto& row : listed(event, "avoidAfter")) rows.push_back(row);
        for (const auto& row_value : rows) {
            const Object& row = fields(row_value);
            const auto* mode = std::get_if<std::string>(&get_or_null(row, "mode").data);
            const auto* cmp = std::get_if<std::string>(&get_or_null(row, "cmp").data);
            if (!mode || (*mode != "X" && *mode != "Z") || !cmp || (*cmp != "GE" && *cmp != "LE" && *cmp != "EQ"))
                fail("Contact avoidance requires positional rows");
            integer(get_or_null(row, "t1"), "avoidance state", 0, duration);
            number(get_or_null(row, "rhs"), "avoidance boundary");
        }
        keys.emplace_back(offset + 1, leg, axis_name);
        event_value = object(std::move(event));
    }
    if (!events.empty() && !is_truthy(get_or_null(route, "sharedMovement")))
        fail("Contact combinations require shared movement compilation");
    // merge_contacts with axis=(leg, axis): only its conflict check matters.
    static const char* kKeys[] = {"plane", "direction", "step", "case", "lowerHeight",
                                  "higherHeight", "clearance", "movementCase", "surface"};
    for (std::size_t i = 0; i < keys.size(); ++i)
        for (std::size_t j = 0; j < i; ++j)
            if (keys[i] == keys[j]) {
                for (const char* k : kKeys)
                    if (!json_equal(get_or_null(fields(events[j]), k), get_or_null(fields(events[i]), k)))
                        fail("Conflicting contacts on one input axis");
                break;  // the first event with this key is the one merged into
            }
    put(route, "contactEvents", array(std::move(events)));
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
        for (const char* cmp : {"GE", "LE"}) {
            bool le = std::string(cmp) == "LE";
            ConstraintRow row = at;
            row.cmp = cmp;
            row.mode = std::string(1, "XYZ"[a]);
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
    for (const auto& event_value : route.contact_events) {
        const Object& event = fields(event_value);
        std::int64_t leg = as_int(at(event, "leg"));
        if (leg >= static_cast<std::int64_t>(events.size())) continue;
        if (!events[leg].landing.value) continue;
        std::int64_t jump = events[leg].jump;
        std::int64_t offset = as_int(at(event, "offset"));
        std::int64_t tick = jump + offset;
        const std::string& axis_name = as_text(at(event, "axis"));
        int axis = axis_index(axis_name);
        bool step = as_text(at(event, "role")) == "step";
        Object scene = {{"state", integer_value(tick + 1)}, {"axis", integer_value(axis)},
                        {"plane", at(event, "plane")},      {"direction", at(event, "direction")},
                        {"boxes", at(event, "boxes")},      {"regions", at(event, "regions")}};
        if (step) scene.emplace_back("step", boolean(true));
        out.scene.push_back(object(std::move(scene)));
        if (axis == 1) {
            Object vertical = {{"state", integer_value(tick + 1)}, {"plane", at(event, "plane")},
                               {"direction", at(event, "direction")}};
            if (step) vertical.emplace_back("step", boolean(true));
            out.vertical.push_back(object(std::move(vertical)));
        } else {
            out.horizontal.push_back(object({{"state", integer_value(tick + 1)}, {"axis", integer_value(axis / 2)},
                                             {"plane", at(event, "plane")}, {"direction", at(event, "direction")}}));
        }
        std::int64_t region_offset = offset + (axis_name == "Z" || (axis_name == "Y" && step));
        const auto regions = codec::from_value<std::vector<Region>>(at(event, "regions"), "regions");
        for (auto& row : finite_rows(axis, bounding_region(regions), jump + region_offset))
            out.rows.push_back(std::move(row));
        std::int64_t direction = as_int(at(event, "direction"));
        const char* away = direction > 0 ? "LE" : "GE";
        for (const auto& avoid : listed(event, "avoidOffsets"))
            if (axis != 1)
                out.rows.push_back(ConstraintRow{away, axis_name, "contact:avoid", num(at(event, "plane")),
                                                 jump + as_int(avoid)});
        Array avoidance = listed(event, "avoidBefore");
        for (const auto& row : listed(event, "avoidAfter")) avoidance.push_back(row);
        for (ConstraintRow row : constraint_rows_from_value(array(std::move(avoidance)))) {
            *row.t1 += jump;
            row.name = "contact:avoidance";
            out.rows.push_back(std::move(row));
        }
        if (as_text(at(event, "role")) == "reversal" && tick + 2 <= ticks)
            out.rows.push_back(ConstraintRow{away, axis_name, "contact:reverse",
                                             sub(num(at(event, "plane")), mul(whole(direction), margin)), tick + 2});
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
