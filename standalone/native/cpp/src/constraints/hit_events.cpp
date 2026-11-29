// Port of constraints/hit_events.py's route validation and rows.
#include "pkc/constraints/hit_events.hpp"

#include "../schema.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/program.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

Array listed(const Object& object, const char* key) {
    const Value* value = get(object, key);
    return value ? items(*value) : Array{};
}

}  // namespace

void validate_hits(Object& route) {
    const Value& hits = setdefault(route, "hitEvents", array({}));
    if (!is_list(hits)) fail("hitEvents must be a list");
    if (!items(hits).empty())
        throw Unsupported("a route with wall hits is not supported (deprecated; see "
                          "docs/design/ROUTE_EVENT_EVALUATION.md)");
    const Array& airtimes = items(at(route, "airtimes"));
    const Value& ceilings = setdefault(route, "ceilingEvents", array({}));
    if (!is_list(ceilings)) fail("ceilingEvents must be a list of objects");
    for (const auto& c : items(ceilings))
        if (!is_object(c)) fail("ceilingEvents must be a list of objects");
    for (const auto& contact_value : items(ceilings)) {
        const Object& contact = fields(contact_value);
        std::int64_t leg = integer(get_or_null(contact, "leg"), "ceiling leg", 0, airtimes.size() - 1);
        integer(get_or_null(contact, "offset"), "ceiling input offset", 0, as_int(airtimes[leg]) - 2);
        const Value& boxes = get_or_null(contact, "boxes");
        const Value& regions = get_or_null(contact, "regions");
        if (!is_list(boxes) || items(boxes).empty() || !is_list(regions) || items(regions).empty())
            fail("A ceiling needs its member boxes and regions");
        for (const auto& box_value : items(boxes)) {
            if (!is_list(box_value) || items(box_value).size() != 6 ||
                !py_equal(get_or_null(contact, "plane"), value(sub(num(items(box_value)[1]), flt(f32(1.8))))))
                fail("Ceiling plane must match the actual underside");
            const Array& box = items(box_value);
            for (const auto& v : box) number(v, "ceiling box");
            for (int i = 0; i < 3; ++i)
                if (num(box[i]).value >= num(box[i + 3]).value) fail("Invalid ceiling box");
        }
        for (const auto& region : items(regions)) {
            if (!is_list(region) || items(region).size() != 4) fail("A ceiling region must be a finite tangent rectangle");
            for (const auto& v : items(region)) number(v, "ceiling region");
        }
        if (!py_truthy(get_or_null(route, "sharedMovement"))) fail("Selected ceilings require shared movement compilation");
    }
}

CompiledHits compile_hits(const Object& route, const Array& events) {
    CompiledHits out;
    for (const auto& contact_value : listed(route, "ceilingEvents")) {
        const Object& contact = fields(contact_value);
        std::int64_t leg = as_int(at(contact, "leg"));
        if (leg >= static_cast<std::int64_t>(events.size()) || is_null(get_or_null(fields(events[leg]), "landing")))
            continue;
        std::int64_t jump = as_int(at(fields(events[leg]), "jump"));
        std::int64_t tick = jump + as_int(at(contact, "offset"));
        out.scene_contacts.push_back(object({{"state", integer_value(tick + 1)}, {"axis", integer_value(1)},
                                             {"plane", at(contact, "plane")}, {"direction", integer_value(1)},
                                             {"boxes", at(contact, "boxes")}, {"regions", at(contact, "regions")}}));
        for (auto& row : finite_rows(1, items(bounding_region(items(at(contact, "regions")))), {{"t1", integer_value(tick)}}))
            out.rows.push_back(std::move(row));
        for (const auto& choice : listed(contact, "avoidBefore"))
            out.rows.push_back(
                object(with(fields(choice), "t1", integer_value(jump + as_int(at(fields(choice), "t1"))))));
    }
    return out;
}

}  // namespace pkc
