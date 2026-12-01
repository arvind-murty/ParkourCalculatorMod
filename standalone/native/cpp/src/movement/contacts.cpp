#include "pkc/movement/contacts.hpp"

#include <algorithm>
#include <deque>
#include <map>
#include <set>

#include "../program_records.hpp"
#include "../codec.hpp"
#include "../schema.hpp"
#include "pkc/canonical.hpp"
#include "pkc/movement/contact_profiles.hpp"
#include "pkc/movement/ladder/ceiling.hpp"
#include "pkc/movement/ladder/schedules.hpp"
#include "pkc/movement/units.hpp"
#include "pkc/movement/vertical_profiles.hpp"
#include "pkc/vertical.hpp"

namespace pkc {
namespace {

// A canonical text of a value inside a tuple key: numbers by value (1 == 1.0).
void key_text(std::string& out, const Value& value) {
    if (const auto* integer = std::get_if<std::int64_t>(&value.data)) {
        out += float_text(static_cast<double>(*integer));
    } else if (const auto* real_value = std::get_if<double>(&value.data)) {
        out += float_text(*real_value);
    } else if (is_list(value)) {
        out += '[';
        for (const Value& v : items(value)) {
            key_text(out, v);
            out += ',';
        }
        out += ']';
    } else {
        out += dumps(value, true, true);
    }
}

Array without_state(const Array& events) {  // each event without its state key
    Array out;
    for (const Value& e : events) {
        Object event;
        for (const auto& [key, value] : fields(e))
            if (key != "state") event.emplace_back(key, value);
        out.push_back(object(std::move(event)));
    }
    return out;
}

Array stated(const Array& events) {  // each event with state = offset + 1
    Array out;
    for (const Value& e : events) out.push_back(object(with(fields(e), "state", integer_value(as_int(at(fields(e), "offset")) + 1))));
    return out;
}

Array joined(const Array& a, const Array& b) {
    Array out = a;
    out.insert(out.end(), b.begin(), b.end());
    return out;
}

// {signature(v): v for v in values}.values(): first position, last value.
Array unique_by(const Array& values, const std::function<std::string(const Value&)>& signature) {
    std::map<std::string, std::size_t> index;
    Array out;
    for (const Value& v : values) {
        const std::string key = signature(v);
        auto found = index.find(key);
        if (found == index.end()) {
            index.emplace(key, out.size());
            out.push_back(v);
        } else {
            out[found->second] = v;
        }
    }
    return out;
}

// The sum of binomial coefficients C(n, k) for k up to `largest`, saturated once past `cap` (only `<= cap` is read).
std::int64_t combinations_up_to(std::int64_t n, std::int64_t largest, std::int64_t cap) {
    long double total = 0;
    for (std::int64_t k = 1; k <= largest; ++k) {
        long double c = 1;
        for (std::int64_t i = 0; i < k; ++i) c = c * static_cast<long double>(n - i) / static_cast<long double>(i + 1);
        total += c;
        if (total > static_cast<long double>(cap)) return cap + 1;
    }
    return static_cast<std::int64_t>(total + 0.5L);
}

}  // namespace

std::string contact_signature(const Array& events) {
    std::vector<std::string> parts;
    for (const Value& e : events) {
        const Object& event = fields(e);
        const Value* role = get(event, "role");
        const Value* step = get(event, "step");
        std::string part;
        key_text(part, array({at(event, "offset"), at(event, "axis"), at(event, "direction"), at(event, "plane"),
                              at(event, "boxes"), get_or_null(event, "surface"), at(event, "regions"),
                              role ? *role : text("contact"), step ? *step : boolean(false)}));
        parts.push_back(std::move(part));
    }
    std::sort(parts.begin(), parts.end());
    std::string out;
    for (const std::string& part : parts) out += part + ';';
    return out;
}

Array interleave_families(const Array& values, const std::function<std::string(const Value&)>& key,
                          const std::function<std::string(const Value&)>& within) {
    std::vector<std::string> order;
    std::map<std::string, Array> families;
    for (const Value& v : values) {
        const std::string k = key(v);
        auto found = families.find(k);
        if (found == families.end()) {
            order.push_back(k);
            families.emplace(k, Array{v});
        } else {
            found->second.push_back(v);
        }
    }
    std::deque<std::pair<Array, std::size_t>> active;
    for (const std::string& k : order) active.emplace_back(within ? interleave_families(families[k], within) : families[k], 0);
    Array out;
    while (!active.empty()) {
        auto family = std::move(active.front());
        active.pop_front();
        if (family.second >= family.first.size()) continue;
        out.push_back(family.first[family.second++]);
        active.push_back(std::move(family));
    }
    return out;
}

Value contact_variants(const Array& solids, std::int64_t horizon, const Array& schedules, std::int64_t start,
                       std::optional<std::int64_t> end_value, const Array& existing, std::int64_t max_variants,
                       std::int64_t max_events, const ContactStops& stops) {
    integer(integer_value(horizon), "contact horizon", 1, 200);
    integer(integer_value(start), "contact start", 0, horizon - 1);
    const std::int64_t end = integer(integer_value(end_value ? *end_value : horizon), "contact end", start + 1, horizon);
    integer(integer_value(max_variants), "contact variants", 0, 256);
    integer(integer_value(max_events), "combined contact events", 1, 200);
    if (!max_variants)
        return object({{"variants", array({})}, {"attempted", integer_value(0)}, {"termination", text("disabled")},
                       {"complete", boolean(false)}});
    const bool cancelled_now = stops.cancelled && stops.cancelled();
    if ((stops.deadline_passed && stops.deadline_passed()) || cancelled_now)
        return object({{"variants", array({})}, {"attempted", integer_value(0)},
                       {"termination", text(cancelled_now ? "cancelled" : "deadline")}, {"complete", boolean(false)}});
    const std::vector<FaceOption> options = ceiling_options(solids);
    Array predictions;
    for (const Value& s : schedules) {
        const Object& seed = fields(s);
        const std::int64_t ticks = as_int(at(seed, "ticks"));
        const Trace trace = codec::from_value<Trace>(at(seed, "trace"), "trace");
        const std::vector<bool> ladder = codec::from_value<std::vector<bool>>(at(seed, "ladderTicks"), "ladderTicks");
        const std::vector<MovementUnit> phases =
            get(seed, "entryState") ? ladder_units(codec::from_value<LadderSchedule>(s, "schedule"), std::nullopt)
                                    : std::vector<MovementUnit>{};
        for (const FaceOption& option : options) {
            if (stops.box_allowed && std::none_of(option.boxes.begin(), option.boxes.end(),
                                                  [&](const Box& box) { return stops.box_allowed(box); }))
                continue;
            for (const std::vector<ContactEvent>& p :
                 predict_ceiling_sequences(ticks, trace, ladder, phases, option, start, end))
                predictions.push_back(codec::encode(p));
        }
    }
    Array opportunities;
    for (const Value& e : contact_opportunities(solids, horizon, std::nullopt, false, true)) {
        const std::int64_t offset = as_int(at(fields(e), "offset"));
        if (start <= offset && offset < end) opportunities.push_back(e);
    }
    for (const Value& e : ceiling_opportunities(solids, horizon)) {
        const std::int64_t offset = as_int(at(fields(e), "offset"));
        if (start <= offset && offset < end) opportunities.push_back(e);
    }
    if (stops.box_allowed) {
        Array allowed;
        for (const Value& e : opportunities) {
            const Array& boxes = items(at(fields(e), "boxes"));
            if (std::any_of(boxes.begin(), boxes.end(), [&](const Value& box) {
                    return stops.box_allowed(codec::from_value<Box>(box, "box"));
                }))
                allowed.push_back(e);
        }
        opportunities = std::move(allowed);
    }
    std::vector<std::pair<double, Value>> ranked;
    for (const Value& e : opportunities) {
        const Object& event = fields(e);
        const std::int64_t tick = as_int(at(event, "offset"));
        std::optional<double> best;
        for (const Value& s : schedules) {
            const Object& trace = fields(at(fields(s), "trace"));
            if (tick >= as_int(at(trace, "ticks"))) continue;
            const double y = num(items(at(trace, "position")).at(static_cast<std::size_t>(tick))).value;
            const double after = y + num(items(at(trace, "movement")).at(static_cast<std::size_t>(tick))).value;
            double score;
            const std::string& axis = as_text(at(event, "axis"));
            if (axis == "Y") {
                const double plane = num(at(event, "plane")).value;
                score = y <= plane && plane < after ? 0 : 1 + std::fabs(plane - std::max(y, after));
            } else {
                std::optional<double> lowest;
                for (const Value& r : items(at(event, "regions"))) {
                    const auto [lo, hi] = wall_heights(items(r), axis);
                    const double gap = std::max({0.0, after - hi, lo - after});
                    lowest = lowest ? std::min(*lowest, gap) : gap;
                }
                score = *lowest;
            }
            best = best ? std::min(*best, score) : score;
        }
        ranked.emplace_back(best.value_or(0), e);
    }
    std::stable_sort(ranked.begin(), ranked.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    opportunities.clear();
    for (auto& [score, e] : ranked) opportunities.push_back(std::move(e));
    opportunities = interleave_families(opportunities, [](const Value& e) { return as_text(at(fields(e), "axis")); });
    const std::int64_t work = max_variants * 100;
    predictions = unique_by(predictions, [](const Value& sequence) { return contact_signature(items(sequence)); });
    Array firsts;
    for (const Value& sequence : predictions) firsts.push_back(array({items(sequence)[0]}));
    const Array singles = unique_by(firsts, [](const Value& sequence) { return contact_signature(items(sequence)); });
    ContactCombinations combinations(opportunities, max_events, work, {}, stops.cancelled, true);
    struct Stream {
        const Array* list = nullptr;
        std::size_t next = 0;
        ContactCombinations* lazy = nullptr;
    };
    std::deque<Stream> streams{{&singles, 0, nullptr}, {&predictions, 0, nullptr}, {nullptr, 0, &combinations}};
    Array variants;
    std::set<std::string> seen;
    std::int64_t attempted = 0;
    std::string termination = "exhausted";
    const std::string old = contact_signature(existing);
    while (!streams.empty()) {
        if (stops.deadline_passed && stops.deadline_passed()) {
            termination = "deadline";
            break;
        }
        if (stops.cancelled && stops.cancelled()) {
            termination = "cancelled";
            break;
        }
        if (attempted >= work || static_cast<std::int64_t>(variants.size()) >= max_variants) {
            termination = static_cast<std::int64_t>(variants.size()) >= max_variants ? "variant_limit" : "work_limit";
            break;
        }
        Stream stream = streams.front();
        streams.pop_front();
        Array extra;
        if (stream.list) {
            if (stream.next >= stream.list->size()) continue;
            extra = items((*stream.list)[stream.next++]);
        } else {
            std::optional<Array> chosen = stream.lazy->next();
            if (!chosen) continue;
            extra = std::move(*chosen);
        }
        streams.push_back(stream);
        ++attempted;
        Array selected;
        try {
            selected = merge_contacts(stated(joined(existing, extra)), false);
        } catch (const std::invalid_argument&) {
            continue;
        }
        const std::string signature = contact_signature(selected);
        if (signature == old || !seen.insert(signature).second) continue;
        variants.push_back(array(without_state(selected)));
    }
    const std::int64_t pool = static_cast<std::int64_t>(opportunities.size());
    const std::int64_t combinations_total = combinations_up_to(pool, std::min(max_events, pool), work);
    return object({{"variants", array(variants)},
                   {"attempted", integer_value(attempted)},
                   {"termination", text(termination)},
                   {"complete", boolean(termination == "exhausted" && combinations_total <= work)},
                   {"scope", array({integer_value(start), integer_value(end)})},
                   {"routeSpecificPruning", boolean(false)}});
}

Value mixed_schedule_pool(const Value& request_value, const Array& solids, const Array& schedules,
                          std::int64_t max_variants, std::int64_t max_events, const ContactStops& stops) {
    const Object& request = fields(request_value);
    std::vector<std::pair<std::tuple<bool, bool, std::int64_t>, Value>> ordered;
    for (const Value& s : schedules) {
        const Object& schedule = fields(s);
        const Array& hit = items(at(schedule, "hit"));
        const bool any_hit = std::any_of(hit.begin(), hit.end(), [](const Value& h) { return is_truthy(h); });
        ordered.push_back({{as_text(at(schedule, "exitKind")) != "top", !any_hit, as_int(at(schedule, "ticks"))}, s});
    }
    std::stable_sort(ordered.begin(), ordered.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    Array sorted;
    for (auto& [key, s] : ordered) sorted.push_back(std::move(s));
    Array seeds = interleave_families(sorted, [](const Value& s) { return dumps(at(fields(s), "entryState"), true, true); });
    seeds.resize(std::min<std::size_t>(seeds.size(), static_cast<std::size_t>(std::max<std::int64_t>(1, max_variants))));
    const std::int64_t n = as_int(at(request, "maxInputs"));
    Array jump{is_truthy(get_or_null(request, "jumpAtStart")) ? real(f32(.42)) : kNull};
    for (std::int64_t t = 1; t < n; ++t) jump.push_back(kNull);
    const Array no_ladder(static_cast<std::size_t>(n + 1), boolean(false)), none(static_cast<std::size_t>(n), boolean(false));
    TraceOptions landing;
    landing.stop_on_landing = true;
    const Value raw = codec::encode(trace_ladder_schedule(
        initial_y_state(at(request, "initial")), std::vector<bool>(static_cast<std::size_t>(n + 1), false),
        std::vector<bool>(static_cast<std::size_t>(n), false), std::vector<bool>(static_cast<std::size_t>(n), false),
        impulse_list(array(jump), static_cast<std::size_t>(n)), {}, flt(.005), landing));
    seeds.push_back(object({{"ticks", integer_value(n)}, {"trace", raw}, {"ladderTicks", array(no_ladder)}}));
    const Value proposals = contact_variants(solids, n, seeds, 0, std::nullopt, {}, std::min<std::int64_t>(256, max_variants),
                                             max_events, stops);
    const Array& proposed = items(at(fields(proposals), "variants"));
    const Value empty_pool = object({{"schedules", array({})}, {"contacts", proposals}, {"generation", kNull}});
    if (proposed.empty()) return empty_pool;
    Object config = request;
    const Array previous_variants =
        get(config, "contactVariants") ? items(at(config, "contactVariants")) : Array{array({})};
    Array selected;
    for (const Value& extra : proposed)
        for (const Value& previous : previous_variants) {
            Array merged;
            try {
                merged = merge_contacts(stated(joined(items(previous), items(extra))), false);
            } catch (const std::invalid_argument&) {
                continue;
            }
            selected.push_back(array(without_state(merged)));
        }
    if (selected.size() > 256) selected.resize(256);
    put(config, "contactVariants", array(selected));
    if (selected.empty()) return empty_pool;
    Array pools, records;
    const Value* max_work_value = get(config, "maxMaskWork");
    const Value* max_schedules_value = get(config, "maxSchedules");
    const std::int64_t max_work = max_work_value ? as_int(*max_work_value) : 200000;
    std::int64_t remaining_work = max_work;
    std::int64_t remaining_schedules = max_schedules_value ? as_int(*max_schedules_value) : 10000;
    const std::int64_t count = static_cast<std::int64_t>(selected.size());
    for (std::int64_t index = 0; index < count; ++index) {
        if (!remaining_work || !remaining_schedules || (stops.deadline_passed && stops.deadline_passed()) ||
            (stops.cancelled && stops.cancelled()))
            break;
        Object one = config;
        put(one, "contactVariants", array({selected[static_cast<std::size_t>(index)]}));
        const std::int64_t left = count - index;
        const std::int64_t one_work = std::max<std::int64_t>(1, remaining_work / left);
        put(one, "maxMaskWork", integer_value(one_work));
        const Value* skeletons = get(one, "maxSkeletons");
        put(one, "maxSkeletons", integer_value(std::min(skeletons ? as_int(*skeletons) : 2048,
                                                        std::max<std::int64_t>(1, one_work / 2))));
        put(one, "maxSchedules", integer_value(std::max<std::int64_t>(1, remaining_schedules / left)));
        const Value generated = generate_ladder_schedules(object(std::move(one)), {stops.deadline_passed, stops.cancelled});
        const Object& g = fields(generated);
        const Array& made = items(at(g, "schedules"));
        pools.insert(pools.end(), made.begin(), made.end());
        remaining_work -= as_int(at(fields(at(g, "stats")), "maskWork"));
        remaining_schedules -= static_cast<std::int64_t>(made.size());
        Object record;
        for (const auto& [key, value] : g)
            if (key != "schedules" && key != "timingGroups") record.emplace_back(key, value);
        records.push_back(object(std::move(record)));
    }
    Object contacts;
    for (const auto& [key, value] : fields(proposals))
        if (key != "variants") contacts.emplace_back(key, value);
    return object({{"schedules", array(interleave_families(pools, [](const Value& s) {
                        const Value* events = get(fields(s), "contactEvents");
                        return contact_signature(events ? items(*events) : Array{});
                    }))},
                   {"contacts", object(std::move(contacts))},
                   {"contactVariants", array(selected)},
                   {"generation", object({{"variants", array(records)},
                                          {"maskWork", integer_value(max_work - remaining_work)},
                                          {"generated", integer_value(static_cast<std::int64_t>(pools.size()))},
                                          {"unvisitedVariants", integer_value(count - static_cast<std::int64_t>(records.size()))}})}});
}

}  // namespace pkc
