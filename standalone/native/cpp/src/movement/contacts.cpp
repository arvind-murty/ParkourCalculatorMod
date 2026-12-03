#include "pkc/movement/contacts.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <map>
#include <set>
#include <tuple>

#include "../codec.hpp"
#include "../program_records.hpp"
#include "../schema.hpp"
#include "pkc/canonical.hpp"
#include "pkc/movement/contact_profiles.hpp"
#include "pkc/movement/ladder/ceiling.hpp"
#include "pkc/movement/units.hpp"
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

std::vector<ContactEvent> joined(const std::vector<ContactEvent>& a, const std::vector<ContactEvent>& b) {
    std::vector<ContactEvent> out = a;
    out.insert(out.end(), b.begin(), b.end());
    return out;
}

// The events merged by slot, without their state.
std::vector<ContactEvent> merged_without_state(std::vector<ContactEvent> events) {
    std::vector<ContactEvent> merged = merge_contact_events(std::move(events));
    for (ContactEvent& e : merged) e.state.reset();
    return merged;
}

// The event sets by contact signature: each kept at its first position with the last value.
std::vector<std::vector<ContactEvent>> unique_by_signature(const std::vector<std::vector<ContactEvent>>& values) {
    std::map<std::string, std::size_t> index;
    std::vector<std::vector<ContactEvent>> out;
    for (const std::vector<ContactEvent>& v : values) {
        auto [found, inserted] = index.try_emplace(contact_signature(v), out.size());
        if (inserted) {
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

// How far the seed's tick misses the event: 0 when its movement crosses a ceiling's plane or ends inside a wall's
// height span, else the distance.
double miss(const ContactEvent& event, const ContactSeed& seed) {
    const auto t = static_cast<std::size_t>(event.offset);
    const double y = seed.trace.position.at(t).value, after = y + seed.trace.movement.at(t).value;
    if (event.axis == Axis::y) {
        const double plane = event.plane.value().value;
        return y <= plane && plane < after ? 0 : 1 + std::fabs(plane - std::max(y, after));
    }
    std::optional<double> lowest;
    for (const Region& r : event.regions.value()) {
        const auto [lo, hi] = wall_heights(r, event.axis);
        const double gap = std::max({0.0, after - hi, lo - after});
        lowest = lowest ? std::min(*lowest, gap) : gap;
    }
    return lowest.value();
}

}  // namespace

std::string contact_signature(const std::vector<ContactEvent>& events) {
    std::vector<std::string> parts;
    for (const ContactEvent& event : events) {
        std::string part;
        key_text(part, array({integer_value(event.offset), codec::encode(event.axis), integer_value(event.direction),
                              codec::encode(event.plane.value()), codec::encode(event.boxes.value()),
                              codec::encode(event.surface.value_or(Nullable<std::string>{})),
                              codec::encode(event.regions.value()),
                              codec::encode(event.role.value_or(ContactRole::contact)), boolean(false)}));
        parts.push_back(std::move(part));
    }
    std::sort(parts.begin(), parts.end());
    std::string out;
    for (const std::string& part : parts) out += part + ';';
    return out;
}

ContactSeed schedule_seed(const LadderSchedule& schedule) {
    return {schedule.ticks, schedule.trace, schedule.ladder_ticks, ladder_units(schedule, std::nullopt)};
}

ContactVariants contact_variants(const std::vector<Box>& solids, std::int64_t horizon,
                                 const std::vector<ContactSeed>& seeds, std::int64_t start,
                                 std::optional<std::int64_t> end_value, const std::vector<ContactEvent>& existing,
                                 std::int64_t max_variants, std::int64_t max_events, const ContactStops& stops) {
    integer(integer_value(horizon), "contact horizon", 1, 200);
    integer(integer_value(start), "contact start", 0, horizon - 1);
    const std::int64_t end = integer(integer_value(end_value.value_or(horizon)), "contact end", start + 1, horizon);
    integer(integer_value(max_variants), "contact variants", 0, 256);
    integer(integer_value(max_events), "combined contact events", 1, 200);
    ContactVariants out;
    out.scope = {start, end};
    if (!max_variants) {
        out.termination = ContactTermination::disabled;
        return out;
    }
    const bool cancelled_now = stops.cancelled && stops.cancelled();
    if ((stops.deadline_passed && stops.deadline_passed()) || cancelled_now) {
        out.termination = cancelled_now ? ContactTermination::cancelled : ContactTermination::deadline;
        return out;
    }
    const auto allowed = [&](const std::vector<Box>& boxes) {
        return std::any_of(boxes.begin(), boxes.end(), [&](const Box& box) { return stops.box_allowed(box); });
    };
    const std::vector<FaceOption> options = ceiling_options(solids);
    std::vector<std::vector<ContactEvent>> predictions;
    for (const ContactSeed& seed : seeds)
        for (const FaceOption& option : options) {
            if (stops.box_allowed && !allowed(option.boxes)) continue;
            for (std::vector<ContactEvent>& p :
                 predict_ceiling_sequences(seed.ticks, seed.trace, seed.ladder_ticks, seed.phases, option, start, end))
                predictions.push_back(std::move(p));
        }
    std::vector<ContactEvent> opportunities;
    for (std::vector<ContactEvent> found :
         {contact_opportunities(solids, horizon, std::nullopt, false, true), ceiling_opportunities(solids, horizon)})
        for (ContactEvent& e : found)
            if (start <= e.offset && e.offset < end && (!stops.box_allowed || allowed(e.boxes.value())))
                opportunities.push_back(std::move(e));
    std::vector<std::pair<double, ContactEvent>> ranked;
    for (ContactEvent& e : opportunities) {
        std::optional<double> best;
        for (const ContactSeed& seed : seeds) {
            if (e.offset >= seed.trace.ticks) continue;
            const double score = miss(e, seed);
            best = best ? std::min(*best, score) : score;
        }
        ranked.emplace_back(best.value_or(0), std::move(e));
    }
    std::stable_sort(ranked.begin(), ranked.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    opportunities.clear();
    for (auto& [score, e] : ranked) opportunities.push_back(std::move(e));
    opportunities = interleave_families<ContactEvent>(
        opportunities, [](const ContactEvent& e) { return std::string(codec::enum_name(e.axis)); });
    const std::int64_t work = max_variants * 100;
    predictions = unique_by_signature(predictions);
    std::vector<std::vector<ContactEvent>> firsts;
    for (const std::vector<ContactEvent>& sequence : predictions) firsts.push_back({sequence.at(0)});
    const std::vector<std::vector<ContactEvent>> singles = unique_by_signature(firsts);
    ContactCombinations combinations(opportunities, max_events, work, {}, stops.cancelled, true);
    struct Stream {
        const std::vector<std::vector<ContactEvent>>* list = nullptr;
        std::size_t next = 0;
        ContactCombinations* lazy = nullptr;
    };
    std::deque<Stream> streams{{&singles, 0, nullptr}, {&predictions, 0, nullptr}, {nullptr, 0, &combinations}};
    std::set<std::string> seen;
    out.termination = ContactTermination::exhausted;
    const std::string old = contact_signature(existing);
    while (!streams.empty()) {
        if (stops.deadline_passed && stops.deadline_passed()) {
            out.termination = ContactTermination::deadline;
            break;
        }
        if (stops.cancelled && stops.cancelled()) {
            out.termination = ContactTermination::cancelled;
            break;
        }
        const bool enough = static_cast<std::int64_t>(out.variants.size()) >= max_variants;
        if (out.attempted >= work || enough) {
            out.termination = enough ? ContactTermination::variant_limit : ContactTermination::work_limit;
            break;
        }
        Stream stream = streams.front();
        streams.pop_front();
        std::vector<ContactEvent> extra;
        if (stream.list) {
            if (stream.next >= stream.list->size()) continue;
            extra = (*stream.list)[stream.next++];
        } else {
            std::optional<std::vector<ContactEvent>> chosen = stream.lazy->next();
            if (!chosen) continue;
            extra = std::move(*chosen);
        }
        streams.push_back(stream);
        ++out.attempted;
        std::vector<ContactEvent> selected;
        try {
            selected = merged_without_state(joined(existing, extra));
        } catch (const std::invalid_argument&) {
            continue;
        }
        const std::string signature = contact_signature(selected);
        if (signature == old || !seen.insert(signature).second) continue;
        out.variants.push_back(std::move(selected));
    }
    const std::int64_t pool = static_cast<std::int64_t>(opportunities.size());
    out.complete = out.termination == ContactTermination::exhausted &&
                   combinations_up_to(pool, std::min(max_events, pool), work) <= work;
    return out;
}

MixedSchedulePool mixed_schedule_pool(const LadderRequest& request, const std::vector<Box>& solids,
                                      const std::vector<LadderSchedule>& schedules, std::int64_t max_variants,
                                      std::int64_t max_events, const ContactStops& stops) {
    std::vector<std::pair<std::tuple<bool, bool, std::int64_t>, const LadderSchedule*>> ordered;
    for (const LadderSchedule& s : schedules)
        ordered.push_back(
            {{s.exit_kind != LadderExitKind::top, std::find(s.hit.begin(), s.hit.end(), true) == s.hit.end(), s.ticks},
             &s});
    std::stable_sort(ordered.begin(), ordered.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    std::vector<const LadderSchedule*> sorted;
    for (const auto& [key, s] : ordered) sorted.push_back(s);
    sorted = interleave_families<const LadderSchedule*>(
        sorted, [](const LadderSchedule* const& s) { return std::to_string(s->entry_state); });
    sorted.resize(
        std::min<std::size_t>(sorted.size(), static_cast<std::size_t>(std::max<std::int64_t>(1, max_variants))));
    std::vector<ContactSeed> seeds;
    for (const LadderSchedule* s : sorted) seeds.push_back(schedule_seed(*s));
    const std::int64_t n = request.max_inputs;
    const auto size = static_cast<std::size_t>(n);
    std::vector<Nullable<Num>> jump(size);
    if (request.jump_at_start && !jump.empty()) jump[0].value = flt(f32(.42));
    TraceOptions landing;
    landing.stop_on_landing = true;
    seeds.push_back({n,
                     trace_ladder_schedule(request.initial, std::vector<bool>(size + 1, false),
                                           std::vector<bool>(size, false), std::vector<bool>(size, false), jump, {},
                                           flt(.005), landing),
                     std::vector<bool>(size + 1, false),
                     {}});
    MixedSchedulePool out;
    out.contacts = contact_variants(solids, n, seeds, 0, std::nullopt, {}, std::min<std::int64_t>(256, max_variants),
                                    max_events, stops);
    if (out.contacts.variants.empty()) return out;
    for (const std::vector<ContactEvent>& extra : out.contacts.variants)
        for (const std::vector<ContactEvent>& previous : request.contact_variants) {
            try {
                out.contact_variants.push_back(merged_without_state(joined(previous, extra)));
            } catch (const std::invalid_argument&) {
            }
        }
    if (out.contact_variants.size() > 256) out.contact_variants.resize(256);
    if (out.contact_variants.empty()) return out;
    MixedGeneration generation;
    std::vector<LadderSchedule> pools;
    std::int64_t remaining_work = request.max_mask_work, remaining_schedules = request.max_schedules;
    const auto count = static_cast<std::int64_t>(out.contact_variants.size());
    for (std::int64_t index = 0; index < count; ++index) {
        if (!remaining_work || !remaining_schedules || (stops.deadline_passed && stops.deadline_passed()) ||
            (stops.cancelled && stops.cancelled()))
            break;
        LadderRequest one = request;
        one.contact_variants = {checked_events(out.contact_variants[static_cast<std::size_t>(index)], n)};
        const std::int64_t left = count - index;
        const std::int64_t one_work = std::max<std::int64_t>(1, remaining_work / left);
        one.max_mask_work = one_work;
        one.max_skeletons = std::min(request.max_skeletons, std::max<std::int64_t>(1, one_work / 2));
        one.max_schedules = std::max<std::int64_t>(1, remaining_schedules / left);
        LadderSchedules generated = generate_ladder_schedules(one, {stops.deadline_passed, stops.cancelled});
        remaining_work -= generated.run.stats.mask_work;
        remaining_schedules -= static_cast<std::int64_t>(generated.schedules.size());
        for (LadderSchedule& s : generated.schedules) pools.push_back(std::move(s));
        generation.variants.push_back(std::move(generated.run));
    }
    generation.mask_work = request.max_mask_work - remaining_work;
    generation.generated = static_cast<std::int64_t>(pools.size());
    generation.unvisited_variants = count - static_cast<std::int64_t>(generation.variants.size());
    out.schedules = interleave_families<LadderSchedule>(
        pools, [](const LadderSchedule& s) { return contact_signature(s.contact_events); });
    out.generation = std::move(generation);
    return out;
}

}  // namespace pkc
