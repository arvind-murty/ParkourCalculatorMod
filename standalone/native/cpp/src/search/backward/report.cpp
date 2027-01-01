// What the backward search says about itself in a report: the answer's moves, the routes left open and what was tried.
#include <algorithm>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "../../value_ops.hpp"
#include "pkc/search/backward/search.hpp"

namespace pkc::backward {
namespace {

Value place_value(const Place& place) {
    Object out{{"face", text(place.launch.face)}};
    if (place.pretend()) put(out, "keepsHeight", real(place.launch.feet));  // over the face, not on it
    return object(std::move(out));
}

// The answer's moves with their first and last tick, and the faces each visits.
Value route_moves(const PlaceMoves& all, const BackwardRoute& route) {
    Array out;
    std::int64_t begin = 0;
    for (const int id : route.moves) {
        const PlaceMove& m = all.move(id);
        Array visits;
        for (const FaceVisit& v : m.visits) visits.push_back(object({{"tick", integer_value(begin + v.tick)}, {"face", text(v.face)}}));
        out.push_back(object({{"ticks", array({integer_value(begin), integer_value(begin + m.ticks)})},
                              {"name", text(m.name)},
                              {"run", boolean(m.run)},
                              {"from", place_value(all.place(m.from))},
                              {"to", place_value(all.place(m.to))},
                              {"visits", array(std::move(visits))}}));
        begin += m.ticks;
    }
    return array(std::move(out));
}

// The lists judged by the face they begin on, with those from a pretend face over it.
Value by_face(const BackwardResult& result) {
    std::vector<std::pair<std::string, PlaceCounts>> faces;
    for (std::size_t i = 0; i < result.by_place.size(); ++i) {
        const PlaceCounts& c = result.by_place[i];
        const std::string& name = result.moves.places[i].launch.face;
        auto found = std::find_if(faces.begin(), faces.end(), [&](const auto& f) { return f.first == name; });
        if (found == faces.end()) found = faces.insert(found, {name, {}});
        found->second.clear += c.clear, found->second.impossible += c.impossible;
        found->second.hits += c.hits, found->second.undecided += c.undecided;
    }
    Array out;
    for (const auto& [name, c] : faces)
        if (c.clear + c.impossible + c.hits + c.undecided)
            out.push_back(object({{"face", text(name)},
                                  {"clear", integer_value(c.clear)},
                                  {"impossible", integer_value(c.impossible)},
                                  {"hits", integer_value(c.hits)},
                                  {"undecided", integer_value(c.undecided)}}));
    return array(std::move(out));
}

}  // namespace

Value to_value(const BackwardResult& result) {
    const PlaceMoves& all = result.moves;
    const BackwardCounts& c = result.counts;
    Array anchors, open;
    for (std::size_t r = 0; r < all.anchors.size(); ++r)
        anchors.push_back(object({{"face", text(all.anchors[r])},
                                  {"earliestTick", r < result.earliest.size() && result.earliest[r] < kNever ? integer_value(result.earliest[r]) : kNull}}));
    for (const OpenRoute& route : result.open)
        open.push_back(object({{"ticks", integer_value(route.ticks)},
                               {"reason", text(route.undecided ? "undecided" : "not_proven")},
                               {"moves", text(in_words(all, route.moves, route.moves.size()))}}));
    std::map<std::pair<std::string, std::string>, UndecidedRepairs::Cost> by_words;  // moves over different edges can read the same
    for (const auto& [by, cost] : result.undecided.all()) {
        const auto [known, fresh] = by_words.try_emplace({by.first, in_words(all, by.second, by.second.size())}, cost);
        if (!fresh) known->second.add(cost);
    }
    std::vector<std::pair<std::pair<std::string, std::string>, UndecidedRepairs::Cost>> dearest(by_words.begin(), by_words.end());
    std::stable_sort(dearest.begin(), dearest.end(),
                     [](const auto& a, const auto& b) { return a.second.solves + a.second.list_solves > b.second.solves + b.second.list_solves; });
    Array undecided;
    for (const auto& [by, cost] : dearest) {
        undecided.push_back(object({{"why", text(by.first)},
                                    {"moves", text(by.second)},
                                    {"repairs", integer_value(cost.repairs)},
                                    {"solves", integer_value(cost.solves)},
                                    {"lists", integer_value(cost.lists)},
                                    {"listSolves", integer_value(cost.list_solves)},
                                    {"firstTick", cost.tick ? integer_value(*cost.tick) : kNull}}));
    }
    const auto n = [](std::int64_t count) { return integer_value(count); };
    return object({{"totalTicks", n(result.total)},
                   {"anchors", array(std::move(anchors))},
                   {"route", result.route ? route_moves(all, *result.route) : kNull},
                   {"openRoutes", array(std::move(open))},
                   {"moves", n(static_cast<std::int64_t>(all.moves.size()))},
                   {"places", n(static_cast<std::int64_t>(all.places.size()))},
                   {"movesThatHitAlone", n(c.moves_that_hit_alone)},
                   {"lists", object({{"tried", n(c.taken)},
                                     {"impossible", n(c.impossible)},
                                     {"hits", n(c.hits)},
                                     {"undecided", n(c.undecided)}})},
                   {"wholeRoutes", object({{"work", n(result.route.has_value())},
                                           {"open", n(static_cast<std::int64_t>(result.open.size()))},
                                           {"impossible", n(c.routes_impossible)},
                                           {"hit", n(c.routes_that_hit)},
                                           {"notAllowed", n(c.routes_not_allowed)}})},
                   {"byFace", by_face(result)},
                   {"undecidedRepairs", array(std::move(undecided))},
                   {"solves", n(c.solves)},
                   {"sceneChecks", n(c.checks)},
                   {"seconds", object({{"setup", real(result.setup_seconds)},
                                       {"repair", real(result.repair_seconds)},
                                       {"fullStrength", real(result.full_strength_seconds)}})}});
}

}  // namespace pkc::backward
