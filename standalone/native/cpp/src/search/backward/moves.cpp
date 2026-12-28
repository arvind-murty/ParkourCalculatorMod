// The backward search's places and moves, made with the open generators.
#include "pkc/search/backward/moves.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <set>
#include <sstream>
#include <utility>

#include "../application_internal.hpp"
#include "pkc/coefficients.hpp"
#include "pkc/gate.hpp"
#include "pkc/heuristics/stepping.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/numerics/builders.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/search/goals.hpp"
#include "pkc/vertical.hpp"

namespace pkc::backward {
namespace {

// Owner, 2026-12-26: at most one pretend face in a row.
constexpr int kMostPretends = 1;
// What the made-up tick in front of the player's own start keeps of its movement: a run tick's share on ordinary ground.
constexpr double kPlayerStartKeeps = .6 * .91;
// How far past the face it started over a grounded tick's own start can be: a block, more than any tick moves.
constexpr double kPastTheFace = 1.;
// A landing's made-up fall begins this high above the face.
constexpr double kAboveTheFace = 1e-3;

bool inside(const Rect& a, const Rect& b) { return a[0] >= b[0] && a[1] >= b[1] && a[2] <= b[2] && a[3] <= b[3]; }
Rect around(const Rect& a, const Rect& b) {
    return {std::min(a[0], b[0]), std::min(a[1], b[1]), std::max(a[2], b[2]), std::max(a[3], b[3])};
}

// A point of rectangle `r` in no larger one of its face, where the generator takes `r` for the one the player stands in.
std::array<double, 2> point_of(const Face& face, const Rect& r) {
    const auto area = [](const Rect& x) { return (x[2] - x[0]) * (x[3] - x[1]); };
    for (const double u : {.5, .05, .95, .25, .75})
        for (const double v : {.5, .05, .95, .25, .75}) {
            const std::array<double, 2> p{r[0] + u * (r[2] - r[0]), r[1] + v * (r[3] - r[1])};
            if (std::none_of(face.regions.begin(), face.regions.end(), [&](const Rect& o) {
                    return area(o) > area(r) && o[0] <= p[0] && p[0] <= o[2] && o[1] <= p[1] && p[1] <= o[3];
                }))
                return p;
        }
    return {(r[0] + r[2]) / 2, (r[1] + r[3]) / 2};
}

std::int64_t state_of(const ConstraintRow& r) { return r.t1 ? *r.t1 : r.offset.value(); }

// A choice as text: two rectangles of a face offer most moves twice.
std::string choice_text(const MovementChoice& c) {
    const Profile& p = c.profile;
    std::ostringstream out;
    out.precision(17);
    out << p.duration << c.terminal_support.value_or("-");
    for (std::size_t t = 0; t < p.position.size(); ++t) out << ' ' << p.position[t] << p.grounded[t];
    for (const CaseEvent& e : p.case_events) out << " c" << static_cast<int>(e.movement_case) << e.face.value_or("-");
    for (const ConstraintRow& r : p.position_constraints)
        out << " r" << static_cast<int>(r.mode) << '@' << r.t1.value_or(-1) << static_cast<int>(r.cmp) << r.rhs;
    return out.str();
}

std::string name_of(const MovementChoice& choice, bool stays) {
    std::string out;
    for (const CaseEvent& e : choice.profile.case_events) {
        const char* names[] = {"blip",  "blip up", "ceiling", "corner blip", "corner blip up", "corner jump cancel",
                               "grind", "step",    "boost",   "step over"};
        out += (out.empty() ? "" : "+") + std::string(names[static_cast<int>(e.movement_case)]);
    }
    if (!out.empty()) return out;
    for (const ContactEvent& e : choice.profile.contact_events)
        if (e.role == ContactRole::ceiling && e.face) return "jump under " + e.face->substr(0, e.face->find(' '));
    return choice.profile.jump.at(0) ? "jump" : stays ? "run" : "walk off";
}

// Everything the moves off one place are but which rectangles they stand in: moves of one key are one move. Another edge
// crossed or another wall is another move.
std::string key_of(const PlaceMove& m, const Launch& to) {
    const Profile& p = m.choice->profile;
    std::ostringstream out;
    out.precision(17);
    out << to.face << to.feet << to.supported << ' ' << m.name << ' ' << static_cast<int>(p.landing_phase);
    for (std::size_t t = 0; t < p.position.size(); ++t) out << ' ' << p.position[t] << p.grounded[t];
    for (std::size_t t = 0; t < p.jump.size(); ++t) out << p.jump[t];
    for (std::size_t t = 0; t < m.pushes.size(); ++t) out << ' ' << m.pushes[t] << ' ' << m.frictions[t];
    for (const PlaceVisit& v : m.visits) out << " v" << v.tick << v.face;
    for (const CaseEvent& e : p.case_events)
        out << " c" << static_cast<int>(e.movement_case) << '@' << e.input << e.face.value_or("-") << e.lower_face.value_or("-");
    for (const ContactEvent& e : p.contact_events)
        out << " e" << static_cast<int>(e.axis) << e.direction << '@' << e.offset << e.face.value_or("-");
    for (const ConstraintRow& r : p.position_constraints) {
        out << " r" << static_cast<int>(r.mode) << '@' << state_of(r) << static_cast<int>(r.cmp);
        if (!holds_rectangle(p, r)) out << r.rhs;
    }
    return out.str();
}

// The first of `alike`, choices that differ in nothing but their rectangles, with the box around them for each.
std::shared_ptr<const MovementChoice> joined(const std::vector<std::shared_ptr<const MovementChoice>>& alike) {
    std::map<std::int64_t, Region> box = split_rectangles(alike.front()->profile).held;
    for (const auto& one : alike)
        for (const auto& [state, r] : split_rectangles(one->profile).held) box.at(state) = around(box.at(state), r);
    auto out = std::make_shared<MovementChoice>(*alike.front());
    out->own_places.clear();
    const Profile& p = alike.front()->profile;
    for (std::size_t i = 0; i < p.position_constraints.size(); ++i) {
        if (!holds_rectangle(p, p.position_constraints[i])) continue;
        ConstraintRow& r = out->profile.position_constraints[i];
        if (r.cmp == Comparison::equal) fail("a rectangle's row is an equality");
        r.rhs = box.at(state_of(r))[(r.mode == ConstraintMode::x ? 0 : 1) + (r.cmp == Comparison::less_equal ? 2 : 0)];
    }
    return out;
}

std::vector<Limit> limits_of(const MovementChoice& choice) {
    std::vector<Limit> out;
    for (const ConstraintRow& row : choice.profile.position_constraints) {
        if (row.t2 || !(row.mode == ConstraintMode::x || row.mode == ConstraintMode::z))
            fail("a move's row links two ticks or isn't a position");
        Limit l;
        l.axis = row.mode == ConstraintMode::x ? 0 : 1;
        l.state = state_of(row);
        if (row.cmp != Comparison::less_equal) l.low = row.rhs;
        if (row.cmp != Comparison::greater_equal) l.high = row.rhs;
        out.push_back(l);
    }
    return out;
}

// Adds an arrival unless another allows all of it, and drops those it allows all of: the same kind of tick, over the same
// face, from and to less.
void add_arrival(std::vector<Arrival>& all, Arrival arrival) {
    const auto adds_nothing = [](const Arrival& a, const Arrival& b) {
        return a.over == b.over && a.keeps == b.keeps && a.movement_case == b.movement_case && !a.front == !b.front &&
               inside(a.stood, b.stood) && inside(a.begin, b.begin);
    };
    if (std::any_of(all.begin(), all.end(), [&](const Arrival& o) { return adds_nothing(arrival, o); })) return;
    all.erase(std::remove_if(all.begin(), all.end(), [&](const Arrival& o) { return adds_nothing(o, arrival); }), all.end());
    // Run ticks first: they are the usual one.
    const auto others = std::find_if(all.begin(), all.end(), [](const Arrival& o) { return !o.run; });
    all.insert(arrival.run ? others : all.end(), std::move(arrival));
}

class Maker {
public:
    Maker(const Scene& scene, const std::vector<std::string>& anchors) : scene_(scene), geometry_(scene_geometry(scene)) {
        out_.anchors = anchors;
        for (std::size_t i = 0; i < anchors.size(); ++i) anchor_[anchors[i]] = static_cast<int>(i);
    }

    PlaceMoves make() {
        const Launch goal = on_face(out_.anchors.back());
        out_.start = add_place(face_place(out_.anchors.front()));
        while (!waiting_.empty()) {
            // Fewest pretend faces in a row first, so a place's own number is settled before its moves are made.
            const auto next = std::min_element(waiting_.begin(), waiting_.end(), [&](int a, int b) {
                return out_.place(a).pretends < out_.place(b).pretends;
            });
            const int id = *next;
            waiting_.erase(next);
            const Place here = out_.place(id);  // a copy: more places are added on the way
            if (geometry_.face(here.launched).regions.empty() || here.launch == goal) continue;
            for (Made& one : moves_from(here)) add_move(id, here, std::move(one));
        }
        const auto known = ids_.find(goal);
        out_.goal = known == ids_.end() ? add_place(face_place(goal.face)) : known->second;
        add_player_start();
        find_passing();
        return std::move(out_);
    }

private:
    // The generator asked from one state.
    struct Ask {
        Scene scene;
        AnchorScene anchors;
        GenerationContext context;
        explicit Ask(Scene from) : scene(std::move(from)), anchors(scene) {
            context.scene = std::make_shared<const GenerationScene>(scene);
            context.any_start = true;
        }
    };
    // A move before it has a place in the list.
    struct Made {
        PlaceMove move;
        Program program;  // that ends with it
        Launch to;
        std::vector<std::shared_ptr<const MovementChoice>> alike;  // it and those that differ only in their rectangles
    };

    int anchor_of(const std::string& face) const {
        const auto found = anchor_.find(face);
        return found == anchor_.end() ? -1 : found->second;
    }
    Launch on_face(const std::string& face) const { return {face, geometry_.face(face).plane, true}; }

    // The program of a player at rest on a face, before any move.
    Program standing(const std::string& face) const {
        Program out = empty_program(scene_from(scene_, face, {0., 0.}).initial, kVerticalThreshold);
        out.terminal_support = face;
        return out;
    }

    Place face_place(const std::string& face) const {
        Place p;
        p.launch = on_face(face);
        p.launched = face;
        p.program = std::make_shared<const Program>(standing(face));
        return p;
    }
    int add_place(Place place) {
        const int id = static_cast<int>(out_.places.size());
        place.anchor = anchor_of(place.launch.face);
        ids_.emplace(place.launch, id);
        out_.places.push_back(std::move(place));
        out_.into.emplace_back();
        out_.out_of.emplace_back();
        waiting_.push_back(id);
        return id;
    }

    // The generator offers run ticks and walk-offs from the rectangle the player is in, and after a run tick also from
    // those it can cross to (next_rectangles, run_step). So a face is asked about in each rectangle: standing there, and
    // one run tick later (moves_from).
    std::vector<std::shared_ptr<const Ask>> asks_on(const Place& here) const {
        const Face& launched = geometry_.face(here.launched);
        std::vector<std::shared_ptr<const Ask>> out;
        for (const Rect& r : launched.regions) {
            auto ask = std::make_shared<Ask>(scene_from(scene_, here.launched, point_of(launched, r)));
            GenerationContext& context = ask->context;
            context.program = here.program;
            context.state = here.pretend() ? boundary_state(*here.program) : here.program->initial;
            context.launch = here.pretend() ? ask->anchors.launch_of(*here.program) : geometry_.launch_on(here.launch.face);
            out.push_back(std::move(ask));
            if (here.pretend()) break;
        }
        return out;
    }

    std::vector<Made> moves_from(const Place& here) const {
        std::vector<std::shared_ptr<const Ask>> asks = asks_on(here);
        const std::size_t standing_asks = asks.size();
        const bool several = standing_asks > 1;
        std::set<std::string> seen;
        std::vector<Made> made;
        std::map<std::string, std::size_t> alike;  // by key_of: which of `made`
        for (std::size_t n = 0; n < asks.size(); ++n) {
            const std::shared_ptr<const Ask> ask = asks[n];
            for (const MovementType kind : {MovementType::normal, MovementType::stepping, MovementType::ceiling})
                for (MovementChoice& choice : generate_choices(kind, ask->context)) {
                    if (several && !seen.insert(choice_text(choice)).second) continue;
                    const std::optional<Program> program = append_choice(*ask->context.program, choice);
                    if (!program || !program->profile.grounded.back()) continue;
                    const bool runs = choice.profile.duration == 1 && !choice.profile.jump.at(0) &&
                                      program->terminal_support == here.launch.face;
                    if (several && n < standing_asks && runs) {
                        auto later = std::make_shared<Ask>(ask->scene);
                        later->context.program = std::make_shared<const Program>(*program);
                        later->context.state = boundary_state(*program);
                        later->context.launch = later->anchors.launch_of(*program);
                        asks.push_back(std::move(later));
                    }
                    const std::optional<Launch> to = end_of(*ask, *program, here);
                    if (!to) continue;
                    PlaceMove move = move_of(*ask, *program, std::move(choice), here, *to);
                    const auto [group, fresh] = alike.try_emplace(key_of(move, *to), made.size());
                    const std::shared_ptr<const MovementChoice> own = move.choice;
                    if (fresh) made.push_back({std::move(move), *program, *to, {}});
                    made[group->second].alike.push_back(own);
                }
        }
        return made;
    }

    // Where a grounded program ends. None for one more pretend face in a row than allowed; one already known is always
    // taken, as another way there needs no more of them in a row.
    std::optional<Launch> end_of(const Ask& ask, const Program& program, const Place& here) const {
        if (program.terminal_support) return on_face(*program.terminal_support);
        if (goal_arrival(program, geometry_.face(out_.anchors.back()))) return on_face(out_.anchors.back());
        std::optional<Launch> pretend = ask.anchors.launch_of(program);
        if (!pretend || pretend->supported) fail("a move ends on no face and no pretend face");
        if (!ids_.count(*pretend) && here.pretends >= kMostPretends) return std::nullopt;
        return pretend;
    }

    PlaceMove move_of(const Ask& ask, const Program& program, MovementChoice choice, const Place& here, const Launch& to) const {
        const std::int64_t before = ask.context.program->profile.duration;  // the ticks to get here, no part of the move
        const bool stays = to == here.launch;
        PlaceMove m;
        m.ticks = program.profile.duration - before;
        m.name = name_of(choice, stays);
        m.run = stays && m.ticks == 1 && !choice.profile.jump.at(0);
        for (const auto& [tick, face] : ask.anchors.visits(program))
            if ((!before || tick > before) && face != (m.visits.empty() ? here.launch.face : m.visits.back().face))
                m.visits.push_back({tick - before, face, anchor_of(face)});
        const Preparation ready = gate_prepare(ask.scene, geometry_, program, false);
        const Coefficients compiled = compile_coefficients(coefficient_request(ready.route, ready.plan));
        m.pushes.assign(compiled.magnitude.begin() + before, compiled.magnitude.end());
        m.frictions.assign(compiled.friction.begin() + before, compiled.friction.end());
        m.choice = std::make_shared<const MovementChoice>(std::move(choice));
        return m;
    }

    void add_move(int from, const Place& here, Made one) {
        PlaceMove& m = one.move;
        m.choice = joined(one.alike);
        m.limits = limits_of(*m.choice);
        const auto known = ids_.find(one.to);
        if (known != ids_.end()) {
            m.to = known->second;
        } else if (one.to.supported) {
            m.to = add_place(face_place(one.to.face));
        } else {
            Place p;
            p.launch = one.to;
            p.pretends = here.pretends + 1;
            p.launched = here.launched;
            p.program = std::make_shared<const Program>(one.program);
            m.to = add_place(std::move(p));
        }
        m.from = from;
        if (one.to.face != out_.anchors.back() || !one.to.supported)
            add_arrival(out_.places[static_cast<std::size_t>(m.to)].arrivals, arrival_of(one, here.launch));
        const int id = static_cast<int>(out_.moves.size());
        out_.into[static_cast<std::size_t>(m.to)].push_back(id);
        out_.out_of[static_cast<std::size_t>(m.from)].push_back(id);
        out_.moves.push_back(std::move(m));
    }

    // The way a move lets the next one begin: its own last tick, cut off as a move of one tick.
    Arrival arrival_of(const Made& one, const Launch& from) const {
        const PlaceMove& m = one.move;
        const Profile &whole = one.program.profile, &p = m.choice->profile;
        const std::int64_t last = p.duration - 1;
        const auto at = static_cast<std::size_t>(whole.duration - 1);
        const bool steps = std::any_of(p.case_events.begin(), p.case_events.end(), [&](const CaseEvent& c) { return c.input == last; });
        Arrival out;
        out.keeps = m.frictions.back();
        out.run = whole.grounded[at] && !steps;  // also a walk-off onto a face at the same height: the same tick
        for (const Limit& l : m.limits)
            if (l.state >= last) {
                Rect& r = l.state == last ? out.stood : out.begin;
                const auto a = static_cast<std::size_t>(l.axis);
                r[a] = std::max(r[a], l.low);
                r[a + 2] = std::min(r[a + 2], l.high);
            }

        auto before = std::make_shared<Program>(standing(one.to.face));
        before->initial = ScalarState{whole.grounded[at], whole.position[at], false, whole.velocity[at]};
        // A landing drops first and moves after, so any height above the face is the same tick. The least one can't be
        // inside something higher up, where no real fall comes from.
        if (!whole.grounded[at] && !steps) before->initial = {false, one.to.feet + kAboveTheFace, false, -kRestFall};
        before->profile.position = {before->initial.position};
        before->profile.velocity = {before->initial.velocity};
        before->profile.grounded = {before->initial.on_ground};
        before->terminal_support.reset();

        std::optional<MovementChoice> tick = last_tick(*m.choice, before->initial, from.face, out);
        const std::optional<Program> again = tick ? append_choice(*before, *tick) : std::nullopt;
        if (!again || again->profile.position.back() != whole.position.back() || !again->profile.grounded.back() || out.over.empty())
            fail("a move's last tick doesn't stand alone: " + m.name + " from " + from.face + " to " + one.to.face);

        for (std::size_t a = 0; a < 2; ++a) {  // where the move leaves a side open
            double low = kOpen, high = -kOpen;
            for (const Rect& r : geometry_.face(out.over).regions)
                low = std::min(low, r[a] - kPastTheFace), high = std::max(high, r[a + 2] + kPastTheFace);
            if (!std::isfinite(out.stood[a])) out.stood[a] = low;
            if (!std::isfinite(out.stood[a + 2])) out.stood[a + 2] = high;
        }
        if (steps && one.to.supported) {
            // A step may start past the lower face's edge, where the scene check can't begin, and a blip where no real
            // fall comes from. The program begins after the step instead, on the higher face; the solve still has the
            // step's tick, so no start is lost.
            if (!std::all_of(out.begin.begin(), out.begin.end(), [](double v) { return std::isfinite(v); }))
                fail("a step ends anywhere: " + m.name + " from " + from.face + " to " + one.to.face);
            out.over = one.to.face;
            out.program = std::make_shared<const Program>(standing(one.to.face));
            return out;
        }
        out.program = std::move(before);
        out.front = std::make_shared<const MovementChoice>(std::move(*tick));
        return out;
    }

    // The last tick of `choice` as a choice of its own from `initial`; tells `arrival` the face it starts over and its case.
    std::optional<MovementChoice> last_tick(const MovementChoice& choice, const ScalarState& initial, const std::string& from,
                                            Arrival& arrival) const {
        const Profile& p = choice.profile;
        const std::int64_t last = p.duration - 1;
        std::vector<VerticalContact> vertical;
        std::vector<ContactEvent> finite;
        std::vector<CaseEvent> cases;
        std::vector<ConstraintRow> rows;
        MovementType kind = MovementType::normal;
        for (VerticalContact c : p.contacts)
            if (c.state == last + 1) c.state = 1, vertical.push_back(c);
        for (ContactEvent c : p.contact_events)
            if (c.offset == last) {
                if (c.role == ContactRole::landing) arrival.over = c.face.value();
                c.offset = 0;
                finite.push_back(std::move(c));
            }
        for (CaseEvent c : p.case_events)
            if (c.input == last) {
                arrival.over = c.lower_face ? *c.lower_face : from;  // a step on the ground starts on the face the move leaves
                arrival.movement_case = c.movement_case;
                kind = c.type;
                c.input = 0;
                for (auto& [key, tick] : c.anchors) tick -= last;
                cases.push_back(std::move(c));
            }
        for (ConstraintRow r : p.position_constraints)
            if (r.t1 && *r.t1 >= last) *r.t1 -= last, rows.push_back(std::move(r));
        auto trace = std::make_shared<const Trace>(
            replay(initial, 1, p.jump.at(static_cast<std::size_t>(last)), vertical, finite, kVerticalThreshold));
        return movement_choice(kind, initial, std::move(trace), finite, cases, rows, choice.terminal_support, p.landing_phase);
    }

    void add_player_start() {
        const std::array<double, 3>&at = scene_.initial.position, &v = scene_.initial.velocity;
        Arrival& own = out_.player_start;
        own.keeps = kPlayerStartKeeps;
        own.over = out_.anchors.front();
        own.program = std::make_shared<const Program>(standing(own.over));
        own.begin = {at[0], at[2], at[0], at[2]};
        const double x = at[0] - v[0] / own.keeps, z = at[2] - v[2] / own.keeps;
        own.stood = {x, z, x, z};
        out_.player_speed = std::hypot(v[0], v[2]);
        // What is judged from anywhere on the start face at any speed must know a start that no arrival gives.
        if (out_.player_speed > 0) out_.places[static_cast<std::size_t>(out_.start)].arrivals.push_back(own);
    }

    void find_passing() {
        const int count = static_cast<int>(out_.anchors.size());
        out_.passing.resize(out_.anchors.size());
        for (std::size_t i = 0; i < out_.moves.size(); ++i)
            for (int before = 0; before + 1 < count; ++before) {
                const PlaceMove& m = out_.moves[i];
                const std::optional<int> after = anchor_after(out_, m, before);
                if (!after) continue;
                for (std::size_t v = 0; v + 1 < m.visits.size(); ++v)
                    if (const int anchor = m.visits[v].anchor; anchor > before)
                        out_.passing[static_cast<std::size_t>(anchor)].push_back({static_cast<int>(i), before, *after, m.visits[v].tick});
            }
    }

    const Scene& scene_;
    const SceneGeometry& geometry_;
    std::map<std::string, int> anchor_;
    std::map<Launch, int> ids_;  // of the places
    std::vector<int> waiting_;   // places whose moves aren't made yet
    PlaceMoves out_;
};

}  // namespace

std::string Place::name() const {
    if (!pretend()) return launch.face;
    char feet[40];
    std::snprintf(feet, sizeof feet, "^%.17g", launch.feet);
    return launch.face + feet;
}

PlaceMoves place_moves(const Scene& scene, const std::vector<std::string>& anchors) { return Maker(scene, anchors).make(); }

Scene scene_from(const Scene& scene, const std::string& face, std::array<double, 2> at, std::array<double, 2> speed) {
    Scene out = scene;
    out.start_face = face;
    out.initial.position = {at[0], scene_geometry(scene).face(face).plane, at[1]};
    out.initial.velocity = {speed[0], -kRestFall, speed[1]};
    return out;
}

std::optional<int> anchor_after(const PlaceMoves& all, const PlaceMove& move, int reached) {
    const int from = all.place(move.from).anchor;
    if (from >= 0 && from != reached) return std::nullopt;
    for (const PlaceVisit& v : move.visits) {
        if (v.anchor < 0) continue;
        if (v.anchor != reached + 1) return std::nullopt;
        ++reached;
    }
    return reached;
}

std::vector<PlaceState> states_before(const PlaceMoves& all, const PlaceMove& move, PlaceState after) {
    std::vector<PlaceState> out;
    const int at = all.place(move.to).anchor;
    if (at >= 0 && at != after.reached) return out;
    for (int r = after.reached; r >= 0 && r >= after.reached - static_cast<int>(move.visits.size()); --r)
        if (anchor_after(all, move, r) == after.reached) out.push_back({move.from, r});
    return out;
}

std::string in_words(const PlaceMoves& all, const std::vector<int>& moves, std::size_t most) {
    std::string out;
    int runs = 0;
    std::size_t shown = 0;
    const auto add = [&](const std::string& text) { out += (out.empty() ? "" : ", ") + text; };
    const auto onto = [](const Place& place) {
        char height[40] = "";
        if (place.pretend()) std::snprintf(height, sizeof height, "^%.3f", place.launch.feet);
        return ">" + place.launch.face + height;
    };
    const auto add_runs = [&] {
        if (runs) add("run " + std::to_string(runs));
        runs = 0;
    };
    for (const int id : moves) {
        const PlaceMove& m = all.move(id);
        if (m.run) {
            ++runs;
            continue;
        }
        add_runs();
        if (++shown > most) return out + ", ...";
        add(m.name + (m.from == m.to ? "" : onto(all.place(m.to))));
    }
    add_runs();
    return out;
}

}  // namespace pkc::backward
