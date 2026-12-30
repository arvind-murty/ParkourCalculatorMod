// The backward search's places and moves.
#include "pkc/search/backward/moves.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <utility>

#include "../application_internal.hpp"
#include "pkc/coefficients.hpp"
#include "pkc/gate.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/movement/transfer_targets.hpp"
#include "pkc/numerics/builders.hpp"
#include "pkc/search/anchors/policy.hpp"
#include "pkc/vertical.hpp"

namespace pkc::backward {
namespace {

// What the made-up tick in front of the player's own start keeps of its movement: a run tick's share on ordinary ground.
constexpr double kPlayerStartKeeps = .6 * .91;
// How far past the face it started over a grounded tick's own start can be: a block, more than any tick moves.
constexpr double kPastTheFace = 1.;
// A landing's made-up fall begins this high above the face.
constexpr double kAboveTheFace = 1e-3;

bool inside(const Rect& a, const Rect& b) { return a[0] >= b[0] && a[1] >= b[1] && a[2] <= b[2] && a[3] <= b[3]; }

std::int64_t state_of(const ConstraintRow& r) { return r.t1 ? *r.t1 : r.offset.value(); }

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

// Whether `b` allows all of `a`: the same kind of tick, over the same face, from and to less.
bool adds_nothing(const Arrival& a, const Arrival& b) {
    return a.over == b.over && a.keeps == b.keeps && a.movement_case == b.movement_case && !a.front == !b.front &&
           inside(a.stood, b.stood) && inside(a.begin, b.begin);
}

// Adds an arrival unless another allows all of it, and drops those it allows all of. Whether it was added.
bool add_arrival(std::vector<Arrival>& all, Arrival arrival) {
    if (std::any_of(all.begin(), all.end(), [&](const Arrival& o) { return adds_nothing(arrival, o); })) return false;
    all.erase(std::remove_if(all.begin(), all.end(), [&](const Arrival& o) { return adds_nothing(o, arrival); }), all.end());
    // Run ticks first: they are the usual one.
    const auto others = std::find_if(all.begin(), all.end(), [](const Arrival& o) { return !o.run; });
    all.insert(arrival.run ? others : all.end(), std::move(arrival));
    return true;
}

// The program of a player at rest on a face, before any move.
Program standing(const Scene& scene, const std::string& face) {
    Program out = empty_program(scene_from(scene, face, {0., 0.}).initial, kVerticalThreshold);
    out.terminal_support = face;
    return out;
}

}  // namespace

class CourseMoves::Maker {
public:
    Maker(const Scene& scene, std::string start) : scene_(scene), geometry_(scene_geometry(scene)), start_(std::move(start)) {}

    const Scene& scene() const { return scene_; }
    const std::string& start() const { return start_; }

    const std::vector<std::pair<const Launch*, std::int64_t>>& targets(const Launch& launch) {
        if (const auto known = targets_.find(launch); known != targets_.end()) return known->second;
        if (!transfers_) transfers_.emplace(scene_);
        std::vector<std::pair<const Launch*, std::int64_t>> out;
        for (const auto& [target, ticks] : transfers_->of(launch, fastest_off(scene_, start_, launch)))
            out.push_back({&*launches_.insert(target).first, ticks});
        return targets_.emplace(launch, std::move(out)).first->second;
    }

    const std::vector<std::shared_ptr<const MadeMove>>& off(const Launch& launch, const std::function<void()>& check) {
        if (const auto known = moves_.find(launch); known != moves_.end()) return known->second;
        transfers_.reset();  // the map is made; another one asks for few new launches
        const Reached here = launch.supported ? Reached{launch.face, std::make_shared<const Program>(standing(scene_, launch.face))} : pretend_.at(launch);
        std::vector<std::shared_ptr<const MadeMove>> made;
        if (!geometry_.face(here.launched).regions.empty()) made = moves_from(launch, here, check);
        return moves_.emplace(launch, std::move(made)).first->second;
    }

private:
    // A program that ends on a launch, for the generator. Which one doesn't matter to the moves off it.
    struct Reached {
        std::string launched;  // the face it starts on
        std::shared_ptr<const Program> program;
    };

    std::vector<std::shared_ptr<const MadeMove>> moves_from(const Launch& launch, const Reached& here, const std::function<void()>& check) {
        const Rect& r = geometry_.face(here.launched).regions.front();
        const Scene scene = scene_from(scene_, here.launched, {(r[0] + r[2]) / 2, (r[1] + r[3]) / 2});
        const AnchorScene anchors(scene);
        std::vector<std::shared_ptr<const MadeMove>> made;
        std::map<Launch, std::vector<std::shared_ptr<MadeMove>>> arriving;  // by end: those with an arrival
        for (MovementChoice& choice : choices_from_anywhere(scene, launch, fastest_off(scene_, start_, launch), check)) {
            const std::optional<Program> program = append_choice(*here.program, choice);
            if (!program || !program->profile.grounded.back()) continue;
            const auto move = std::make_shared<MadeMove>(move_of(scene, anchors, *program, std::move(choice), here, launch));
            add_arrival_to(arriving[move->end], move, arrival_of(*move, *program, launch));
            if (!move->end.supported && !pretend_.count(move->end))
                pretend_.emplace(move->end, Reached{here.launched, std::make_shared<const Program>(*program)});
            made.push_back(move);
        }
        return made;
    }

    // Every search lists the moves off a launch together, so an arrival one of them allows all of is never needed.
    void add_arrival_to(std::vector<std::shared_ptr<MadeMove>>& others, const std::shared_ptr<MadeMove>& move, Arrival arrival) {
        if (std::any_of(others.begin(), others.end(), [&](const auto& o) { return adds_nothing(arrival, *o->arrival); })) return;
        const auto kept = std::remove_if(others.begin(), others.end(), [&](const auto& o) {
            const bool dropped = adds_nothing(*o->arrival, arrival);
            if (dropped) o->arrival.reset();
            return dropped;
        });
        others.erase(kept, others.end());
        const auto known = [&](const Launch& launch) { return &*launches_.insert(launch).first; };
        const Alike alike{known(move->end), known(geometry_.launch_on(arrival.over)), arrival.keeps, arrival.run, arrival.movement_case,
                          !arrival.front, arrival.stood, arrival.begin};
        arrival.number = numbers_.try_emplace(alike, static_cast<int>(numbers_.size()) + 1).first->second;
        move->arrival = std::make_shared<const Arrival>(std::move(arrival));
        others.push_back(move);
    }

    // Where a grounded program ends.
    Launch end_of(const AnchorScene& anchors, const Program& program) const {
        if (program.terminal_support) return geometry_.launch_on(*program.terminal_support);
        const std::optional<Launch> pretend = anchors.launch_of(program);
        if (!pretend || pretend->supported) fail("a move ends on no face and no pretend face");
        return *pretend;
    }

    MadeMove move_of(const Scene& scene, const AnchorScene& anchors, const Program& program, MovementChoice choice,
                     const Reached& here, const Launch& launch) const {
        const std::int64_t before = here.program->profile.duration;  // the ticks to get here, no part of the move
        MadeMove m;
        m.end = end_of(anchors, program);
        const bool stays = m.end == launch;
        m.ticks = program.profile.duration - before;
        m.name = name_of(choice, stays);
        m.run = stays && m.ticks == 1 && !choice.profile.jump.at(0);
        for (const auto& [tick, face] : anchors.visits(program))
            if ((!before || tick > before) && face != (m.visits.empty() ? launch.face : m.visits.back().face))
                m.visits.push_back({tick - before, face});
        const Preparation ready = gate_prepare(scene, geometry_, program, false);
        const Coefficients compiled = compile_coefficients(coefficient_request(ready.route, ready.plan));
        m.pushes.assign(compiled.magnitude.begin() + before, compiled.magnitude.end());
        m.frictions.assign(compiled.friction.begin() + before, compiled.friction.end());
        m.limits = limits_of(choice);
        m.choice = std::make_shared<const MovementChoice>(std::move(choice));
        return m;
    }

    // The way a move lets the next one begin: its own last tick, cut off as a move of one tick.
    Arrival arrival_of(const MadeMove& m, const Program& program, const Launch& from) const {
        const Profile &whole = program.profile, &p = m.choice->profile;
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

        auto before = std::make_shared<Program>(standing(scene_, m.end.face));
        before->initial = ScalarState{whole.grounded[at], whole.position[at], false, whole.velocity[at]};
        // A landing drops first and moves after, so any height above the face is the same tick. The least one can't be
        // inside something higher up, where no real fall comes from.
        if (!whole.grounded[at] && !steps) before->initial = {false, m.end.feet + kAboveTheFace, false, -kRestFall};
        before->profile.position = {before->initial.position};
        before->profile.velocity = {before->initial.velocity};
        before->profile.grounded = {before->initial.on_ground};
        before->terminal_support.reset();

        std::optional<MovementChoice> tick = last_tick(*m.choice, before->initial, from.face, out);
        const std::optional<Program> again = tick ? append_choice(*before, *tick) : std::nullopt;
        if (!again || again->profile.position.back() != whole.position.back() || !again->profile.grounded.back() || out.over.empty())
            fail("a move's last tick doesn't stand alone: " + m.name + " from " + from.face + " to " + m.end.face);

        for (std::size_t a = 0; a < 2; ++a) {  // where the move leaves a side open
            double low = kOpen, high = -kOpen;
            for (const Rect& r : geometry_.face(out.over).regions)
                low = std::min(low, r[a] - kPastTheFace), high = std::max(high, r[a + 2] + kPastTheFace);
            if (!std::isfinite(out.stood[a])) out.stood[a] = low;
            if (!std::isfinite(out.stood[a + 2])) out.stood[a + 2] = high;
        }
        if (steps && m.end.supported) {
            // A step may start past the lower face's edge, where the scene check can't begin, and a blip where no real
            // fall comes from. The program begins after the step instead, on the higher face; the solve still has the
            // step's tick, so no start is lost.
            if (!std::all_of(out.begin.begin(), out.begin.end(), [](double v) { return std::isfinite(v); }))
                fail("a step ends anywhere: " + m.name + " from " + from.face + " to " + m.end.face);
            out.over = m.end.face;
            out.program = std::make_shared<const Program>(standing(scene_, m.end.face));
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

    const Scene& scene_;
    const SceneGeometry& geometry_;
    const std::string start_;
    std::optional<TransferTargets> transfers_;  // while a map is made
    std::set<Launch> launches_;  // that `targets_` and `numbers_` point to
    std::map<Launch, std::vector<std::pair<const Launch*, std::int64_t>>> targets_;
    // Where a way to arrive ends, the face it starts over, and all of it that adds_nothing compares.
    using Alike = std::tuple<const Launch*, const Launch*, double, bool, std::optional<MovementCase>, bool, Rect, Rect>;
    std::map<Alike, int> numbers_;
    std::map<Launch, Reached> pretend_;
    std::map<Launch, std::vector<std::shared_ptr<const MadeMove>>> moves_;
};

CourseMoves::CourseMoves(const Scene& scene, std::string start) : maker_(std::make_unique<Maker>(scene, std::move(start))) {}
CourseMoves::~CourseMoves() = default;
const Scene& CourseMoves::scene() const { return maker_->scene(); }
const std::string& CourseMoves::start() const { return maker_->start(); }
const std::vector<std::pair<const Launch*, std::int64_t>>& CourseMoves::targets(const Launch& launch) { return maker_->targets(launch); }
const std::vector<std::shared_ptr<const MadeMove>>& CourseMoves::off(const Launch& launch, const std::function<void()>& check) {
    return maker_->off(launch, check);
}

class MoveLister::Lister {
public:
    Lister(CourseMoves& moves, const std::vector<std::string>& anchors, const PlaceMap& map, std::function<void()> check)
        : moves_(moves), scene_(moves.scene()), geometry_(scene_geometry(moves.scene())), map_(map), check_(std::move(check)) {
        out_.anchors = anchors;
        out_.passing.resize(anchors.size());
        for (std::size_t i = 0; i < anchors.size(); ++i) anchor_[anchors[i]] = static_cast<int>(i);
        out_.start = place_of(geometry_.launch_on(anchors.front()));
        out_.goal = place_of(geometry_.launch_on(anchors.back()));
        listed_[static_cast<std::size_t>(out_.goal)] = true;
        add_player_start();
    }

    const PlaceMoves& all() const { return out_; }
    PlaceMoves take() { return std::move(out_); }
    bool listed(int place) const { return listed_[static_cast<std::size_t>(place)]; }

    std::set<int> list(int place) {
        std::set<int> gained;
        if (listed(place)) return gained;
        listed_[static_cast<std::size_t>(place)] = true;
        for (const std::shared_ptr<const MadeMove>& made : moves_.off(out_.place(place).launch, check_))
            if (const int to = add_move(place, made); to >= 0) gained.insert(to);
        return gained;
    }

private:
    int anchor_of(const std::string& face) const {
        const auto found = anchor_.find(face);
        return found == anchor_.end() ? -1 : found->second;
    }

    // The place's number, a new one if there is none yet.
    int place_of(const Launch& launch) {
        const auto [known, fresh] = ids_.try_emplace(launch, static_cast<int>(out_.places.size()));
        if (!fresh) return known->second;
        Place place;
        place.launch = launch;
        place.anchor = anchor_of(launch.face);
        place.to_go = map_.to_go(launch);
        out_.places.push_back(std::move(place));
        out_.into.emplace_back();
        out_.out_of.emplace_back();
        listed_.push_back(false);
        return known->second;
    }

    // The place it ends on when it is a new way to arrive there, else -1.
    int add_move(int from, const std::shared_ptr<const MadeMove>& made) {
        const bool onto_goal = made->end.face == out_.anchors.back();
        // A second pretend face in a row: the map has no place for it.
        if (!onto_goal && !made->end.supported && !map_.has(made->end)) return -1;
        PlaceMove m;
        m.from = from;
        m.to = onto_goal ? out_.goal : place_of(made->end);
        m.ticks = made->ticks;
        m.run = made->run;
        m.made = made;
        for (const FaceVisit& v : made->visits) m.anchors.push_back(anchor_of(v.face));
        const int to = m.to, id = static_cast<int>(out_.moves.size());
        const bool gains = to != out_.goal && made->arrival && add_arrival(out_.places[static_cast<std::size_t>(to)].arrivals, *made->arrival);
        out_.into[static_cast<std::size_t>(to)].push_back(id);
        out_.out_of[static_cast<std::size_t>(from)].push_back(id);
        out_.moves.push_back(std::move(m));
        add_passing(id);
        return gains ? to : -1;
    }

    void add_player_start() {
        const std::array<double, 3>&at = scene_.initial.position, &v = scene_.initial.velocity;
        Arrival& own = out_.player_start;
        own.keeps = kPlayerStartKeeps;
        own.over = out_.anchors.front();
        own.program = std::make_shared<const Program>(standing(scene_, own.over));
        own.begin = {at[0], at[2], at[0], at[2]};
        const double x = at[0] - v[0] / own.keeps, z = at[2] - v[2] / own.keeps;
        own.stood = {x, z, x, z};
        out_.player_speed = std::hypot(v[0], v[2]);
        // What is judged from anywhere on the start face at any speed must know a start that no arrival gives.
        if (out_.player_speed > 0) out_.places[static_cast<std::size_t>(out_.start)].arrivals.push_back(own);
    }

    void add_passing(int id) {
        const PlaceMove& m = out_.move(id);
        for (int before = 0; before + 1 < static_cast<int>(out_.anchors.size()); ++before) {
            const std::optional<int> after = anchor_after(out_, m, before);
            if (!after) continue;
            for (std::size_t v = 0; v + 1 < m.anchors.size(); ++v)
                if (const int anchor = m.anchors[v]; anchor > before)
                    out_.passing[static_cast<std::size_t>(anchor)].push_back({id, before, *after, m.made->visits[v].tick});
        }
    }

    CourseMoves& moves_;
    const Scene& scene_;
    const SceneGeometry& geometry_;
    const PlaceMap& map_;
    const std::function<void()> check_;
    std::map<std::string, int> anchor_;
    std::map<Launch, int> ids_;  // of the places
    std::vector<bool> listed_;   // by place
    PlaceMoves out_;
};

MoveLister::MoveLister(CourseMoves& moves, const std::vector<std::string>& anchors, const PlaceMap& map, std::function<void()> check)
    : lister_(std::make_unique<Lister>(moves, anchors, map, std::move(check))) {}
MoveLister::~MoveLister() = default;
const PlaceMoves& MoveLister::all() const { return lister_->all(); }
bool MoveLister::listed(int place) const { return lister_->listed(place); }
std::set<int> MoveLister::list(int place) { return lister_->list(place); }
PlaceMoves MoveLister::take() { return lister_->take(); }

std::string Place::name() const {
    if (!pretend()) return launch.face;
    char feet[40];
    std::snprintf(feet, sizeof feet, "^%.17g", launch.feet);
    return launch.face + feet;
}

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
    for (const int anchor : move.anchors) {
        if (anchor < 0) continue;
        if (anchor != reached + 1) return std::nullopt;
        ++reached;
    }
    return reached;
}

std::vector<PlaceState> states_before(const PlaceMoves& all, const PlaceMove& move, PlaceState after) {
    std::vector<PlaceState> out;
    const int at = all.place(move.to).anchor;
    if (at >= 0 && at != after.reached) return out;
    for (int r = after.reached; r >= 0 && r >= after.reached - static_cast<int>(move.anchors.size()); --r)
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
        add(m.made->name + (m.from == m.to ? "" : onto(all.place(m.to))));
    }
    add_runs();
    return out;
}

}  // namespace pkc::backward
