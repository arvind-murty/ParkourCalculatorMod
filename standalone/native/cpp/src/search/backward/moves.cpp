// The backward search's places and moves.
#include "pkc/search/backward/moves.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <utility>

#include "../../schema.hpp"
#include "../application_internal.hpp"
#include "pkc/coefficients.hpp"
#include "pkc/gate.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/movement/normal.hpp"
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

class MoveLister::Lister {
public:
    Lister(const Scene& scene, const std::vector<std::string>& anchors, const PlaceMap& map, std::function<void()> check, bool every_backward)
        : scene_(scene), geometry_(scene_geometry(scene)), map_(map), check_(std::move(check)), every_backward_(every_backward) {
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
        const Launch launch = out_.place(place).launch;  // a copy: more places are added on the way
        const Reached here = launch.supported ? Reached{launch.face, std::make_shared<const Program>(standing(scene_, launch.face))} : pretend_.at(place);
        const std::vector<Region>& regions = geometry_.face(here.launched).regions;
        if (regions.empty()) return gained;
        const Rect& r = regions.front();
        const Scene scene = scene_from(scene_, here.launched, {(r[0] + r[2]) / 2, (r[1] + r[3]) / 2});
        const AnchorScene anchors(scene);
        for (MovementChoice& choice : choices_from_anywhere(scene, launch, fastest_off(scene_, out_.anchors.front(), launch), check_, every_backward_)) {
            const std::optional<Program> program = append_choice(*here.program, choice);
            if (!program || !program->profile.grounded.back()) continue;
            const Launch end = end_of(anchors, *program);
            const bool onto_goal = end.face == out_.anchors.back();  // also on a pretend face over it
            // A second pretend face in a row that no real one leads to: the map leaves it out (PlaceMap).
            if (!onto_goal && !launch.supported && !end.supported && !map_.has(end)) continue;
            PlaceMove m = move_of(scene, anchors, *program, std::move(choice), here, launch, end);
            if (const std::string why = map_.contradicts(launch, onto_goal ? out_.place(out_.goal).launch : end, m.ticks); !why.empty())
                fail("the map of places doesn't know a move there is: " + m.name + " from " + launch.face + " at " + std::to_string(launch.feet) + " to " + end.face + " at " +
                     std::to_string(end.feet) + ", " + why);
            m.from = place;
            m.to = onto_goal ? out_.goal : place_of(end);
            if (!onto_goal) {
                if (!end.supported && !pretend_.count(m.to))
                    pretend_.emplace(m.to, Reached{here.launched, std::make_shared<const Program>(*program)});
                Arrival arrival = arrival_of(m, *program, launch, end);
                arrival.number = ++arrivals_;
                if (add_arrival(out_.places[static_cast<std::size_t>(m.to)].arrivals, std::move(arrival))) gained.insert(m.to);
            }
            add_move(std::move(m));
        }
        return gained;
    }

    int with_hit(int move, const PlaceMove::Hit& hit) {
        std::vector<PlaceMove::Hit> hits = out_.move(move).hits;
        hits.insert(std::upper_bound(hits.begin(), hits.end(), hit), hit);
        return planned(move, std::move(hits), out_.move(move).presses);
    }
    int with_press(int move, const PressedTick& press) {
        std::vector<PressedTick> presses = out_.move(move).presses;
        presses.insert(std::upper_bound(presses.begin(), presses.end(), press), press);
        return planned(move, out_.move(move).hits, std::move(presses));
    }
    int planned(int move, std::vector<PlaceMove::Hit> hits, std::vector<PressedTick> presses) {
        const int plain = out_.move(move).plain < 0 ? move : out_.move(move).plain;
        const auto [known, fresh] = planned_.try_emplace({plain, hits, presses}, static_cast<int>(out_.moves.size()));
        if (!fresh) return known->second;
        PlaceMove m = out_.move(plain);
        auto choice = std::make_shared<MovementChoice>(*m.choice);
        for (const PlaceMove::Hit& h : hits) add_hit(m, *choice, h);
        if (!hits.empty()) m.name += "+hit";
        for (const PressedTick& p : presses)
            m.name += p.press == WeakerPress::strafe_jump                                    ? "+strafejump"
                      : choice->profile.jump.at(static_cast<std::size_t>(p.input)) ? "+nosprintjump"
                                                                                             : "+nosprint";
        if (!presses.empty()) choice->profile.pressed_ticks = presses;
        m.choice = std::move(choice);
        m.hits = std::move(hits);
        m.presses = std::move(presses);
        m.plain = plain;
        out_.moves.push_back(std::move(m));
        return known->second;
    }

private:
    // A program that ends on a place, for the generator. Which one doesn't matter to the moves off it.
    struct Reached {
        std::string launched;  // the face it starts on
        std::shared_ptr<const Program> program;
    };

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

    void add_move(PlaceMove m) {
        const int id = static_cast<int>(out_.moves.size());
        out_.into[static_cast<std::size_t>(m.to)].push_back(id);
        out_.out_of[static_cast<std::size_t>(m.from)].push_back(id);
        out_.moves.push_back(std::move(m));
        add_passing(id);
    }

    // The contact, and between the wall's two ends when the tick meets it: X moves before Z, so at a wall facing x it is the z
    // before the tick that counts, at one facing z the x after it. And where the tick has to start and end for the game to stop it there.
    // The repair reads the move's rows, so they say the same as its limits.
    static void add_hit(PlaceMove& m, MovementChoice& choice, const PlaceMove::Hit& h) {
        ContactEvent contact;
        contact.axis = h.axis == 0 ? Axis::x : Axis::z;
        contact.direction = h.direction, contact.offset = h.tick, contact.plane = h.plane;
        if (h.least() > kSolverMargin) contact.past = h.least();
        if (!std::isinf(h.most())) contact.most = h.most();
        contact.role = ContactRole::contact;
        contact.face = h.face;
        std::vector<ContactEvent>& contacts = choice.profile.contact_events;
        contacts.insert(std::upper_bound(contacts.begin(), contacts.end(), contact, [](const ContactEvent& a, const ContactEvent& b) { return a.offset < b.offset; }), contact);
        const auto within = [&](const char* name, int axis, std::int64_t state, double from, double to) {
            Limit limit;
            limit.axis = axis, limit.state = state;
            limit.low = from + kSolverMargin, limit.high = to - kSolverMargin;
            m.limits.push_back(limit);
            for (const bool low : {true, false}) {
                if (std::isinf(low ? limit.low : limit.high)) continue;
                ConstraintRow row;
                row.name = name + h.face;
                row.mode = axis == 0 ? ConstraintMode::x : ConstraintMode::z;
                row.cmp = low ? Comparison::greater_equal : Comparison::less_equal;
                row.rhs = low ? limit.low : limit.high;
                row.t1 = state;
                choice.profile.position_constraints.push_back(std::move(row));
            }
        };
        within("beside:", 1 - h.axis, h.axis == 0 ? h.tick : h.tick + 1, h.low, h.high);
        const auto inside = [&](const char* name, int axis, std::int64_t state, const Region& r) {
            const auto a = static_cast<std::size_t>(axis);
            if (!std::isinf(r[a]) || !std::isinf(r[a + 2])) within(name, axis, state, r[a], r[a + 2]);
        };
        for (const int axis : {0, 1}) inside("starts:", axis, h.tick, h.starts);
        inside("ends:", 1 - h.axis, h.tick + 1, h.ends);  // on the other axis it is how far past the wall
    }

    // Where a grounded program ends.
    Launch end_of(const AnchorScene& anchors, const Program& program) const {
        if (program.terminal_support) return geometry_.launch_on(*program.terminal_support);
        const std::optional<Launch> pretend = anchors.launch_of(program);
        if (!pretend || pretend->supported) fail("a move ends on no face and no pretend face");
        return *pretend;
    }

    // All of it but the places it goes between.
    PlaceMove move_of(const Scene& scene, const AnchorScene& anchors, const Program& program, MovementChoice choice,
                      const Reached& here, const Launch& launch, const Launch& end) const {
        const std::int64_t before = here.program->profile.duration;  // the ticks to get here, no part of the move
        PlaceMove m;
        const bool stays = end == launch;
        m.ticks = program.profile.duration - before;
        m.name = name_of(choice, stays);
        m.run = stays && m.ticks == 1 && !choice.profile.jump.at(0);
        for (const auto& [tick, face] : anchors.visits(program))
            if ((!before || tick > before) && face != (m.visits.empty() ? launch.face : m.visits.back().face))
                m.visits.push_back({tick - before, face}), m.anchors.push_back(anchor_of(face));
        const Preparation ready = gate_prepare(scene, geometry_, program, false);
        const Coefficients compiled = compile_coefficients(coefficient_request(ready.route, ready.plan));
        m.pushes.assign(compiled.magnitude.begin() + before, compiled.magnitude.end());
        m.frictions.assign(compiled.friction.begin() + before, compiled.friction.end());
        m.limits = limits_of(choice);
        m.choice = std::make_shared<const MovementChoice>(std::move(choice));
        return m;
    }

    // The way a move lets the next one begin: its own last tick, cut off as a move of one tick.
    Arrival arrival_of(const PlaceMove& m, const Program& program, const Launch& from, const Launch& end) const {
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

        auto before = std::make_shared<Program>(standing(scene_, end.face));
        before->initial = ScalarState{whole.grounded[at], whole.position[at], false, whole.velocity[at]};
        // A landing drops first and moves after, so any height above the face is the same tick. The least one can't be
        // inside something higher up, where no real fall comes from.
        if (!whole.grounded[at] && !steps) before->initial = {false, end.feet + kAboveTheFace, false, -kRestFall};
        before->profile.position = {before->initial.position};
        before->profile.velocity = {before->initial.velocity};
        before->profile.grounded = {before->initial.on_ground};
        before->terminal_support.reset();

        std::optional<MovementChoice> tick = last_tick(*m.choice, before->initial, from.face, out);
        const std::optional<Program> again = tick ? append_choice(*before, *tick) : std::nullopt;
        if (!again || again->profile.position.back() != whole.position.back() || !again->profile.grounded.back() || out.over.empty())
            fail("a move's last tick doesn't stand alone: " + m.name + " from " + from.face + " to " + end.face);

        for (std::size_t a = 0; a < 2; ++a) {  // where the move leaves a side open
            double low = kOpen, high = -kOpen;
            for (const Rect& r : geometry_.face(out.over).regions)
                low = std::min(low, r[a] - kPastTheFace), high = std::max(high, r[a + 2] + kPastTheFace);
            if (!std::isfinite(out.stood[a])) out.stood[a] = low;
            if (!std::isfinite(out.stood[a + 2])) out.stood[a + 2] = high;
        }
        if (steps && end.supported) {
            // A step may start past the lower face's edge, where the scene check can't begin, and a blip where no real
            // fall comes from. The program begins after the step instead, on the higher face; the solve still has the
            // step's tick, so no start is lost.
            if (!std::all_of(out.begin.begin(), out.begin.end(), [](double v) { return std::isfinite(v); }))
                fail("a step ends anywhere: " + m.name + " from " + from.face + " to " + end.face);
            out.over = end.face;
            out.program = std::make_shared<const Program>(standing(scene_, end.face));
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
                    out_.passing[static_cast<std::size_t>(anchor)].push_back({id, before, *after, m.visits[v].tick});
        }
    }

    const Scene& scene_;
    const SceneGeometry& geometry_;
    const PlaceMap& map_;
    const std::function<void()> check_;
    const bool every_backward_;
    std::map<std::tuple<int, std::vector<PlaceMove::Hit>, std::vector<PressedTick>>, int> planned_;  // moves with hits and presses, by the plain one
    std::map<std::string, int> anchor_;
    std::map<Launch, int> ids_;       // of the places
    std::vector<bool> listed_;        // by place
    std::map<int, Reached> pretend_;  // by place, for the pretend faces
    int arrivals_ = 0;                // worked out so far
    PlaceMoves out_;
};

MoveLister::MoveLister(const Scene& scene, const std::vector<std::string>& anchors, const PlaceMap& map, std::function<void()> check,
                       bool every_backward)
    : lister_(std::make_unique<Lister>(scene, anchors, map, std::move(check), every_backward)) {}
MoveLister::~MoveLister() = default;
const PlaceMoves& MoveLister::all() const { return lister_->all(); }
bool MoveLister::listed(int place) const { return lister_->listed(place); }
std::set<int> MoveLister::list(int place) { return lister_->list(place); }
int MoveLister::with_hit(int move, const PlaceMove::Hit& hit) { return lister_->with_hit(move, hit); }
int MoveLister::with_press(int move, const PressedTick& press) { return lister_->with_press(move, press); }
PlaceMoves MoveLister::take() { return lister_->take(); }

double PlaceMove::Hit::least() const {
    const auto a = static_cast<std::size_t>(axis);
    return std::max(0., direction > 0 ? ends[a] - plane : plane - ends[a + 2]) + kSolverMargin;
}
double PlaceMove::Hit::most() const {
    const auto a = static_cast<std::size_t>(axis);
    return (direction > 0 ? ends[a + 2] - plane : plane - ends[a]) - kSolverMargin;
}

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
        add(m.name + (m.from == m.to ? "" : onto(all.place(m.to))));
    }
    add_runs();
    return out;
}

}  // namespace pkc::backward
