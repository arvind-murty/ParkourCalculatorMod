// Planned wall hits: the walls a tick can end on, the hits that make a failing run work, and how fast one lets a player arrive.
#include "pkc/search/backward/wall_hits.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <optional>

#include "../../schema.hpp"
#include "arrival_groups.hpp"
#include "pkc/numerics/disk.hpp"
#include "pkc/search/backward/limits.hpp"
#include "pkc/search/backward/list_repair.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "pkc/vertical.hpp"
#include "pkc/work.hpp"

namespace pkc::backward {
namespace {

using Hit = PlaceMove::Hit;

constexpr double kRound = 1e-7;       // room for rounding in the arithmetic, so it never says no too soon
constexpr int kTries = 1000;          // ListRepair::tries with a hit: undecided counts as working, and the search judges it on
constexpr int kMostRounds = 40;       // of raising arrivals

// Where a player can be on one axis, or how fast.
struct Span {
    double low, high;
    bool empty() const { return low > high + kRound; }
};
struct Walk {
    Span at{0, 0}, speed{0, 0};
};

// Whether a tick can go past a wall it starts in front of, by `past` or more.
bool gets_past(const Walk& w, double push, int direction, double plane, double past) {
    return direction > 0 ? w.at.low <= plane + kRound && std::min(w.at.high, plane) + w.speed.high + push >= plane + past - kRound
                         : w.at.high >= plane - kRound && std::max(w.at.low, plane) + w.speed.low - push <= plane - past + kRound;
}

// One tick on, each axis with the whole push for itself. False: nowhere to be.
bool go_on(const TickProblem& p, std::size_t a, std::size_t t, Walk& w) {
    const double low = p.low[a][t + 1], high = p.high[a][t + 1];
    for (const TickProblem::Stop& s : p.stops)
        if (s.tick == static_cast<std::int64_t>(t) && s.axis == static_cast<int>(a)) {
            if (!gets_past(w, p.radius[t], s.direction, s.plane, s.past)) return false;
            w = {{s.plane, s.plane}, {0, 0}};
            return s.plane >= low - kRound && s.plane <= high + kRound;
        }
    Span moved{w.speed.low - p.radius[t], w.speed.high + p.radius[t]};
    const Span to{std::max(w.at.low + moved.low, low), std::min(w.at.high + moved.high, high)};
    moved = {std::max(moved.low, to.low - w.at.high), std::min(moved.high, to.high - w.at.low)};
    w = {to, {moved.low * p.friction[t], moved.high * p.friction[t]}};
    return !to.empty();
}

// Each axis of a list by itself, tick by tick.
struct Reach {
    std::vector<Walk> by_state;
    std::size_t dead = 0;  // the first state with none; past the last: none

    Reach(const TickProblem& p, std::size_t a) : by_state{{}}, dead(p.radius.size() + 1) {
        Walk w;
        for (std::size_t t = 0; t < p.radius.size(); ++t) {
            const bool on = go_on(p, a, t, w);
            by_state.push_back(w);
            if (on) continue;
            dead = t + 1;
            break;
        }
    }
};

struct Base {  // a list from a group of ways to arrive
    ListProblem problem;
    std::array<Reach, 2> reach;
    int group;
    Base(ListProblem p, int g) : problem(std::move(p)), reach{Reach(problem.ticks, 0), Reach(problem.ticks, 1)}, group(g) {}
};

// The limits of the state a hit on tick `T` ends in, on its axis, without those only in front of the wall.
Span on_the_wall(const PlaceMoves& all, const std::vector<int>& run, std::size_t T, const Hit& h) {
    Span out{-kOpen, kOpen};
    std::int64_t state = static_cast<std::int64_t>(T + 1 - kMadeUp);  // counted from each move's start; its rows can reach past its end
    for (const int id : run) {
        for (const Limit& l : all.move(id).limits) {
            if (l.axis != h.axis || l.state != state) continue;
            if (!in_front_of(h, l.low, false)) out.low = std::max(out.low, l.low);
            if (!in_front_of(h, l.high, true)) out.high = std::min(out.high, l.high);
        }
        if ((state -= all.move(id).ticks) < 0) break;
    }
    return out;
}

// Where between `low` and `high` the player can be on an axis, when tick T begins (`state` T) or ends (T + 1). `corner`: the tick's other
// hit, in an inner corner. Ending on a wall, the player is right where the other one ends, no margin off (RowHits::on_the_walls).
std::optional<Span> may_be(const Base& base, std::size_t T, std::size_t state, std::size_t axis, double low, double high, const Hit* corner) {
    const double from = base.problem.origin[axis];
    const auto stops_here = [&](const TickProblem::Stop& s) { return s.tick == static_cast<std::int64_t>(T) && s.axis == static_cast<int>(axis); };
    const std::vector<TickProblem::Stop>& stops = base.problem.ticks.stops;  // of the hits the run has already
    const bool meets = state == T + 1 && corner && corner->axis == static_cast<int>(axis);
    if (!meets && base.reach[axis].dead <= state) return std::nullopt;
    const bool on_a_wall = meets || (state == T + 1 && std::any_of(stops.begin(), stops.end(), stops_here));
    const Span at = meets ? Span{corner->plane - from, corner->plane - from} : base.reach[axis].by_state[state].at;
    const double margin = on_a_wall ? 0. : kSolverMargin;
    const Span out{std::max(at.low, low + margin - from), std::min(at.high, high - margin - from)};
    return out.empty() ? std::nullopt : std::optional(out);
}

// Between the wall's two ends when the tick meets it, on the other axis (Lister::add_hit).
std::optional<Span> along_the_wall(const Base& base, std::size_t T, const Hit& h, const Hit* corner = nullptr) {
    return may_be(base, T, h.axis == 0 ? T : T + 1, static_cast<std::size_t>(1 - h.axis), h.low, h.high, corner);
}

// Whether the tick can start or end under the ceiling the hit needs, if any (Lister::add_hit).
bool under_the_ceiling(const Base& base, std::size_t T, const Hit& h, const Hit* corner) {
    for (std::size_t a = 0; h.under && a < 2; ++a)
        if (!may_be(base, T, T +static_cast<std::size_t>(h.under_at(static_cast<int>(a)) - h.tick), a, (*h.under)[a], (*h.under)[a + 2], corner)) return false;
    return true;
}

// Each axis for itself: can the player get past the plane on tick T of a run, and from rest there meet the later limits? With `corner`
// the tick's other hit stops the other axis, which then is that one's to ask.
bool may_hit(const PlaceMoves& all, const std::vector<int>& run, const Base& base, std::size_t T, const Hit& h, const Hit* corner = nullptr) {
    const TickProblem& p = base.problem.ticks;
    const auto a = static_cast<std::size_t>(h.axis);
    if (base.reach[1 - a].dead <= (corner ? T : p.radius.size()) || base.reach[a].dead <= T) return false;
    const double plane = h.plane - base.problem.origin[a];
    if (!gets_past(base.reach[a].by_state[T], p.radius[T], h.direction, plane, h.past.value_or(kSolverMargin))) return false;
    if (!under_the_ceiling(base, T, h, corner) || !along_the_wall(base, T, h, corner)) return false;
    const Span wall = on_the_wall(all, run, T, h);  // last of these: it goes through the whole run's limits
    if (h.plane < wall.low - kRound || h.plane > wall.high + kRound) return false;
    Walk w{{plane, plane}, {0, 0}};
    for (std::size_t t = T + 1; t < p.radius.size(); ++t)
        if (!go_on(p, a, t, w)) return false;
    return true;
}

// A tick's hits that are asked for as one: one wall, or both of an inner corner.
struct TickHits {
    Hit one;
    std::optional<Hit> corner;  // facing z, where `one` faces x
};
bool may_hit(const PlaceMoves& all, const std::vector<int>& run, const Base& base, std::size_t T, const TickHits& h) {
    if (!h.corner) return may_hit(all, run, base, T, h.one);
    return may_hit(all, run, base, T, h.one, &*h.corner) && may_hit(all, run, base, T, *h.corner, &h.one);
}

}  // namespace

std::vector<int> rescued(std::vector<int> run, const Rescue& by) {
    run.at(by.at) = by.with;
    return run;
}

class WallHits::Asking {
public:
    Asking(const Scene& scene, MoveLister& lister, ListSolver& solver, std::function<double(int)> fastest, std::function<void()> check,
           std::function<void()> before_solve, Counts& counts)
        : scene_(scene), lister_(lister), all_(lister.all()), solver_(solver), fastest_(std::move(fastest)), check_(std::move(check)), before_solve_(std::move(before_solve)), counts_(counts),
          player_({all_.player_start}) {
        for (Face& f : scene_geometry(scene).all_faces())
            if (f.axis != 1 && !f.floor_edge) walls_.push_back(std::move(f));
        std::map<double, std::vector<NumBox>> undersides;
        for (const NumBox& b : scene_geometry(scene).boxes()) undersides[b[1]].push_back({b[0], b[1], b[2], b[3], b[1], b[5]});
        for (const auto& [height, blocks] : undersides)
            for (const NumBox& b : merged(blocks)) ceilings_[height].push_back({b[0], b[2], b[3], b[5]});
        for (const Face& f : walls_)
            for (const Rect& r : f.cover) undersides_.insert(r[f.axis == 0 ? 0 : 1]);
    }

    // The hits on `wall`, which stops a player at a ceiling's height but not .6 higher everywhere, only in its parts `tall`: what a tick
    // has to do for the ceiling over `r` to keep the lift that low. X moves before Z, so the lifted player meets a wall facing x at the
    // z the tick starts with and one facing z at the x it ends with. A ceiling the tick falls `below` is only met from in front of it,
    // and one it rises `past` is only gone round.
    static void under_a_ceiling(const Hit& wall, const std::vector<Hit>& tall, const Rect& r, bool below, bool past, std::vector<Hit>& out) {
        const auto a = static_cast<std::size_t>(wall.axis);
        const bool up = wall.direction > 0;
        const double behind = up ? r[a] - wall.plane : wall.plane - r[a + 2];  // where the ceiling begins, behind the wall's plane
        const auto add = [&](Hit h, bool ends, double from_far, double to_near, std::optional<Rect> part = std::nullopt) {
            Region under = part.value_or(r);
            under[up ? a : a + 2] = from_far, under[up ? a + 2 : a] = to_near;
            h.under = under, h.ends_under = ends;
            if (behind > 0) h.past = behind + kSolverMargin;
            out.push_back(std::move(h));
        };
        const double far = up ? -kOpen : kOpen, first = up ? r[a] : r[a + 2];
        const double last = up ? (r[a + 2] < wall.plane ? r[a + 2] : kOpen) : (r[a] > wall.plane ? r[a] : -kOpen);  // every tick starts in front of the wall
        if (behind < 0 && past) {
            for (const Hit& h : tall)
                if (a == 1 || !std::isinf(last)) add(h, a == 0, far, last);
            return;
        }
        if (behind < 0) {
            // From in front of the ceiling the player lifted by .6 runs into its side, so they are stopped from there too.
            if (a == 0) add(wall, false, far, below ? first : last);
            else add(wall, true, far, first);
            if (a == 1 && !below) add(wall, false, first, last);
            // From beside it their x ends at that side, so a wall facing z has to stop them there, and go on past it.
            for (const Hit& h : tall) {
                if (a == 0) break;
                const double tick = reach_radius(Takeoff::jump, 1);
                if (h.low < r[0] && r[0] <= h.high) add(wall, true, first, last, Rect{r[0], r[1], std::min(r[2], r[0] + tick), r[3]});
                if (h.low <= r[2] && r[2] < h.high) add(wall, true, first, last, Rect{std::max(r[0], r[2] - tick), r[1], r[2], r[3]});
            }
        }
        if (below) return;
        for (const Hit& h : tall) {
            // Right under a ceiling that begins at the wall's plane the two are one wall, and what one in front of it does is above.
            if (a == 1 || behind > 0) add(h, false, far, last);
            if (a == 0 || behind > 0) add(h, true, far, last);
        }
    }

    // The hits on `low`, which the game lifts the player past from `from`: for each wall that can take more from them on the other axis
    // then. X moves before Z, so one facing z is met at the x past the low wall, one facing x at the z the tick starts with. The tick
    // starts in front of that wall too and would go past it.
    void beside_a_taller_wall(const Hit& low, double from, double to, std::vector<Hit>& out) {
        std::set<std::pair<double, int>> asked;  // planes and directions: a wall stands at more than one height
        std::vector<double> lifts{from + kStepHeight};
        for (auto over = ceilings_.lower_bound(from); over != ceilings_.end() && over->first < from + kStepHeight; ++over) lifts.push_back(over->first);
        const double tick = reach_radius(Takeoff::jump, 1);
        for (const double lift : lifts)
            for (const Hit& tall : lines_at(lift))
                if (tall.axis != low.axis && low.low - tick < tall.plane && tall.plane < low.high + tick && asked.insert({tall.plane, tall.direction}).second)
                    beside(low, tall.plane, tall.direction, from, to, out);
    }

    // The same for the walls in one plane. Parts of both walls that touch can have other heights and hang, and the game does something else
    // at each. So both are cut wherever a block near begins or ends, and each pair of pieces is asked for itself: something has to stop the
    // player at a height the game may lift them to over the start, and at one it may over the whole way. If the taller piece hangs, the
    // way goes under it, so that second height is no more than where it begins.
    void beside(const Hit& low, double plane, int direction, double from, double to, std::vector<Hit>& out) {
        const auto a = static_cast<std::size_t>(low.axis), b = 1 - a;
        const double tick = reach_radius(Takeoff::jump, 1), top = from + kStepHeight;
        // Where the tick is along each wall when it meets it.
        const double beside_low = a == 0 ? plane - direction * tick : plane + direction * tick, beside_tall = a == 0 ? low.plane + low.direction * tick : low.plane - low.direction * tick;
        const Span along_low{std::max(low.low, std::min(plane, beside_low)), std::min(low.high, std::max(plane, beside_low))};
        const Span along_tall{std::min(low.plane, beside_tall), std::max(low.plane, beside_tall)};
        if (along_low.low >= along_low.high) return;
        std::vector<const NumBox*> blocks;
        for (const NumBox& box : scene_geometry(scene_).boxes()) {
            const auto touches = [&](std::size_t axis, double at) { return box[axis ? 2 : 0] <= at + tick && at - tick <= box[axis ? 5 : 3]; };
            if (box[1] < top && box[4] > std::min(from, to) && touches(a, low.plane) && touches(b, plane)) blocks.push_back(&box);
        }
        std::vector<double> lifts{top}, cuts_low{along_low.low, along_low.high}, cuts_tall{along_tall.low, along_tall.high};
        for (const NumBox* box : blocks) {
            if ((*box)[1] >= from) lifts.push_back((*box)[1]);
            for (const std::size_t end : {0, 3}) {
                if (const double at = (*box)[end + (b ? 2 : 0)]; at > along_low.low && at < along_low.high) cuts_low.push_back(at);
                if (const double at = (*box)[end + (a ? 2 : 0)]; at > along_tall.low && at < along_tall.high) cuts_tall.push_back(at);
            }
        }
        for (std::vector<double>* sorted : {&lifts, &cuts_low, &cuts_tall}) {
            std::sort(sorted->begin(), sorted->end());
            sorted->erase(std::unique(sorted->begin(), sorted->end()), sorted->end());
        }
        // A stretch of a wall with the same sides at the same heights all along: those in the wall's plane and up to a tick in front of it,
        // and the ceilings over it.
        struct Side {
            double in_front, begins, ends;  // heights of the feet
            bool operator==(const Side& o) const { return in_front == o.in_front && begins == o.begins && ends == o.ends; }
            bool operator<(const Side& o) const { return std::tie(in_front, begins, ends) < std::tie(o.in_front, o.begins, o.ends); }
            bool stops(double feet) const { return begins < feet && feet < ends; }
        };
        struct Piece {
            double low, high;
            std::set<Side> sides;
        };
        const auto pieces = [&](const std::vector<double>& cuts, std::size_t axis, int way, double wall) {
            const std::size_t side = (axis ? 2 : 0) + (way > 0 ? 0 : 3), other = axis ? 0 : 2;
            std::vector<Piece> found;
            for (std::size_t i = 1; i < cuts.size(); ++i) {
                const double at = (cuts[i - 1] + cuts[i]) / 2;
                Piece piece{cuts[i - 1], cuts[i], {}};
                for (const NumBox* box : blocks) {
                    if (at <= (*box)[other] || (*box)[other + 3] <= at) continue;
                    const double in_front = way * (wall - (*box)[side]);
                    if (in_front >= 0 && in_front <= tick) piece.sides.insert({in_front, (*box)[1], (*box)[4]});
                    else if ((*box)[1] >= from) piece.sides.insert({kOpen, (*box)[1], (*box)[4]});
                }
                if (!found.empty() && found.back().sides == piece.sides) found.back().high = piece.high;
                else found.push_back(std::move(piece));
            }
            return found;
        };
        const std::vector<Piece> talls = pieces(cuts_tall, b, direction, plane);
        for (const Piece& part : pieces(cuts_low, a, low.direction, low.plane))
            for (const Piece& tall : talls) {
                // The plain move has to get past the taller wall: at the low one where that faces x, and right from the start else.
                const double x_or_z = a == 0 ? low.plane : (tall.low + tall.high) / 2;
                const std::size_t side = (b ? 2 : 0) + (direction > 0 ? 0 : 3), other = b ? 0 : 2;
                if (std::any_of(blocks.begin(), blocks.end(), [&](const NumBox* box) {
                        return (*box)[side] == plane && (*box)[1] < to && to < (*box)[4] && (*box)[other] < x_or_z && x_or_z < (*box)[other + 3];
                    }))
                    continue;
                // One in front of the taller wall counts when the tick starts before it. At a low wall facing x that is known.
                const double starts = a == 0 ? direction * (plane - (direction > 0 ? part.high : part.low)) : kOpen;
                double hangs = kOpen;
                for (const Side& s : tall.sides)
                    if (s.in_front == 0 && s.begins >= from) hangs = std::min(hangs, s.begins);
                bool itself = false, over_the_way = false;
                for (const double lift : lifts) {
                    const auto stops = [&](const Side& s) { return s.in_front <= tick && s.stops(lift); };
                    const bool there = std::any_of(tall.sides.begin(), tall.sides.end(), [&](const Side& s) { return s.in_front == 0 && s.stops(lift); });
                    itself = itself || there;
                    over_the_way = over_the_way || (lift <= hangs && (there || std::any_of(part.sides.begin(), part.sides.end(), stops) ||
                                                                      std::any_of(tall.sides.begin(), tall.sides.end(), [&](const Side& s) { return s.in_front <= starts && stops(s); })));
                }
                if (!itself || !over_the_way) continue;
                Hit h = low;
                h.low = part.low, h.high = part.high;
                Region under{-kOpen, -kOpen, kOpen, kOpen};
                under[direction > 0 ? b : b + 2] = plane;
                if (a == 0) {
                    const double begins = low.direction > 0 ? tall.low - low.plane : low.plane - tall.high;
                    if (begins > 0) h.past = begins + kSolverMargin;
                } else {
                    under[a] = tall.low, under[a + 2] = tall.high;
                }
                h.under = under, h.ends_under = h.may_step = true;
                out.push_back(std::move(h));
            }
    }

    // The hits on `wall`, which only two ceilings together make one: the one over `r` holds the lift over the whole way down, so that it
    // meets the wall, and the lift over the start, .6 up, runs into the side of another before it comes to the wall, one of `sides`. So the
    // tick starts in front of that side and level with it, and starts or ends under the first ceiling.
    static void under_two_ceilings(const Hit& wall, const std::vector<Hit>& sides, const Rect& r, std::vector<Hit>& out) {
        const auto a = static_cast<std::size_t>(wall.axis);
        const bool up = wall.direction > 0;
        for (const Hit& side : sides) {
            const double in_front = wall.direction * (wall.plane - side.plane);
            if (side.axis != wall.axis || side.direction != wall.direction || in_front <= 0 || in_front > reach_radius(Takeoff::jump, 1)) continue;
            Hit h = wall;
            h.low = std::max(wall.low, side.low), h.high = std::min(wall.high, side.high);
            if (h.low >= h.high) continue;
            const double behind = up ? r[a] - wall.plane : wall.plane - r[a + 2];  // where the first ceiling begins, behind the wall's plane
            if (behind > 0) h.past = behind + kSolverMargin;
            Region under = r;
            under[up ? a : a + 2] = up ? -kOpen : kOpen;
            under[up ? a + 2 : a] = up ? std::min(side.plane, r[a + 2]) : std::max(side.plane, r[a]);
            h.under = under;
            for (const bool ends : {false, true}) h.ends_under = ends, out.push_back(h);
        }
    }

    std::vector<Hit> on_tick(const PlaceMove& move, std::int64_t tick) {
        const Profile& p = move.choice->profile;
        const auto s = static_cast<std::size_t>(tick);
        const auto event = std::find_if(p.case_events.begin(), p.case_events.end(), [&](const CaseEvent& e) { return e.input == tick; });
        const bool any = event != p.case_events.end();
        const bool steps = any && event->movement_case != MovementCase::ceiling_hit && event->movement_case != MovementCase::grind;
        // What of the walls stands at this height too.
        const auto also_at = [&](const std::vector<Hit>& walls, double feet) {
            std::vector<Hit> both;
            for (const Hit& a : walls)
                for (const Hit& b : lines_at(feet)) {
                    if (a.axis != b.axis || a.direction != b.direction || a.plane != b.plane) continue;
                    Hit h = a;
                    h.low = std::max(a.low, b.low), h.high = std::min(a.high, b.high);
                    if (h.low < h.high) both.push_back(std::move(h));
                }
            return both;
        };
        const double from = p.position.at(s), to = p.position.at(s + 1);
        std::vector<Hit> out;
        if (!steps && !p.grounded.at(s) && !p.grounded.at(s + 1)) {
            out = lines_at(to);
        } else {
            // StaticScene::move also tries the way from two heights above where the tick starts, and takes one that goes farther: as high
            // as there is room over the start, and up to the lowest underside over the whole way. So the player has to be stopped at
            // both. A wall itself has such an underside where it begins above the head or above a gap.
            const auto stops_at = [&](double top) {
                std::vector<Hit> walls = lines_at(steps ? top : to);
                for (auto under = undersides_.lower_bound(from); under != undersides_.end() && *under < top; ++under) walls = also_at(walls, *under);
                return also_at(walls, top);
            };
            out = stops_at(from + kStepHeight);
            const std::size_t anywhere = out.size();
            const auto same_wall = [](const Hit& h, const Hit& o) { return h.axis == o.axis && h.direction == o.direction && h.plane == o.plane; };
            const auto stops_anyway = [&](const Hit& wall) {
                return std::any_of(out.begin(), out.begin() + static_cast<std::ptrdiff_t>(anywhere), [&](const Hit& h) { return same_wall(h, wall) && h.low <= wall.low && wall.high <= h.high; });
            };
            for (auto over = ceilings_.lower_bound(steps ? to : std::min(from, to)); over != ceilings_.end() && over->first < from + kStepHeight; ++over) {
                const bool below = over->first < from;  // where the tick starts: a landing goes under it, the lifted player into its side
                for (const Hit& wall : below ? lines_at(to) : stops_at(over->first)) {
                    if (stops_anyway(wall)) continue;
                    // Where it stops them .6 higher as well, a way anywhere under the ceiling is enough.
                    std::vector<Hit> tall = also_at({wall}, from + kStepHeight);
                    // Under a ceiling the tick falls below, no lift is held down by it: a gap in the wall counts there too.
                    if (below) tall.clear(), std::copy_if(out.begin(), out.begin() + static_cast<std::ptrdiff_t>(anywhere), std::back_inserter(tall), [&](const Hit& h) { return same_wall(h, wall); });
                    for (const Rect& r : over->second) {
                        under_a_ceiling(wall, tall, r, below, over->first < to, out);
                        if (!below) under_two_ceilings(wall, lines_at(from + kStepHeight), r, out);
                    }
                }
            }
            if (!steps) {
                std::vector<Hit> low;
                for (const Hit& wall : lines_at(to))
                    if (!stops_anyway(wall)) beside_a_taller_wall(wall, from, to, low);
                out.insert(out.end(), low.begin(), low.end());
            }
        }
        for (Hit& h : out) h.tick = tick;
        const auto taken = [&](const Hit& h) {
            return std::any_of(move.hits.begin(), move.hits.end(), [&](const Hit& o) { return o.tick == h.tick && o.axis == h.axis; });
        };
        out.erase(std::remove_if(out.begin(), out.end(), taken), out.end());
        return out;
    }

    std::vector<Rescue> rescue(const std::vector<int>& run, const Begin& begin) {
        Answer& known = answers_[{begin.players_start, run}];
        const int newest = newest_arrival(begin);
        if (known.speed == begin.speed && known.newest == newest) return known.by;
        const double began = seconds_now();
        const bool first = known.speed < 0;
        std::vector<Rescue> out;
        const bool by_the_scene = solver_.possible(run, begin);
        for (const Rescue& r : in_the_open(run, begin))
            if (by_the_scene ? past_the_scene_in_parts(run, r, begin) : past_the_scene(rescued(run, r), begin)) out.push_back(r);
        counts_.runs += first;
        if (first) counts_.rescued += !out.empty();
        counts_.seconds += seconds_now() - began;
        known = {begin.speed, newest, out};
        return out;
    }
    std::vector<Rescue> in_open_air(const std::vector<int>& run, const Begin& begin) {
        Answer& known = open_answers_[{begin.players_start, run}];
        const int newest = newest_arrival(begin);
        if (known.speed == begin.speed && known.newest == newest) return known.by;
        const double began = seconds_now();
        known = {begin.speed, newest, in_the_open(run, begin)};
        counts_.seconds += seconds_now() - began;
        return known.by;
    }
    bool hopeless(const std::vector<int>& run, const Begin& begin) const {
        const auto known = answers_.find({begin.players_start, run});
        return known != answers_.end() && known->second.speed == begin.speed && known->second.newest == newest_arrival(begin) && known->second.by.empty();
    }

    void raise(std::vector<double>& fastest, const std::set<int>& without, const std::map<int, std::vector<int>>& alone);

private:
    // An answer holds for a faster start (yes) or a slower one with no other way to arrive (no).
    struct Known {
        double yes = INFINITY, no = -1.;
        int newest = 0;  // newest_arrival, of the no
        std::optional<bool> at(double speed, int arrival) const {
            if (speed >= yes) return true;
            return speed <= no && arrival == newest ? std::optional(false) : std::nullopt;
        }
        bool learn(bool works, double speed, int arrival) {
            if (works) yes = std::min(yes, speed);
            else no = newest == arrival ? std::max(no, speed) : speed, newest = arrival;
            return works;
        }
    };
    struct Answer {
        double speed = -1.;
        int newest = 0;
        std::vector<Rescue> by;
    };
    using Key = std::pair<bool, std::vector<int>>;  // from the player's own start; the moves

    // Wall parts in one plane that touch at this height, as hits on tick 0.
    const std::vector<Hit>& lines_at(double feet) {
        const auto [known, fresh] = lines_.try_emplace(feet);
        if (!fresh) return known->second;
        std::vector<Hit> parts;
        for (const Face& f : walls_) {
            const std::size_t y = f.axis == 0 ? 0 : 1, along = 1 - y;
            for (std::size_t i = 0; i < f.cover.size(); ++i) {
                // Exactly at a closed edge the player touches it: feet on a floor the wall stands on.
                const Rect& r = f.cover[i];
                const std::array<bool, 4>& closed = f.closed[i];
                if ((feet > r[y] || (closed[y] && feet == r[y])) && (feet < r[y + 2] || (closed[y + 2] && feet == r[y + 2])))
                    parts.push_back({0, f.axis == 0 ? 0 : 1, static_cast<int>(-f.sign), f.plane, r[along], r[along + 2], f.name});
            }
        }
        std::sort(parts.begin(), parts.end());
        for (Hit& part : parts) {
            Hit* before = known->second.empty() ? nullptr : &known->second.back();
            if (before && before->axis == part.axis && before->direction == part.direction && before->plane == part.plane && part.low <= before->high)
                before->high = std::max(before->high, part.high);
            else
                known->second.push_back(std::move(part));
        }
        return known->second;
    }

    // The number of the way to arrive there that was added last. It tells whether there is a new one, which their count doesn't: one
    // takes the place of those it allows all of.
    int newest_arrival(const Begin& begin) const {
        int out = 0;
        for (const Arrival& a : solver_.arrivals(begin)) out = std::max(out, a.number);
        return out;
    }

    // on_tick of a listed move, and its walls that meet in an inner corner in front of the player; worked out once.
    const std::vector<TickHits>& hits_on(int id, std::int64_t tick) {
        const auto [known, fresh] = on_ticks_.try_emplace({id, tick});
        if (!fresh) return known->second;
        const std::vector<Hit> walls = on_tick(all_.move(id), tick);
        for (const Hit& h : walls) known->second.push_back({h, std::nullopt});
        // X moves first, so the player comes to the wall facing x in front of the other, and to that one where the first has its plane.
        for (const Hit& x : walls)
            for (const Hit& z : walls)
                if (x.axis == 0 && z.axis == 1 && z.low - kRound <= x.plane && x.plane <= z.high + kRound && (z.direction > 0 ? x.low < z.plane : z.plane < x.high))
                    known->second.push_back({x, z});
        return known->second;
    }
    int with_hits(int move, const TickHits& h) {
        const int with = lister_.with_hit(move, h.one);
        return h.corner ? lister_.with_hit(with, *h.corner) : with;
    }

    const Groups& groups_of(const Begin& begin) {
        if (begin.players_start) return player_;
        const int newest = newest_arrival(begin);
        auto known = groups_.find(begin.place);
        if (known != groups_.end() && known->second.first != newest) groups_.erase(known), known = groups_.end();
        if (known == groups_.end()) known = groups_.emplace(begin.place, std::pair{newest, Groups(solver_.arrivals(begin))}).first;
        return known->second.second;
    }

    // Where the part of a run from its move `at` on begins.
    Begin begin_of(const std::vector<int>& run, std::size_t at, const Begin& begin) const {
        if (at == 0) return begin;
        const int place = all_.move(run[at]).from;
        return {place, fastest_(place)};
    }

    bool solves(const std::vector<int>& moves, const Arrival& around, double speed) {
        const ListProblem problem = list_problem(all_, moves, around, speed);
        for (std::size_t a = 0; a < 2; ++a)
            for (std::size_t s = 0; s < problem.ticks.low[a].size(); ++s)
                if (problem.ticks.low[a][s] > problem.ticks.high[a][s]) return false;
        check_();
        // Why these moves are impossible with one hit is often why they are with the next: the proof is tried first. A single place
        // has a problem of its own, without the ticks in front, so its proof is for no other.
        std::vector<TickProofTerm>* proof = nullptr;
        if (!one_place(around)) {
            std::vector<int> plain = moves;
            for (int& id : plain)
                if (const int without = all_.move(id).plain; without >= 0) id = without;
            proof = &proofs_[std::move(plain)];
            if (!proof->empty() && proves_impossible(problem.ticks, *proof)) return ++counts_.proven, false;
        }
        ++counts_.solves;
        TickAnswer answer = solve_list(problem, around);
        if (answer.verdict != TickVerdict::infeasible) return true;
        if (proof) *proof = std::move(answer.proof);
        return false;
    }

    // Whether these moves are possible in open air: from the box around all ways to arrive of a group, or (`exact`) from any single
    // way.
    bool possible(const std::vector<int>& moves, const Begin& begin, bool exact) {
        Known& known = (exact ? whole_ : parts_)[{begin.players_start, moves}];
        const int newest = newest_arrival(begin);
        if (const std::optional<bool> answer = known.at(begin.speed, newest)) return *answer;
        const Groups& of = groups_of(begin);
        std::vector<int> stack = of.whole;
        bool works = false;
        while (!works && !stack.empty()) {
            const Groups::Group& g = of.groups[static_cast<std::size_t>(stack.back())];
            stack.pop_back();
            if (!solves(moves, g.around, begin.speed)) continue;
            if (exact && g.halves) stack.insert(stack.end(), g.halves->begin(), g.halves->end());
            else works = true;
        }
        return known.learn(works, begin.speed, newest);
    }

public:
    // The hits a player can come to by the arithmetic, and whose move is possible alone.
    std::vector<Rescue> in_reach(const std::vector<int>& run, const Begin& begin) {
        const Groups& ways = groups_of(begin);
        std::vector<Base> bases;
        for (const int group : ways.whole) bases.emplace_back(list_problem(all_, run, ways.groups[static_cast<std::size_t>(group)].around, begin.speed), group);
        std::vector<std::pair<std::size_t, TickHits>> asked;
        std::size_t start = kMadeUp;
        for (std::size_t j = 0; j < run.size(); ++j) {
            const PlaceMove& m = all_.move(run[j]);
            for (std::int64_t t = 0; t < m.ticks; ++t) {
                const std::size_t T = start + static_cast<std::size_t>(t);
                if (std::none_of(bases.begin(), bases.end(), [&](const Base& b) { return b.reach[0].dead > T && b.reach[1].dead > T; })) break;
                for (const TickHits& h : hits_on(run[j], t))
                    if (std::any_of(bases.begin(), bases.end(), [&](const Base& b) { return may_hit(all_, run, b, T, h); })) asked.push_back({j, h});
            }
            start += static_cast<std::size_t>(m.ticks);
        }
        std::vector<Rescue> out;
        for (const auto& [j, h] : asked) {
            const Rescue r{j, with_hits(run[j], h)};
            if (possible({r.with}, begin_of(run, j, begin), false)) out.push_back(r);
        }
        return out;
    }

private:
    // The hits that make the run possible in open air.
    std::vector<Rescue> in_the_open(const std::vector<int>& run, const Begin& begin) {
        std::vector<Rescue> out;
        for (const Rescue& r : in_reach(run, begin)) {
            const std::size_t j = r.at;
            const std::vector<int> moves = rescued(run, r);
            const auto from = moves.begin() + static_cast<std::ptrdiff_t>(j);
            // From the hit's move on, up to it, and the whole run from its single ways to arrive.
            if (j > 0 && !possible({from, moves.end()}, begin_of(run, j, begin), false)) continue;
            if (j + 1 < run.size() && !possible({moves.begin(), from + 1}, begin, false)) continue;
            if (possible(moves, begin, true)) out.push_back(r);
        }
        return out;
    }

    bool past_the_scene(const std::vector<int>& moves, const Begin& begin) {
        Known& known = scene_known_[{begin.players_start, moves}];
        const int newest = newest_arrival(begin);
        if (const std::optional<bool> answer = known.at(begin.speed, newest)) return *answer;
        ListRepair wanted;
        wanted.moves = moves, wanted.begin = begin, wanted.tries = kTries;
        wanted.unfinished = !begin.players_start;  // nothing comes in front of the player's own start
        const double began = seconds_now();
        ++counts_.repairs;
        const RepairedList repaired = repair_list(scene_, all_, solver_, wanted, before_solve_);
        counts_.repair_seconds += seconds_now() - began;
        count_undecided(counts_.undecided, moves, repaired);
        // At a low wall undecided nearly always means that the game steps, and following those lists costs far more than it finds.
        const auto may_step = [&](int id) { return std::any_of(all_.move(id).hits.begin(), all_.move(id).hits.end(), [](const Hit& h) { return h.may_step; }); };
        const bool follows = repaired.verdict == Verdict::undecided && std::none_of(moves.begin(), moves.end(), may_step);
        return known.learn(repaired.verdict == Verdict::clear || follows, begin.speed, newest);
    }

    // The same of a run that always hits something without the hit. Part of it always hitting makes the whole run hit, many runs
    // share their parts, and a short list's repair is cheap: so longer and longer around the hit, then the run.
    bool past_the_scene_in_parts(const std::vector<int>& run, const Rescue& r, const Begin& begin) {
        const std::vector<int> moves = rescued(run, r);
        const std::size_t at = r.at, size = moves.size();
        const auto stays = [&](std::size_t from, std::size_t to) {
            return past_the_scene({moves.begin() + static_cast<std::ptrdiff_t>(from), moves.begin() + static_cast<std::ptrdiff_t>(to)}, begin_of(run, from, begin));
        };
        if (!stays(at, at + 1)) return false;
        for (std::size_t many = 2; at + many < size; many *= 2)
            if (!stays(at, at + many)) return false;
        for (std::size_t many = 1; many < at; many *= 2)
            if (!stays(at - many, at + 1)) return false;
        if (at > 0 && at + 1 < size && !(stays(at, size) && stays(0, at + 1))) return false;
        return past_the_scene(moves, begin);
    }

    // The hits in a move that may let a player arrive faster than `limit`, by the direction it could be in and the groups of ways to
    // arrive it could be from. Arithmetic on each axis: the hit's is at rest on the wall, so only the ticks behind it give speed.
    struct Fast {
        int move;  // with the hit
        int direction;
        std::vector<int> groups;
    };
    std::vector<Fast> maybe_faster(int id, const Groups& of, double start, double limit) {
        const double between = std::cos(kPi / kDirections);
        const std::vector<int> alone{id};
        std::vector<Base> bases;
        for (const int group : of.whole) bases.emplace_back(list_problem(all_, alone, of.groups[static_cast<std::size_t>(group)].around, start), group);
        std::vector<Fast> out;
        for (std::int64_t t = 0; t < all_.move(id).ticks; ++t) {
            const std::size_t T = kMadeUp + static_cast<std::size_t>(t);
            for (const TickHits& h : hits_on(id, t)) {
                const auto a = static_cast<std::size_t>(h.one.axis), b = 1 - a;
                std::array<std::vector<int>, kDirections> groups;
                for (const Base& base : bases) {
                    if (!may_hit(all_, alone, base, T, h)) continue;
                    const TickProblem& p = base.problem.ticks;
                    const auto at_rest = [&](const Hit& wall) {
                        const double plane = wall.plane - base.problem.origin[static_cast<std::size_t>(wall.axis)];
                        return Walk{{plane, plane}, {0, 0}};
                    };
                    const std::size_t beside = a == 0 && !h.corner ? T : T + 1;
                    Walk on = at_rest(h.one), other = h.corner ? at_rest(*h.corner) : Walk{*along_the_wall(base, T, h.one), base.reach[b].by_state[beside].speed};
                    bool gets_there = true;
                    for (std::size_t s = T + 1; gets_there && s < p.radius.size(); ++s) gets_there = go_on(p, a, s, on);
                    for (std::size_t s = beside; gets_there && s < p.radius.size(); ++s) gets_there = go_on(p, b, s, other);
                    if (!gets_there) continue;
                    for (int d = 0; d < kDirections; ++d) {
                        const double angle = d * kPi / (kDirections / 2);
                        const std::array<double, 2> way{std::cos(angle), std::sin(angle)};
                        const double most = std::max(way[a] * on.speed.low, way[a] * on.speed.high) + std::max(way[b] * other.speed.low, way[b] * other.speed.high);
                        if (most / between + 1e-6 > limit) groups[static_cast<std::size_t>(d)].push_back(base.group);
                    }
                }
                for (int d = 0; d < kDirections; ++d)
                    if (std::vector<int>& some = groups[static_cast<std::size_t>(d)]; !some.empty()) out.push_back({with_hits(id, h), d, std::move(some)});
            }
        }
        return out;
    }

    const Scene& scene_;
    MoveLister& lister_;
    const PlaceMoves& all_;
    ListSolver& solver_;
    const std::function<double(int)> fastest_;
    const std::function<void()> check_, before_solve_;
    Counts& counts_;
    const Groups player_;  // the player's own start
    std::vector<Face> walls_;
    std::set<double> undersides_;  // the heights the walls' parts begin at
    std::map<double, std::vector<Rect>> ceilings_;  // every block's underside by height, as SceneGeometry::lowest_over sees them
    std::map<std::pair<int, std::int64_t>, std::vector<TickHits>> on_ticks_;  // by move and tick
    std::map<double, std::vector<Hit>> lines_;               // by the feet's height
    std::map<int, std::pair<int, Groups>> groups_;           // by place, with newest_arrival when they were made
    std::map<std::vector<int>, std::vector<TickProofTerm>> proofs_;  // by the moves without hits: of the last found impossible with one
    std::map<Key, Known> parts_, whole_, scene_known_;       // of lists with hits
    std::map<Key, Answer> answers_, open_answers_;           // of failing runs: rescue's and in_open_air's
    struct Raised {
        double start = -1., limit = INFINITY;
        int newest = 0;
    };
    std::map<int, Raised> raised_;  // by move: asked from `start`, no hit in it gave more than `limit`
    SolvedSpeeds speeds_;           // of moves with hits, and of others from a raised start
};

void WallHits::Asking::raise(std::vector<double>& fastest, const std::set<int>& without, const std::map<int, std::vector<int>>& alone) {
    const double began = seconds_now(), between = std::cos(kPi / kDirections);  // a direction between two of them gives up to this much more
    const auto at = [](int i) { return static_cast<std::size_t>(i); };
    const std::vector<double> plain = fastest;
    // Of one move from a group of ways to arrive, down to the single ones: the most in one direction when it is over `limit`, else 0.
    const auto over = [&](int move, const Groups& of, std::vector<int> groups, double start, int direction, double limit) {
        double most = 0.;
        while (!groups.empty()) {
            const Groups::Group& g = of.groups[at(groups.back())];
            groups.pop_back();
            check_();
            const double angle = direction * kPi / (kDirections / 2);
            const auto [known, fresh] = speeds_.most.try_emplace({move, angle, start, g.around.keeps, g.around.stood, g.around.begin});
            if (fresh) {
                const auto [verdict, speed] = most_speed(all_, move, g.around, start, angle);
                if (verdict != TickVerdict::undecided) known->second = verdict == TickVerdict::feasible ? speed : -1.;
            }
            if (known->second == -1.) continue;
            const double here = known->second ? *known->second / between + 1e-6 : kFastest;
            if (here <= std::max(most, limit)) continue;
            if (g.halves) groups.insert(groups.end(), g.halves->begin(), g.halves->end());
            else most = here;
        }
        return most;
    };
    std::set<int> from;  // the places raised in the round before
    for (int round = 0; round < kMostRounds && (round == 0 || !from.empty()); ++round) {
        std::map<int, double> more;
        for (int id = 0, moves = static_cast<int>(all_.moves.size()); id < moves; ++id) {
            const int off = all_.move(id).from, onto = all_.move(id).to;  // no reference to the move: more are made on the way
            if (all_.move(id).plain >= 0 || onto == all_.goal || (round && !from.count(off))) continue;
            const double limit = fastest[at(onto)], start = fastest[at(off)];
            if (limit >= kFastest) continue;
            const Begin begin{off, start};
            const Groups& of = groups_of(begin);
            double most = 0.;
            const auto every_way = [&](int move) {
                for (int d = 0; d < kDirections; ++d) most = std::max(most, over(move, of, of.whole, start, d, std::max(limit, most)));
            };
            if (without.count(id)) {
                if (const auto by = alone.find(id); by != alone.end())
                    for (const int move : by->second) every_way(move);
            } else {
                if (round) every_way(id);
                Raised& known = raised_[id];
                const int newest = newest_arrival(begin);
                if (start > known.start || limit < known.limit || newest != known.newest) {
                    double with_one = 0.;
                    for (const Fast& f : maybe_faster(id, of, start, limit)) with_one = std::max(with_one, over(f.move, of, f.groups, start, f.direction, std::max(limit, with_one)));
                    most = std::max(most, with_one);
                    known = with_one > 0. ? Raised{} : Raised{start, limit, newest};
                }
            }
            if (most > limit) more[onto] = std::max(more[onto], most);
        }
        from.clear();
        for (const auto& [place, speed] : more)
            if (const double to = std::min(kFastest, speed); to > fastest[at(place)]) fastest[at(place)] = to, from.insert(place);
    }
    if (!from.empty()) fastest.assign(fastest.size(), kFastest);  // still rising: no limit is known to hold
    for (std::size_t i = 0; i < plain.size(); ++i) counts_.raised += fastest[i] > plain[i] + 1e-5;
    counts_.raise_seconds += seconds_now() - began;
}

WallHits::WallHits(const Scene& scene, MoveLister& lister, ListSolver& solver, std::function<double(int)> fastest, std::function<void()> check,
                   std::function<void()> before_solve)
    : asking_(std::make_unique<Asking>(scene, lister, solver, std::move(fastest), std::move(check), std::move(before_solve), counts_)) {}
WallHits::~WallHits() = default;
std::vector<PlaceMove::Hit> WallHits::on_tick(const PlaceMove& move, std::int64_t tick) { return asking_->on_tick(move, tick); }
std::vector<Rescue> WallHits::rescue(const std::vector<int>& run, const Begin& begin) { return asking_->rescue(run, begin); }
std::vector<Rescue> WallHits::in_open_air(const std::vector<int>& run, const Begin& begin) { return asking_->in_open_air(run, begin); }
std::vector<Rescue> WallHits::in_reach(const std::vector<int>& run, const Begin& begin) { return asking_->in_reach(run, begin); }
bool WallHits::hopeless(const std::vector<int>& run, const Begin& begin) const { return asking_->hopeless(run, begin); }
void WallHits::raise(std::vector<double>& fastest, const std::set<int>& without, const std::map<int, std::vector<int>>& alone) { asking_->raise(fastest, without, alone); }

}  // namespace pkc::backward
