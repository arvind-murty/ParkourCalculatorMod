#include "pkc/movement/ladder/schedules.hpp"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/canonical.hpp"
#include "pkc/movement/unit_generation.hpp"
#include "pkc/movement/vertical_profiles.hpp"
#include "pkc/numerics/model.hpp"
#include "pkc/validation/numerical.hpp"
#include "movement/ladder/schedules_internal.hpp"
#include "pkc/vertical.hpp"
#include "schema.hpp"
#include "support/py_random.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::py_eq;

const double kRestCarry = -kGravity * kYDrag;  // physics/vertical.REST_CARRY

using test::almost_equal;
using test::number;
using test::flags;
// A list of bools compared as Python compares them in tuples: a bool, or an int equal to one (True == 1); anything
// else (2, a string) is not equal to any bool, so it fails here.
std::vector<bool> bools(const Value& list) {
    std::vector<bool> out;
    for (const Value& v : items(list)) {
        if (const bool* b = std::get_if<bool>(&v.data)) out.push_back(*b);
        else if (const std::int64_t* i = std::get_if<std::int64_t>(&v.data); i && (*i == 0 || *i == 1)) out.push_back(*i == 1);
        else throw std::invalid_argument("not a bool: " + dumps(v, true, true));
    }
    return out;
}
std::vector<double> doubles(const Value& list) {
    std::vector<double> out;
    for (const Value& v : items(list)) out.push_back(number(v));
    return out;
}
Array reals(const std::vector<double>& values) {
    Array out;
    for (const double v : values) out.push_back(real(v));
    return out;
}
std::vector<bool> repeat(std::initializer_list<std::pair<bool, std::size_t>> runs) {  // [a] * n + [b] * m ...
    std::vector<bool> out;
    for (const auto& [flag, n] : runs) out.insert(out.end(), n, flag);
    return out;
}
template <class T>
std::vector<T> head(const std::vector<T>& values, std::size_t n) {
    return std::vector<T>(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(std::min(n, values.size())));
}
template <class T>
std::vector<T> tail(const std::vector<T>& values, std::size_t from) {
    return from >= values.size() ? std::vector<T>{} : std::vector<T>(values.begin() + static_cast<std::ptrdiff_t>(from), values.end());
}
Value slice(const Value& list, std::size_t from, std::optional<std::size_t> to = std::nullopt) {  // list[from:to]
    const Array& all = items(list);
    const std::size_t end = std::min(to.value_or(all.size()), all.size());
    return from >= end ? array({}) : array(Array(all.begin() + static_cast<std::ptrdiff_t>(from), all.begin() + static_cast<std::ptrdiff_t>(end)));
}
Value py_slice_from(const Value& list, std::int64_t start) {  // list[start:], negative from the end
    const std::int64_t n = static_cast<std::int64_t>(items(list).size());
    return slice(list, static_cast<std::size_t>(std::clamp<std::int64_t>(start < 0 ? start + n : start, 0, n)));
}
const Value& py_index(const Value& list, std::int64_t i) {  // list[i], negative from the end; IndexError throws
    const Array& all = items(list);
    const std::int64_t n = static_cast<std::int64_t>(all.size());
    return all.at(static_cast<std::size_t>(i < 0 ? i + n : i));
}
using test::any_of;

// dict.update on a copy.
Value updated(const Value& base, std::initializer_list<std::pair<const char*, Value>> changes) {
    Object out = fields(base);
    for (const auto& [name, v] : changes) put(out, name, v);
    return object(out);
}
Value with_entry(const Value& config, std::size_t index, const char* name, const Value& v) {  // config['entries'][i][k] = v
    Array entries = items(key(config, "entries"));
    entries.at(index) = updated(entries.at(index), {{name, v}});
    return updated(config, {{"entries", array(entries)}});
}

// tests/support/ladder_schedules.request.
Value request() {
    Object r = fields(json(R"({"version": 1, "region": {"minY": 0, "maxY": 5},
        "entries": [{"family": "front", "firstValidatedState": 1, "unresolvedStates": [0]}],
        "targetTop": 0.0, "maxInputs": 25, "entryDelay": 0, "exitStates": [7],
        "exitKinds": ["side"], "maxSchedules": 300, "maxSkeletons": 100, "maxMaskWork": 10000})"));
    put(r, "initial", object({{"position", real(2.)}, {"velocity", real(kRestCarry)}}));
    return object(r);
}

Value scalar(double position, double velocity) { return object({{"position", real(position)}, {"velocity", real(velocity)}}); }

// trace_ladder_schedule with its keyword defaults (jump, target_top as given).
Value trace_ladder(const Value& initial, const Value& ladder, const Value& sneak, const Value& hit, const Value& jump = kNull,
                   const Value& target_top = kNull) {
    return trace_ladder_schedule(initial, ladder, sneak, hit, jump, target_top, integer_value(0), kNull, kNull, true,
                                 real(.005));
}

// The module's reference_y: the Minecraft order of the vertical step, independent of the native trace.
struct Reference {
    std::vector<double> positions, velocities, moves;
    std::vector<bool> grounded;
};
Reference reference_y(double y, double vy, const std::vector<bool>& ladder, const std::vector<bool>& sneak,
                      const std::vector<bool>& hit, std::optional<double> target = std::nullopt, std::int64_t landing_from = 0) {
    Reference r{{y}, {vy}, {}, {false}};
    for (std::size_t t = 0; t < hit.size(); ++t) {
        double move = std::abs(vy) >= .005 ? vy : 0.0;
        if (ladder.at(t)) {
            if (move < -.15) move = -.15;
            if (sneak.at(t) && move < 0) move = 0.0;
        }
        const bool landed = target && static_cast<std::int64_t>(t) + 1 >= landing_from && move < 0 && y >= *target &&
                            y + move < *target;
        if (landed) {
            y = *target;
            move = 0.0;
        } else {
            y += move;
        }
        const double carried = hit[t] && ladder.at(t + 1) ? .2 : move;
        vy = (carried - .08) * f32(.98);
        r.positions.push_back(y);
        r.velocities.push_back(vy);
        r.grounded.push_back(landed);
        r.moves.push_back(move);
        if (landed) break;
    }
    return r;
}

std::vector<std::vector<bool>> all_masks(std::size_t n) {  // itertools.product((False, True), repeat=n)
    std::vector<std::vector<bool>> out;
    for (std::uint32_t bits = 0; bits < (1u << n); ++bits) {
        std::vector<bool> mask(n);
        for (std::size_t i = 0; i < n; ++i) mask[i] = (bits >> (n - 1 - i)) & 1u;
        out.push_back(mask);
    }
    return out;
}

// ---- ClimbPatternTests

TEST(ClimbPatternTests, FourStopChoicesOmitFirstFinalOrBothHits) {
    const Array choices = climb_variants(2, 7, 9);
    EXPECT_EQ(4u, choices.size());
    const std::map<std::pair<bool, bool>, std::vector<std::int64_t>> expected{
        {{false, false}, {2, 3, 4, 5, 6}}, {{true, false}, {3, 4, 5, 6}}, {{false, true}, {2, 3, 4, 5}}, {{true, true}, {3, 4, 5}}};
    for (const Value& variant : choices) {
        std::vector<std::int64_t> hits;
        const std::vector<bool> hit = bools(key(variant, "hit"));
        for (std::size_t t = 0; t < hit.size(); ++t)
            if (hit[t]) hits.push_back(static_cast<std::int64_t>(t));
        EXPECT_EQ(expected.at({py_truthy(key(variant, "beginningStop")), py_truthy(key(variant, "endStop"))}), hits);
    }
    std::optional<Value> end;
    for (const Value& v : choices)
        if (!end && py_truthy(key(v, "endStop")) && !py_truthy(key(v, "beginningStop"))) end = v;
    ASSERT_TRUE(end) << "StopIteration";
    EXPECT_FALSE(py_truthy(items(key(*end, "hit")).at(6)));
    EXPECT_TRUE(py_truthy(items(key(*end, "hit")).at(5)));
}

TEST(ClimbPatternTests, TwoStopsAreNotAdjacentAndShortWindowsRemainValid) {
    for (const std::int64_t length : {1, 2}) {
        bool both = false;
        for (const Value& v : climb_variants(0, length, 3))
            both = both || (py_truthy(key(v, "beginningStop")) && py_truthy(key(v, "endStop")));
        EXPECT_FALSE(both) << length;
    }
    const Value both = climb_variants(0, 3, 3).at(3);
    EXPECT_TRUE(py_eq(json("[false, true, false]"), key(both, "hit")));
}

TEST(ClimbPatternTests, InvalidClimbWindowsAreRejected) {
    const Value cases = json("[[-1, 2, 3], [0, 0, 3], [2, 1, 3], [0, 4, 3], [true, 2, 3], [0, 1, 0]]");
    for (const Value& values : items(cases)) {
        SCOPED_TRACE(canonical_json(values));
        const Array& v = items(values);
        EXPECT_THROW(climb_variants(v.at(0), v.at(1), v.at(2)), std::invalid_argument);
    }
}

// list(sneak_patterns(ticks, eligible, first_clamped)) on the native stream (src/movement/ladder/schedules_internal.hpp).
std::vector<std::vector<bool>> sneak_patterns(std::int64_t ticks, std::vector<std::int64_t> eligible,
                                              std::optional<std::int64_t> first_clamped = std::nullopt) {
    SneakPatterns stream(ticks, std::move(eligible), first_clamped);
    std::vector<std::vector<bool>> out;
    while (auto mask = stream.next()) out.push_back(*mask);
    return out;
}
std::vector<std::int64_t> range(std::int64_t n) {
    std::vector<std::int64_t> out;
    for (std::int64_t i = 0; i < n; ++i) out.push_back(i);
    return out;
}

TEST(ClimbPatternTests, All256SneakMasksIncludeEveryFourSneakArrangement) {
    const std::vector<std::vector<bool>> patterns = sneak_patterns(8, range(8));
    const std::set<std::vector<bool>> actual(patterns.begin(), patterns.end());
    const std::vector<std::vector<bool>> every = all_masks(8);
    EXPECT_EQ(std::set<std::vector<bool>>(every.begin(), every.end()), actual);
    EXPECT_EQ(256u, patterns.size());
    std::size_t four = 0;
    for (const auto& v : patterns) four += std::count(v.begin(), v.end(), true) == 4;
    EXPECT_EQ(70u, four);  // math.comb(8, 4)
    const std::vector<bool> even{true, false, true, false, true, false, true, false};
    const std::vector<bool> odd{false, true, false, true, false, true, false, true};
    EXPECT_EQ(1u, actual.count(even));
    EXPECT_EQ(1u, actual.count(odd));
}

TEST(ClimbPatternTests, CapPriorityChangesOrderWithoutLosingMasks) {
    const std::vector<std::vector<bool>> patterns = sneak_patterns(5, {1, 2, 4}, 2);
    ASSERT_GE(patterns.size(), 2u);  // patterns[0], patterns[1]
    EXPECT_EQ(std::vector<bool>(5, false), patterns[0]);
    const std::vector<bool> clamped{false, false, true, false, false};
    EXPECT_EQ(clamped, patterns[1]);
    EXPECT_EQ(8u, patterns.size());
    bool free = true;
    for (const auto& v : patterns) free = free && !v.at(0) && !v.at(3);
    EXPECT_TRUE(free);
    const std::vector<std::vector<bool>> none{std::vector<bool>(3, false)};
    EXPECT_EQ(none, sneak_patterns(3, {}));
}

TEST(ClimbPatternTests, InvalidSneakDomainsAndReturnedMasksAreIndependent) {
    // The Python's [True] case is not ported: the native stream takes int64 inputs, where True is 1, a valid input.
    const std::vector<std::vector<std::int64_t>> invalid{{0, 0}, {-1}, {3}};
    for (const auto& eligible : invalid) {
        SCOPED_TRACE(eligible.size() == 2 ? "[0, 0]" : std::to_string(eligible[0]));
        EXPECT_THROW(sneak_patterns(3, eligible), std::invalid_argument);
    }
    std::vector<std::vector<bool>> patterns = sneak_patterns(3, range(3));
    const std::vector<bool> second = patterns.at(1);
    patterns.at(0).at(0) = true;
    EXPECT_EQ(second, patterns.at(1));  // passes by construction: each mask is its own vector
}

// ---- LadderHeightTests

Value height_trace(const std::vector<bool>& hit, std::optional<std::vector<bool>> sneak = std::nullopt,
                   std::optional<std::vector<bool>> ladder = std::nullopt, double y = 2., double vy = kRestCarry) {
    return trace_ladder(scalar(y, vy), array(flags(ladder ? *ladder : std::vector<bool>(hit.size() + 1, true))),
                        array(flags(sneak ? *sneak : std::vector<bool>(hit.size(), false))), array(flags(hit)));
}
const Value& at_index(const Value& t, const char* field, std::int64_t i) { return py_index(key(t, field), i); }
double at_number(const Value& t, const char* field, std::int64_t i) { return number(at_index(t, field, i)); }

TEST(LadderHeightTests, FinalInsideHitStopLowersExitHeightOnTheFollowingInput) {
    const std::vector<bool> ladder = repeat({{false, 1}, {true, 6}, {false, 4}});
    const Value baseline = height_trace(repeat({{true, 6}, {false, 4}}), std::nullopt, ladder);
    const Value stopped = height_trace(repeat({{true, 5}, {false, 5}}), std::nullopt, ladder);
    EXPECT_TRUE(py_eq(slice(key(baseline, "position"), 0, 7), slice(key(stopped, "position"), 0, 7)));
    EXPECT_TRUE(py_eq(real(kClimbCarry), at_index(baseline, "velocity", 6)));
    const double decay = (kClimbCarry - .08) * kYDrag;
    EXPECT_TRUE(py_eq(real(decay), at_index(stopped, "velocity", 6)));
    EXPECT_TRUE(almost_equal(at_number(baseline, "position", 7) - at_number(stopped, "position", 7), kClimbCarry - decay));
    EXPECT_GT(at_number(baseline, "position", 8), at_number(stopped, "position", 8));
    EXPECT_FALSE(py_truthy(at_index(stopped, "hit", 5)));
    EXPECT_TRUE(py_truthy(at_index(stopped, "hit", 4)));
}

TEST(LadderHeightTests, HitEndingOutsideDoesNotRefreshOrChangeY) {
    const std::vector<bool> ladder{true, true, false, false, false};
    const Value baseline = height_trace({true, false, false, false}, std::nullopt, ladder);
    const Value ineffective = height_trace({true, true, false, false}, std::nullopt, ladder);
    EXPECT_TRUE(py_eq(key(baseline, "position"), key(ineffective, "position")));
    EXPECT_TRUE(py_eq(key(baseline, "velocity"), key(ineffective, "velocity")));
    EXPECT_FALSE(py_truthy(at_index(ineffective, "climbRefreshed", 1)));
}

TEST(LadderHeightTests, AStopCanPreserveMoreUpwardVelocityThanAFirstHit) {
    const Value baseline = height_trace({true, false}, std::nullopt, std::nullopt, 2., f32(.42));
    const Value stopped = height_trace({false, false}, std::nullopt, std::nullopt, 2., f32(.42));
    EXPECT_TRUE(py_eq(at_index(baseline, "position", 1), at_index(stopped, "position", 1)));
    EXPECT_TRUE(py_eq(real(kClimbCarry), at_index(baseline, "velocity", 1)));
    EXPECT_GT(at_number(stopped, "velocity", 1), at_number(baseline, "velocity", 1));
    EXPECT_GT(at_number(stopped, "position", 2), at_number(baseline, "position", 2));
}

TEST(LadderHeightTests, AHitAtExactPointTwoVerticalMovementHasNoExtraYEffect) {
    const Value baseline = height_trace({true, false}, std::nullopt, std::nullopt, 2., .2);
    const Value stopped = height_trace({false, false}, std::nullopt, std::nullopt, 2., .2);
    EXPECT_TRUE(py_eq(key(baseline, "position"), key(stopped, "position")));
    EXPECT_TRUE(py_eq(key(baseline, "velocity"), key(stopped, "velocity")));
}

TEST(LadderHeightTests, BeginningStopAllowsACappedFallInsteadOfTheNextClimb) {
    const std::vector<bool> ladder = repeat({{false, 1}, {true, 5}});
    const Value baseline = height_trace(repeat({{true, 4}, {false, 1}}), std::nullopt, ladder);
    const Value stopped = height_trace(repeat({{false, 1}, {true, 3}, {false, 1}}), std::nullopt, ladder);
    EXPECT_TRUE(py_eq(at_index(baseline, "position", 1), at_index(stopped, "position", 1)));
    EXPECT_TRUE(py_eq(real(-.15), at_index(stopped, "movement", 1)));
    EXPECT_TRUE(py_eq(real(kClimbCarry), at_index(baseline, "movement", 1)));
    EXPECT_TRUE(almost_equal(at_number(baseline, "position", 2) - at_number(stopped, "position", 2), kClimbCarry + .15));
    EXPECT_TRUE(py_eq(real(kClimbCarry), at_index(stopped, "velocity", 2)));
}

TEST(LadderHeightTests, BeginningStopWithSneakArrestsFallButDoesNotInventAHit) {
    const std::vector<bool> hits{false, true, true};
    const Value falling = height_trace(hits);
    const Value held = height_trace(hits, std::vector<bool>{true, true, false});
    EXPECT_TRUE(py_eq(json("[0, 0]"), slice(key(held, "movement"), 0, 2)));
    EXPECT_TRUE(py_eq(real(kRestCarry), at_index(held, "velocity", 1)));
    EXPECT_FALSE(py_truthy(at_index(held, "climbRefreshed", 0)));
    EXPECT_TRUE(py_eq(real(kClimbCarry), at_index(held, "velocity", 2)));
    EXPECT_GT(at_number(held, "position", 2), at_number(falling, "position", 2));
}

TEST(LadderHeightTests, BothStopsPreserveTheMiddleHitsAndBothHeightChanges) {
    const Value baseline = height_trace(repeat({{true, 5}, {false, 1}}));
    const Value begin = height_trace(repeat({{false, 1}, {true, 4}, {false, 1}}));
    const Value both = height_trace(repeat({{false, 1}, {true, 3}, {false, 2}}));
    EXPECT_TRUE(py_eq(slice(key(begin, "position"), 0, 6), slice(key(both, "position"), 0, 6)));
    EXPECT_LT(at_number(begin, "position", 2), at_number(baseline, "position", 2));
    EXPECT_LT(at_number(both, "position", 6), at_number(begin, "position", 6));
    EXPECT_TRUE(py_eq(real(kClimbCarry), at_index(both, "velocity", 4)));
}

TEST(LadderHeightTests, FallCapAppliesAtStartNotOnAnUncappedEnteringInput) {
    const Value t = height_trace({false, false, false}, std::nullopt, std::vector<bool>{false, true, true, true}, 2., -.8);
    EXPECT_TRUE(py_eq(json("[-0.8, -0.15, -0.15]"), key(t, "movement")));
    EXPECT_TRUE(py_eq(real((-.15 - .08) * kYDrag), at_index(t, "velocity", 2)));
}

TEST(LadderHeightTests, EnterAndHitEstablishesCarryForTheFollowingInput) {
    const Value t = height_trace({true, true}, std::nullopt, std::vector<bool>{false, true, true}, 2., -.8);
    EXPECT_TRUE(py_eq(array({real(-.8), real(kClimbCarry)}), key(t, "movement")));
    EXPECT_TRUE(py_eq(real(kClimbCarry), at_index(t, "velocity", 1)));
}

TEST(LadderHeightTests, SneakDuringFallZeroesMovementNotTheStoredCarry) {
    const Value t = height_trace({false, false, false}, std::vector<bool>{true, true, false}, std::nullopt, 2., -.8);
    EXPECT_TRUE(py_eq(array({integer_value(0), integer_value(0), real(kRestCarry)}), key(t, "movement")));
    EXPECT_TRUE(py_eq(array({real(kRestCarry), real(kRestCarry)}), slice(key(t, "velocity"), 1, 3)));
    EXPECT_TRUE(py_eq(json("[2.0, 2.0, 2.0]"), slice(key(t, "position"), 0, 3)));
}

TEST(LadderHeightTests, SneakOutsideDoesNotArrestDescent) {
    const Value t = height_trace({false, false}, std::vector<bool>{true, true}, std::vector<bool>{false, false, false}, 2., -.8);
    EXPECT_TRUE(py_eq(real(-.8), at_index(t, "movement", 0)));
    EXPECT_TRUE(py_eq(real((-.8 - .08) * kYDrag), at_index(t, "movement", 1)));
}

TEST(LadderHeightTests, SneakDoesNotStopPositiveClimbCarryOrContinuedHits) {
    const std::vector<bool> four(4, true);
    const Value continued = height_trace(four, four, std::nullopt, 2., kClimbCarry);
    EXPECT_TRUE(py_eq(array(Array(4, real(kClimbCarry))), key(continued, "movement")));
    const Value stopped = height_trace(std::vector<bool>(4, false), four, std::nullopt, 2., kClimbCarry);
    EXPECT_TRUE(py_eq(array({real(kClimbCarry), real((kClimbCarry - .08) * kYDrag)}), slice(key(stopped, "movement"), 0, 2)));
    EXPECT_TRUE(py_eq(json("[0, 0]"), slice(key(stopped, "movement"), 2)));
    const Value falling = height_trace(std::vector<bool>(4, false), std::nullopt, std::nullopt, 2., kClimbCarry);
    EXPECT_LT(at_number(falling, "movement", 2), 0);
}

TEST(LadderHeightTests, InterspersedSneaksChangeHeightEvenWithEqualSneakCounts) {
    const std::vector<bool> none(8, false);
    const Value alternating = height_trace(none, std::vector<bool>{true, false, true, false, true, false, true, false},
                                           std::nullopt, 2., -.8);
    const Value late = height_trace(none, repeat({{false, 4}, {true, 4}}), std::nullopt, 2., -.8);
    const Value early = height_trace(none, repeat({{true, 4}, {false, 4}}), std::nullopt, 2., -.8);
    EXPECT_TRUE(almost_equal(at_number(alternating, "position", -1), 2 + 4 * kRestCarry));
    EXPECT_TRUE(almost_equal(at_number(late, "position", -1), 2 - 4 * .15));
    EXPECT_TRUE(almost_equal(at_number(early, "position", -1), 2 + kRestCarry - 3 * .15));
    EXPECT_GT(at_number(alternating, "position", -1), at_number(early, "position", -1));
    EXPECT_GT(at_number(early, "position", -1), at_number(late, "position", -1));
}

TEST(LadderHeightTests, IncomingYThresholdIsStrictAndPrecedesLadderRules) {
    for (const double vy : {-.0049999, .0049999})
        EXPECT_TRUE(py_eq(json("[0]"), key(height_trace({false}, std::nullopt, std::nullopt, 2., vy), "movement"))) << vy;
    for (const double vy : {-.005, .005})
        EXPECT_TRUE(py_eq(array({real(vy)}), key(height_trace({false}, std::nullopt, std::nullopt, 2., vy), "movement"))) << vy;
}

TEST(LadderHeightTests, FloorArrivalWithoutClippingIsNotALandingYet) {
    const Value t = trace_ladder(scalar(.15, -.15), array(flags({true, true, true, true})), array(flags({false, false, false})),
                                 array(flags({false, false, false})), kNull, real(0.));
    EXPECT_TRUE(py_eq(integer_value(2), key(t, "ticks")));
    EXPECT_TRUE(py_eq(json("[0.15, 0, 0]"), key(t, "position")));
    EXPECT_TRUE(py_eq(json("[false, false, true]"), key(t, "onGround")));
    EXPECT_TRUE(py_eq(real(kRestCarry), at_index(t, "velocity", -1)));
}

TEST(LadderHeightTests, GroundJumpOrderAndInvalidAirJumpArePreserved) {
    const Value t = trace_ladder(object({{"position", real(0.)}, {"velocity", real(kRestCarry)}, {"onGround", boolean(true)}}),
                                 json("[true, true]"), json("[true]"), json("[false]"), array({real(f32(.42))}));
    EXPECT_TRUE(py_eq(array({real(f32(.42))}), key(t, "movement")));
    const Value invalid = trace_ladder(scalar(0., 0.), json("[true, true]"), json("[false]"), json("[false]"),
                                       array({real(f32(.42))}));
    EXPECT_TRUE(py_eq(text("invalid"), key(invalid, "status")));
    EXPECT_TRUE(py_eq(text("jump_requires_ground"), key(at_index(invalid, "failures", 0), "reason")));
}

TEST(LadderHeightTests, StateSeamsPreserveLadderCarrySneakAndPreviousHit) {
    const std::vector<bool> ladder{false, true, true, true, true, false, false};
    const std::vector<bool> hit{true, true, false, true, false, false}, sneak{false, false, true, false, true, false};
    const Value full = height_trace(hit, sneak, ladder);
    for (std::size_t seam = 1; seam < hit.size(); ++seam) {
        SCOPED_TRACE(seam);
        const Value prefix = height_trace(head(hit, seam), head(sneak, seam), head(ladder, seam + 1));
        const Value resume = key(prefix, "resume");
        Object initial;
        for (const char* k : {"position", "velocity", "onGround", "previousHorizontalCollision"}) initial.emplace_back(k, key(resume, k));
        const Value t = trace_ladder(object(initial), array(flags(tail(ladder, seam))), array(flags(tail(sneak, seam))),
                                     array(flags(tail(hit, seam))));
        EXPECT_TRUE(py_eq(slice(key(full, "position"), seam), key(t, "position")));
        EXPECT_TRUE(py_eq(slice(key(full, "velocity"), seam), key(t, "velocity")));
    }
}

TEST(LadderHeightTests, RandomTracesMatchIndependentMinecraftOrderEquations) {
    test::PyRandom rng(154483);
    const std::vector<double> choices{-.8, -.15, -.005, -.004, 0., .004, .005, kClimbCarry, .2, .42};
    for (int c = 0; c < 500; ++c) {
        const std::int64_t n = rng.randrange(1, 17);
        std::vector<bool> ladder, sneak, hit;
        for (std::int64_t i = 0; i < n + 1; ++i) ladder.push_back(rng.randbelow(2) != 0);
        for (std::int64_t i = 0; i < n; ++i) sneak.push_back(rng.randbelow(2) != 0);
        for (std::int64_t i = 0; i < n; ++i) hit.push_back(rng.randbelow(2) != 0);
        const double vy = rng.choice(choices);
        const Value result = height_trace(hit, sneak, ladder, 2., vy);
        const Reference expected = reference_y(2., vy, ladder, sneak, hit);
        EXPECT_TRUE(py_eq(array({array(reals(expected.positions)), array(reals(expected.velocities)),
                                 array(flags(expected.grounded)), array(reals(expected.moves))}),
                          array({key(result, "position"), key(result, "velocity"), key(result, "onGround"),
                                 key(result, "movement")})))
            << c;
    }
}

TEST(LadderHeightTests, TracesCrossCheckTheExistingIndependentScalarValidator) {
    test::PyRandom rng(9183);
    for (int round = 0; round < 100; ++round) {
        SCOPED_TRACE(round);
        const std::int64_t n = rng.randrange(1, 13);
        std::vector<bool> ladder, hit, sneak;
        for (std::int64_t i = 0; i < n + 1; ++i) ladder.push_back(rng.randbelow(2) != 0);
        for (std::int64_t i = 0; i < n; ++i) hit.push_back(rng.randbelow(2) != 0);
        for (std::int64_t i = 0; i < n; ++i) sneak.push_back(rng.randbelow(2) != 0);
        const double vy = rng.uniform(-.8, .42);
        const Value t = height_trace(hit, sneak, ladder, 2., vy);
        double x = 0.;
        Array contacts;
        for (std::size_t i = 0; i < hit.size(); ++i) {
            if (hit[i]) {
                x += .05;
                contacts.push_back(object({{"state", integer_value(static_cast<std::int64_t>(i) + 1)}, {"axis", integer_value(0)},
                                           {"plane", real(x)}, {"direction", integer_value(1)}}));
            } else {
                x += .1;
            }
        }
        const std::size_t ticks = static_cast<std::size_t>(n);
        const Value problem = prepare_problem(object({{"version", integer_value(1)},
                                                      {"ticks", integer_value(n)},
                                                      {"position", json("[0, 0]")},
                                                      {"velocity", json("[0, 0]")},
                                                      {"magnitude", array(Array(ticks, real(.1)))},
                                                      {"friction", array(Array(ticks, integer_value(0)))},
                                                      {"base", array(Array(ticks, integer_value(0)))},
                                                      {"yaw", array(Array(ticks, integer_value(0)))},
                                                      {"contacts", array(contacts)},
                                                      {"ladderTicks", array(flags(ladder))},
                                                      {"vertical", key(t, "vertical")},
                                                      {"objective", object({{"axis", text("X")}, {"sense", text("MAX")},
                                                                            {"tick", integer_value(n)}})}}));
        const Value checked = validate(problem, key(problem, "yaw"));
        EXPECT_TRUE(py_truthy(key(checked, "feasible")));
        EXPECT_TRUE(py_eq(key(t, "position"), key(checked, "y")));
        EXPECT_TRUE(py_eq(key(t, "velocity"), key(checked, "vy")));
    }
}

// ---- LadderGeneratorTests

using HitSneakY = std::tuple<std::vector<bool>, std::vector<bool>, std::vector<double>>;
HitSneakY hit_sneak_y(const Value& s) {
    return {bools(key(s, "hit")), bools(key(s, "sneak")), doubles(key(key(s, "trace"), "position"))};
}

TEST(LadderGeneratorTests, FirstHitReachBoundPreservesEveryRemainingSmallFamilyWitness) {
    Value config = updated(request(), {{"initial", scalar(.3, kRestCarry)},
                                       {"maxInputs", integer_value(8)},
                                       {"entries", json(R"([{"family": "front", "firstValidatedState": 0}])")},
                                       {"exitStates", json("[4]")},
                                       {"maxSkeletons", integer_value(1000)},
                                       {"maxSchedules", integer_value(10000)},
                                       {"maxMaskWork", integer_value(200000)}});
    const Value original = generate_ladder_schedules(config);
    config = with_entry(config, 0, "firstHitLowerBounds", json(R"({"0": 2})"));
    const Value bounded = generate_ladder_schedules(config);
    std::set<HitSneakY> expected, actual;
    for (const Value& s : items(key(original, "schedules")))
        if (!any_of(slice(key(s, "hit"), 0, 2))) expected.insert(hit_sneak_y(s));
    for (const Value& s : items(key(bounded, "schedules"))) actual.insert(hit_sneak_y(s));
    EXPECT_TRUE(py_truthy(key(original, "generationComplete")));
    EXPECT_TRUE(py_truthy(key(bounded, "generationComplete")));
    EXPECT_EQ(expected, actual);
    bool some_hit = false, some_free = false;
    for (const Value& s : items(key(bounded, "schedules"))) {
        some_hit = some_hit || any_of(key(s, "hit"));
        some_free = some_free || !any_of(key(s, "hit"));
    }
    EXPECT_TRUE(some_hit);
    EXPECT_TRUE(some_free);
}

TEST(LadderGeneratorTests, MalformedFirstHitBoundsAreRejected) {
    // The Python's {1: 2} has no Value form (object keys are strings); under the native core the binding rejects it
    // before the native code runs (native/cpp/python/module.cpp:262-270), so it is not ported.
    const Value cases = json(R"([[], null, {"x": 2}, {"1": true}, {"1": 26}])");
    for (const Value& bounds : items(cases)) {
        SCOPED_TRACE(canonical_json(bounds));
        const Value config = with_entry(request(), 0, "firstHitLowerBounds", bounds);
        EXPECT_THROW(prepare_ladder_request(config), std::invalid_argument);
    }
}

TEST(LadderGeneratorTests, GeneratedEndStopLowersExitHeightAndLandsOneInputEarlier) {
    const Value result = generate_ladder_schedules(request());
    std::optional<Value> baseline, stopped;
    for (const Value& s : items(key(result, "schedules"))) {
        if (!py_equal(key(s, "climbWindow"), json("[0, 6]")) || py_truthy(key(s, "beginningStop")) || any_of(key(s, "sneak")))
            continue;
        if (!baseline && !py_truthy(key(s, "endStop"))) baseline = s;
        if (!stopped && py_truthy(key(s, "endStop"))) stopped = s;
    }
    ASSERT_TRUE(baseline && stopped) << "StopIteration";
    EXPECT_TRUE(py_eq(json("[17, 16]"), array({key(*baseline, "ticks"), key(*stopped, "ticks")})));
    EXPECT_TRUE(py_eq(json("[6, 5]"), array({key(*stopped, "exitInput"), key(*stopped, "lastClimbEligibleInput")})));
    EXPECT_FALSE(py_truthy(items(key(*stopped, "hit")).at(5)));
    EXPECT_FALSE(py_truthy(items(key(*stopped, "hit")).at(6)));
    EXPECT_TRUE(py_truthy(items(key(*stopped, "hit")).at(4)));
    EXPECT_TRUE(py_eq(items(key(key(*baseline, "trace"), "position")).at(6), items(key(key(*stopped, "trace"), "position")).at(6)));
    EXPECT_LT(number(items(key(key(*stopped, "trace"), "position")).at(7)),
              number(items(key(key(*baseline, "trace"), "position")).at(7)));
}

TEST(LadderGeneratorTests, FrontSideAndAllSixEntryTimesArePreserved) {
    Value config = updated(request(), {{"entryDelay", integer_value(5)},
                                       {"exitStates", json("[8]")},
                                       {"maxSchedules", integer_value(150)},
                                       {"maxSkeletons", integer_value(300)}});
    config = updated(config, {{"initial", updated(key(config, "initial"), {{"position", real(4.)}})}});
    Array entries = items(key(config, "entries"));
    entries.push_back(json(R"({"family": "side", "firstValidatedState": 1})"));
    config = updated(config, {{"entries", array(entries)}});
    const Value result = generate_ladder_schedules(config);
    std::set<std::pair<std::string, std::int64_t>> actual, expected;
    for (const Value& s : items(key(result, "schedules")))
        actual.emplace(as_text(key(s, "entryFamily")), as_int(key(s, "entryState")));
    for (const char* family : {"front", "side"})
        for (std::int64_t state = 1; state < 7; ++state) expected.emplace(family, state);
    EXPECT_EQ(expected, actual);
    EXPECT_TRUE(py_eq(json("[0]"), key(items(key(result, "entryWindows")).at(0), "unresolvedStates")));
    config = updated(config, {{"entryDelay", integer_value(3)}});
    const Value shorter = generate_ladder_schedules(config);
    EXPECT_TRUE(py_eq(json("[1, 2, 3, 4]"), key(items(key(shorter, "entryWindows")).at(0), "entryStates")));
}

TEST(LadderGeneratorTests, ExitStepCannotBeAClimbHitAndFirstCapUsesEntryState) {
    const Value result = generate_ladder_schedules(request());
    for (const Value& schedule : items(key(result, "schedules"))) {
        const std::int64_t entry = as_int(key(schedule, "entryState")), exit = as_int(key(schedule, "exitState"));
        const Value& ladder = key(schedule, "ladderTicks");
        const Value& hit = key(schedule, "hit");
        EXPECT_FALSE(any_of(py_slice_from(hit, exit - 1)));
        EXPECT_TRUE(py_eq(key(schedule, "entryState"), key(schedule, "firstClampedInput")));
        EXPECT_FALSE(py_truthy(py_index(ladder, entry - 1)));
        EXPECT_TRUE(py_truthy(py_index(ladder, entry)));
        EXPECT_TRUE(py_truthy(py_index(ladder, exit - 1)));
        EXPECT_FALSE(py_truthy(py_index(ladder, exit)));
    }
}

TEST(LadderGeneratorTests, SmallFamilyMatchesExhaustiveHitAndSneakEnumeration) {
    const Value config = updated(request(), {{"initial", scalar(.3, kRestCarry)},
                                             {"maxInputs", integer_value(8)},
                                             {"entries", json(R"([{"family": "front", "firstValidatedState": 0}])")},
                                             {"exitStates", json("[2]")},
                                             {"maxSkeletons", integer_value(100)},
                                             {"maxSchedules", integer_value(10000)},
                                             {"maxMaskWork", integer_value(100000)}});
    const Value result = generate_ladder_schedules(config);
    EXPECT_TRUE(py_truthy(key(result, "generationComplete"))) << canonical_json(key(result, "stats"));
    using Row = std::tuple<std::vector<bool>, std::vector<bool>, std::vector<double>, std::vector<double>>;
    std::set<Row> actual, expected;
    for (const Value& s : items(key(result, "schedules")))
        actual.emplace(bools(key(s, "hit")), bools(key(s, "sneak")), doubles(key(key(s, "trace"), "position")),
                       doubles(key(key(s, "trace"), "velocity")));
    const std::vector<bool> ladder = repeat({{true, 2}, {false, 7}});
    for (const bool first_hit : {false, true}) {
        std::vector<bool> hits(8, false);
        hits[0] = first_hit;
        for (const std::vector<bool>& sneak : all_masks(8)) {
            const Reference r = reference_y(.3, kRestCarry, ladder, sneak, hits, 0., 2);
            const std::size_t n = r.positions.size() - 1;
            const double y1 = r.positions.at(1), y2 = r.positions.at(2);
            if (!r.grounded.back() || !(0 <= y1 && y1 < 5) || !(0 <= y2 && y2 < 5)) continue;
            expected.emplace(head(hits, n), head(sneak, n), r.positions, r.velocities);
        }
    }
    EXPECT_EQ(expected, actual);
    EXPECT_EQ(items(key(result, "schedules")).size(), actual.size());
}

TEST(LadderGeneratorTests, LargerContactFamilyMatchesExhaustiveWindowsAndSneaks) {
    const Value config = updated(request(), {{"initial", scalar(.3, kRestCarry)},
                                             {"maxInputs", integer_value(8)},
                                             {"targetTop", real(.1)},
                                             {"entries", json(R"([{"family": "front", "firstValidatedState": 1}])")},
                                             {"exitStates", json("[4]")},
                                             {"maxSchedules", integer_value(10000)},
                                             {"maxMaskWork", integer_value(100000)}});
    const Value result = generate_ladder_schedules(config);
    EXPECT_TRUE(py_truthy(key(result, "generationComplete")));
    std::set<HitSneakY> actual, expected;
    for (const Value& s : items(key(result, "schedules"))) actual.insert(hit_sneak_y(s));
    std::vector<std::optional<std::pair<std::int64_t, std::int64_t>>> windows{std::nullopt};
    for (std::int64_t a = 0; a < 3; ++a)
        for (std::int64_t b = a + 1; b < 4; ++b) windows.emplace_back(std::pair{a, b});
    const std::vector<bool> ladder = repeat({{false, 1}, {true, 3}, {false, 5}});
    for (const auto& window : windows) {
        std::vector<bool> hit(8);
        for (std::int64_t t = 0; t < 8; ++t) hit[t] = window && window->first <= t && t < window->second;
        for (const std::vector<bool>& sneak : all_masks(8)) {
            bool skip = false;
            for (std::size_t t = 0; t < 8; ++t) skip = skip || (sneak[t] && hit[t] && t != 1);
            if (skip) continue;
            const Reference r = reference_y(.3, kRestCarry, ladder, sneak, hit, .1, 4);
            const std::size_t n = r.positions.size() - 1;
            bool outside = false;
            for (std::size_t t = 0; t < r.positions.size(); ++t)
                outside = outside || (ladder.at(t) && !(0 <= r.positions[t] && r.positions[t] < 5));
            const double y4 = r.positions.at(4);
            if (!r.grounded.back() || outside || !(0 <= y4 && y4 < 5)) continue;
            expected.emplace(head(hit, n), head(sneak, n), r.positions);
        }
    }
    EXPECT_EQ(expected, actual);
    EXPECT_EQ(items(key(result, "schedules")).size(), actual.size());
}

TEST(LadderGeneratorTests, GeneratorPreservesAllEightTickNonclimbSneakPrefixes) {
    const Value config = updated(request(), {{"initial", scalar(2., -.8)},
                                             {"maxInputs", integer_value(22)},
                                             {"entries", json(R"([{"family": "front", "firstValidatedState": 0}])")},
                                             {"exitStates", json("[8]")},
                                             {"maxSkeletons", integer_value(1)},
                                             {"maxSchedules", integer_value(1200)},
                                             {"maxMaskWork", integer_value(10000)}});
    const Value result = generate_ladder_schedules(config);
    std::set<std::vector<bool>> prefixes;
    for (const Value& s : items(key(result, "schedules"))) prefixes.insert(head(bools(key(s, "sneak")), 8));
    const std::vector<std::vector<bool>> masks = all_masks(8);
    EXPECT_EQ(std::set<std::vector<bool>>(masks.begin(), masks.end()), prefixes);
    std::size_t four = 0;
    for (const auto& mask : prefixes) four += std::count(mask.begin(), mask.end(), true) == 4;
    EXPECT_EQ(70u, four);
    bool no_hits = true;
    for (const Value& s : items(key(result, "schedules"))) no_hits = no_hits && !any_of(key(s, "hit"));
    EXPECT_TRUE(no_hits);
}

TEST(LadderGeneratorTests, TopExitRequiresActualYCrossingAndRecordsTheStopConsequence) {
    const Value config = updated(request(), {{"initial", scalar(.8, kClimbCarry)},
                                             {"region", json(R"({"minY": 0, "maxY": 1})")},
                                             {"entries", json(R"([{"family": "front", "firstValidatedState": 0}])")},
                                             {"exitStates", json("[2]")},
                                             {"exitKinds", json(R"(["top"])")},
                                             {"targetTop", real(1.)},
                                             {"maxInputs", integer_value(9)},
                                             {"maxSchedules", integer_value(1000)}});
    const Value result = generate_ladder_schedules(config);
    EXPECT_TRUE(py_truthy(key(result, "schedules")));
    bool crossed = true, first_hit = true, climbing = true;
    for (const Value& s : items(key(result, "schedules"))) {
        crossed = crossed && number(items(key(key(s, "trace"), "position")).at(2)) >= 1;
        first_hit = first_hit && py_truthy(items(key(s, "hit")).at(0));
        climbing = climbing && py_equal(key(items(key(s, "movementUnits")).at(0), "type"), text("ladder_climb"));
    }
    EXPECT_TRUE(crossed);
    EXPECT_TRUE(first_hit);
    EXPECT_TRUE(climbing);
}

TEST(LadderGeneratorTests, TimingBucketsKeepPostExitTimeAndCoverEveryScheduleOnce) {
    const Value config = updated(request(), {{"exitStates", json("[6, 7]")}, {"maxSchedules", integer_value(500)}});
    const Value result = generate_ladder_schedules(config);
    const Array& schedules = items(key(result, "schedules"));
    std::vector<std::int64_t> indices;
    for (const Value& group : items(key(result, "timingGroups")))
        for (const Value& index : items(key(group, "scheduleIndices"))) {
            const Value& schedule = schedules.at(as_int(index));
            const std::int64_t ticks = as_int(key(schedule, "ticks"));
            EXPECT_TRUE(py_eq(array({integer_value(ticks), integer_value(ticks - as_int(key(schedule, "exitState")))}),
                              array({key(group, "airtime"), key(group, "postExitTicks")})));
            indices.push_back(as_int(index));
        }
    std::sort(indices.begin(), indices.end());
    std::vector<std::int64_t> every(schedules.size());
    for (std::size_t i = 0; i < every.size(); ++i) every[i] = static_cast<std::int64_t>(i);
    EXPECT_EQ(every, indices);
    std::map<std::int64_t, std::set<std::int64_t>> totals;
    for (const Value& group : items(key(result, "timingGroups")))
        totals[as_int(key(group, "airtime"))].insert(as_int(key(group, "postExitTicks")));
    bool several = false;
    for (const auto& [airtime, values] : totals) several = several || values.size() > 1;
    EXPECT_TRUE(several);
}

TEST(LadderGeneratorTests, CapsAreExplicitAndDoNotClaimCompleteGeneration) {
    const std::vector<std::tuple<const char*, std::int64_t, const char*>> caps{
        {"maxSchedules", 1, "schedule_limit"}, {"maxSkeletons", 1, "skeleton_limit"}, {"maxMaskWork", 1, "mask_work_limit"}};
    for (const auto& [name, limit, reason] : caps) {
        SCOPED_TRACE(name);
        Value config = updated(request(), {{name, integer_value(limit)}});
        if (std::string(name) == "maxSkeletons")
            config = updated(config, {{"maxInputs", integer_value(8)},
                                      {"initial", scalar(.3, kRestCarry)},
                                      {"entries", json(R"([{"family": "front", "firstValidatedState": 0}])")},
                                      {"exitStates", json("[2]")},
                                      {"maxMaskWork", integer_value(10000)},
                                      {"maxSchedules", integer_value(10000)}});
        const Value result = generate_ladder_schedules(config);
        EXPECT_TRUE(py_eq(text(reason), key(result, "termination")));
        EXPECT_FALSE(py_truthy(key(result, "generationComplete")));
        EXPECT_TRUE(py_truthy(key(result, "heuristicDrops")));
    }
}

TEST(LadderGeneratorTests, InputOutputAndSeparateCandidatesDoNotAlias) {
    const Value config = request();
    const Value original = config;
    const Value first = generate_ladder_schedules(config);
    EXPECT_TRUE(py_eq(original, config));  // passes by construction: Values are immutable
    const Value second = generate_ladder_schedules(config);
    EXPECT_TRUE(py_eq(first, second));
    const Value original_second = items(key(first, "schedules")).at(1);
    const Value& schedule = items(key(first, "schedules")).at(0);
    Array position = items(key(key(schedule, "trace"), "position"));
    position.at(0) = integer_value(-999);
    Array sneak = items(key(schedule, "sneak"));
    sneak.at(0) = boolean(!py_truthy(sneak.at(0)));
    const Value edited = updated(updated(schedule, {{"trace", updated(key(schedule, "trace"), {{"position", array(position)}})}}),
                                 {{"sneak", array(sneak)}});
    EXPECT_TRUE(py_eq(original_second, items(key(first, "schedules")).at(1)));  // passes by construction
    EXPECT_TRUE(py_eq(original, config));                                       // passes by construction
    (void)edited;
}

TEST(LadderGeneratorTests, BadRequestsAndNonfinitePhysicsAreRejected) {
    const std::vector<std::pair<const char*, Value>> cases{
        {"maxInputs", boolean(true)},         {"entryDelay", integer_value(6)},          {"targetTop", real(NAN)},
        {"maxSchedules", integer_value(0)},   {"exitKinds", json(R"(["side", "side"])")}, {"exitStates", json("[0]")},
        {"region", json(R"({"minY": 0, "maxY": 0})")}, {"jumpAtStart", boolean(true)},  {"unexpected", integer_value(1)}};
    for (const auto& [name, v] : cases) {
        SCOPED_TRACE(name);
        EXPECT_THROW(prepare_ladder_request(updated(request(), {{name, v}})), std::invalid_argument);
    }
    EXPECT_THROW(trace_ladder(scalar(0., INFINITY), json("[true, true]"), json("[false]"), json("[false]")), std::invalid_argument);
    EXPECT_THROW(trace_ladder(scalar(0., 0.), json("[true]"), json("[false]"), json("[false]")), std::invalid_argument);
}

TEST(LadderGeneratorTests, CancelledGenerationRetainsExplicitStatus) {
    ScheduleStops stops;
    stops.cancelled = [] { return true; };  // a set cancel_event
    const Value result = generate_ladder_schedules(request(), stops);
    EXPECT_TRUE(py_eq(text("cancelled"), key(result, "termination")));
    EXPECT_FALSE(py_truthy(key(result, "generationComplete")));
    EXPECT_TRUE(py_eq(json("[]"), key(result, "schedules")));
}

// ---- LadderGenerationSpeedTests (tests/unit/movement/test_ladder_generation_speed.py); its trace tests are in
// movement/vertical_profiles_test.cpp. Python's patch dropping occupied_y_bounds from the generator's traces is
// ScheduleStops::complete_traces.

TEST(LadderGenerationSpeedTests, GeneratorEmitsIdenticalCandidatesWithFullOrShortCircuitValidation) {
    for (const bool open_terminal : {false, true}) {
        SCOPED_TRACE(open_terminal);
        const Value config = updated(request(), {{"maxInputs", integer_value(10)},
                                                 {"exitStates", json("[2, 3, 4, 5, 6]")},
                                                 {"maxSkeletons", integer_value(400)},
                                                 {"maxMaskWork", integer_value(10000)},
                                                 {"maxSchedules", integer_value(500)},
                                                 {"finishAtExit", boolean(open_terminal)}});
        const Value saved = config;  // copy.deepcopy(config)
        const Value fast = generate_ladder_schedules(config);
        ScheduleStops complete;
        complete.complete_traces = true;
        const Value full = generate_ladder_schedules(config, complete);
        ASSERT_FALSE(items(key(fast, "schedules")).empty());
        EXPECT_TRUE(py_eq(key(fast, "schedules"), key(full, "schedules")));
        EXPECT_TRUE(py_eq(key(fast, "timingGroups"), key(full, "timingGroups")));
        EXPECT_TRUE(py_eq(key(fast, "termination"), key(full, "termination")));
        EXPECT_TRUE(py_eq(key(key(fast, "stats"), "maskWork"), key(key(full, "stats"), "maskWork")));
        EXPECT_TRUE(py_eq(saved, config));  // passes by construction
    }
}

}  // namespace
}  // namespace pkc
