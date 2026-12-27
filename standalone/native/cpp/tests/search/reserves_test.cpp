// The reserves' counts of live work: when a node dies, which reserves come back and in what order, and random searches
// compared with a restore that keeps no counts.
#include "pkc/search/reserves.hpp"

#include <algorithm>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/search/frontier.hpp"
#include "support/random.hpp"
#include "support/search.hpp"

namespace pkc {
namespace {

using Names = std::vector<std::string>;
using Watch = std::vector<NodeId>;

NodeId node_id(const Program& program) { return program.notes.decision_node.value_or(NodeId{}); }

Program at(const NodeId& node, std::int64_t rank = 0) {  // a program of which only its node and queue priority matter
    Program p;
    p.notes.decision_node = node;
    p.notes.last_solved_depth = rank;
    return p;
}

PriorityKey by_rank(const Program& p) { return {p.notes.last_solved_depth.value(), 0, 0, ""}; }

std::vector<NodeId> node_ids(const std::vector<const Program*>& programs) {
    std::vector<NodeId> out;
    for (const Program* p : programs) out.push_back(node_id(*p));
    return out;
}

// The reference: restores by walking up from every live program at each call. `extra_live` is the frame's own work.
// Returns the programs queued, in order.
std::vector<const Program*> restore_by_walking(Continuation& state, const std::vector<Program>& extra_live,
                                               const PriorityHook& priority) {
    if (!state.alternatives) return {};
    std::set<std::string> succeeded;
    if (state.succeeded_nodes) succeeded.insert(state.succeeded_nodes->begin(), state.succeeded_nodes->end());
    const auto waits_on_dropped = [&](const HeldAlternative& held) {
        const Names& dropped = *state.dropped_nodes;
        return held.watch && std::any_of(held.watch->begin(), held.watch->end(), [&](const NodeId& n) {
            return n && std::find(dropped.begin(), dropped.end(), *n) != dropped.end();
        });
    };
    std::vector<std::size_t> waiting;
    for (std::size_t i = 0; i < state.alternatives->items.size(); ++i) {
        const auto& [node, held] = state.alternatives->items[i];
        if (held.next < static_cast<std::int64_t>(held.programs.size()) && !succeeded.count(node) &&
            !waits_on_dropped(held))
            waiting.push_back(i);
    }
    if (waiting.empty()) return {};
    {
        // Deepest decision first, so a decision's reserves come back before its ancestors' when both died; then
        // backward variants after the decision's other reserves; then priority.
        std::vector<std::tuple<std::int64_t, bool, PriorityKey>> keys;
        for (std::size_t i : waiting) {
            const HeldAlternative& held = state.alternatives->items[i].second;
            keys.emplace_back(-held.depth.value_or(0), held.backward.value_or(false),
                              priority(held.programs.at(static_cast<std::size_t>(held.next))));
        }
        std::vector<std::size_t> order(waiting.size());
        for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
        std::stable_sort(order.begin(), order.end(),
                         [&](std::size_t a, std::size_t b) { return keys[a] < keys[b]; });
        std::vector<std::size_t> sorted;
        for (std::size_t i : order) sorted.push_back(waiting[i]);
        waiting = std::move(sorted);
    }
    const OrderedMap<std::optional<std::string>>& parents = *state.decision_parents;
    std::set<std::string> alive;
    const auto live = [&](const Program& program) {
        std::optional<std::string> node = node_id(program);
        while (node && !node->empty() && !alive.count(*node)) {
            alive.insert(*node);
            const std::optional<std::string>* parent = parents.find(*node);
            node = parent ? *parent : std::nullopt;
        }
        alive.insert(kFrameStart);
    };
    for (const Program& program : test::waiting(state.pending)) live(program);
    for (const Program& program : test::waiting(state.ready)) live(program);
    if (state.group) {
        for (const Program& program : state.group->members) live(program);
        for (const SolvedSibling& sibling : state.group->solutions) live(sibling.program);
        for (const SolvedSibling& sibling : state.group->kept) live(sibling.program);
    }
    if (state.node_in_flight) live(*state.node_in_flight);
    if (state.expansion) live(state.expansion->program);
    for (const Program& program : extra_live) live(program);
    // A side variant still held (a reserve, or a side entry not yet restored) is live, so what watches it or its
    // decision waits until the side variants are exhausted.
    if (state.side_reserves)
        for (const SideReserve& reserve : *state.side_reserves)
            for (const Program& program : reserve.programs) live(program);
    for (const auto& [_, held] : state.alternatives->items)
        if (held.behind && held.next == 0 && !waits_on_dropped(held) &&  // or once a node it waits on succeeded
            std::none_of(held.watch->begin(), held.watch->end(), [&](const NodeId& n) { return n && succeeded.count(*n); }))
            live(held.programs.at(0));
    std::vector<const Program*> restored;
    for (std::size_t i : waiting) {
        auto& [node, held] = state.alternatives->items[i];
        bool keep = false;
        if (held.watch) {
            for (const std::optional<std::string>& n : *held.watch)
                keep = keep || (n && (alive.count(*n) || succeeded.count(*n)));
        } else {
            keep = alive.count(node) || succeeded.count(node);
        }
        for (const std::string& r : held.restored) keep = keep || alive.count(r);
        if (keep) continue;
        const Program program = held.programs.at(static_cast<std::size_t>(held.next));
        ++held.next;
        // A move that opens no decision of its own (a held backward run-off at the frame start) has no node.
        held.restored.push_back(node_id(program).value_or(std::string(kFrameStart)));
        restored.push_back(&state.pending.emplace(priority(program), program)->second);
        // Entries after this one see it alive: a held launch-face jump or backward variant waits for a faster take-off
        // reserve restored now, so siblings come back one at a time.
        live(program);
    }
    return restored;
}

HeldAlternative reserve(std::vector<Program> programs, std::optional<Watch> watch, std::int64_t depth = 0) {
    HeldAlternative out;
    out.programs = std::move(programs);
    out.watch = std::move(watch);
    out.depth = depth;
    return out;
}

// A search's state driven the way the frontier drives it, with its reserves.
struct Search {
    Continuation state;
    std::optional<Reserves> reserves;

    explicit Search(const std::vector<std::pair<std::string, NodeId>>& parents = {}) {
        state.decision_parents.emplace();
        state.alternatives.emplace();
        state.succeeded_nodes.emplace();
        state.dropped_nodes.emplace();
        state.side_reserves.emplace();
        reserves.emplace(state);
        for (const auto& [node, parent] : parents) reserves->link(node, parent);
    }

    void queue(const std::string& node) {
        reserves->add(node);
        state.pending.emplace(by_rank(at(node)), at(node));
    }
    void take(const std::string& node) {
        const auto found = std::find_if(state.pending.begin(), state.pending.end(),
                                        [&](const auto& entry) { return node_id(entry.second) == node; });
        ASSERT_NE(state.pending.end(), found);
        state.pending.erase(found);
        reserves->finish_at_restore(node);
    }
    void hold(const std::string& node, Watch watch, std::int64_t depth = 0) {
        reserves->hold("held " + node, reserve({at(node)}, std::move(watch), depth));
    }
    Names restore(const std::vector<NodeId>& frame_work = {}) {  // the nodes of the reserves queued, in order
        const std::size_t before = state.pending.size();
        Names out;
        for (const NodeId& id : node_ids(reserves->restore(frame_work, by_rank))) out.push_back(id.value());
        EXPECT_EQ(before + out.size(), state.pending.size());
        return out;
    }
    std::int64_t live(const std::string& node) const { return reserves->live(node); }
};

TEST(ReservesTests, ANodeDiesWithItsLastLiveWorkAndRevivesWithNewWork) {
    Search s({{"P", {}}, {"A", "P"}, {"a", "A"}, {"B", "P"}});
    s.queue("a");
    s.queue("B");
    s.queue("B");
    EXPECT_EQ(1, s.live("a"));
    EXPECT_EQ(1, s.live("A"));
    EXPECT_EQ(2, s.live("P"));
    EXPECT_EQ(2, s.live("B"));
    EXPECT_EQ(1, s.live(kFrameStart));
    s.reserves->finish("a");
    EXPECT_EQ(0, s.live("a"));
    EXPECT_EQ(0, s.live("A"));
    EXPECT_EQ(1, s.live("P"));  // B is still alive
    s.reserves->add("A");
    EXPECT_EQ(2, s.live("P"));
    for (const char* node : {"A", "B", "B"}) s.reserves->finish(node);
    EXPECT_EQ(0, s.live("P"));
    EXPECT_EQ(0, s.live(kFrameStart));
    EXPECT_THROW(s.reserves->finish("B"), std::logic_error);
}

TEST(ReservesTests, LinkingALiveNodeMovesItsCountToTheNewParent) {
    Search s({{"P", {}}, {"Q", {}}});
    s.queue("a");  // no parent is known yet: it counts at the frame start
    s.reserves->link("a", "P");
    EXPECT_EQ(1, s.live("P"));
    s.reserves->link("a", "Q");
    EXPECT_EQ(0, s.live("P"));
    EXPECT_EQ(1, s.live("Q"));
    EXPECT_EQ(1, s.live(kFrameStart));
}

TEST(ReservesTests, ATakenProgramKeepsItsNodeAliveUntilItsChildrenAreQueued) {
    Search s({{"P", {}}, {"c", "P"}});
    s.queue("P");
    s.hold("r", {"P"});
    s.take("P");
    s.queue("c");
    EXPECT_EQ(Names{}, s.restore());
    EXPECT_EQ(1, s.live("P"));
    s.take("c");
    EXPECT_EQ(Names{"r"}, s.restore());
}

TEST(ReservesTests, AReserveWaitsForEveryNodeInEitherOrder) {
    for (const Names& order : {Names{"A", "B"}, Names{"B", "A"}}) {
        Search s({{"A", {}}, {"B", {}}});
        s.queue("A");
        s.queue("B");
        s.hold("r", {"A", "B"});
        EXPECT_EQ(Names{}, s.restore());
        s.take(order[0]);
        EXPECT_EQ(Names{}, s.restore());
        s.take(order[1]);
        EXPECT_EQ(Names{"r"}, s.restore());
        EXPECT_EQ(Names{}, s.restore());
    }
}

TEST(ReservesTests, ARevivedNodeIsWaitedForAgain) {
    // A dies and its own reserve brings it back. When B dies, the reserve that waits on both still waits for A.
    Search s({{"A", {}}, {"B", {}}, {"a", "A"}});
    s.queue("A");
    s.queue("B");
    s.hold("a", {"A"});
    s.hold("r", {"A", "B"});
    s.take("A");
    EXPECT_EQ(Names{"a"}, s.restore());
    s.take("B");
    EXPECT_EQ(Names{}, s.restore());
    s.take("a");
    EXPECT_EQ(Names{"r"}, s.restore());
}

TEST(ReservesTests, AReserveHeldOnDeadNodesReturnsAtTheNextRestore) {
    Search s({{"A", {}}});
    s.queue("other");
    s.hold("r", {"A", std::nullopt});
    EXPECT_EQ(Names{"r"}, s.restore());
}

TEST(ReservesTests, ReservesOnADecisionReturnOneAtATimeAndOnItsChildTogether) {
    Search s({{"P", {}}, {"x", "P"}, {"y", "P"}});
    s.hold("x", {"P"});
    s.hold("y", {"P"});
    EXPECT_EQ(Names{"x"}, s.restore());
    EXPECT_EQ(Names{}, s.restore());
    s.take("x");
    EXPECT_EQ(Names{"y"}, s.restore());

    Search child({{"P", {}}, {"A", "P"}, {"x", "P"}, {"y", "P"}});
    child.hold("x", {"A"});
    child.hold("y", {"A"});
    EXPECT_EQ((Names{"x", "y"}), child.restore());
}

TEST(ReservesTests, ReservesOfNodesThatDieTogetherReturnDeepestFirst) {
    Search s({{"P", {}}, {"A", "P"}, {"x", "P"}, {"y", "A"}});
    s.queue("A");
    s.hold("x", {"P"}, 1);
    s.hold("y", {"A"}, 2);
    s.take("A");
    EXPECT_EQ(Names{"y"}, s.restore());  // and P lives again
    s.take("y");
    EXPECT_EQ(Names{"x"}, s.restore());
}

TEST(ReservesTests, AReserveOfASucceededNodeNeverReturns) {
    Search s({{"A", {}}, {"B", {}}});
    s.state.succeeded_nodes->push_back("A");
    s.hold("r", {"B", "A"});
    EXPECT_EQ(Names{}, s.restore());
    s.queue("B");
    s.take("B");
    EXPECT_EQ(Names{}, s.restore());
}

TEST(ReservesTests, AHeldSideKeepsItsDecisionAliveUntilItIsTried) {
    Search s({{"P", {}}, {"f", "P"}, {"side", "P"}});
    s.queue("f");
    s.hold("r", {"P"});
    HeldAlternative side = reserve({at("side")}, Watch{"f"});
    side.behind = Names{"f"};
    s.reserves->hold("held side", side);
    EXPECT_EQ(2, s.live("P"));
    s.take("f");
    EXPECT_EQ(Names{"side"}, s.restore());
    EXPECT_EQ(1, s.live("side"));  // counted where it is queued, no longer where it was held
    s.take("side");
    EXPECT_EQ(Names{"r"}, s.restore());
}

TEST(ReservesTests, AHeldSiblingIsDroppedOnceAnArrivalBelowTheExpandedOneIsValidated) {
    // The siblings decide under two parents: the held one can no longer return, so its own parent does not wait for it.
    Search s({{"A", {}}, {"B", {}}, {"expanded", "A"}, {"held", "B"}});
    s.queue("expanded");
    s.hold("r", {"B"});
    HeldAlternative sibling = reserve({at("held")}, Watch{"expanded"});
    sibling.behind = Names{"expanded"};
    s.reserves->hold("sibling", sibling);
    EXPECT_EQ(1, s.live("B"));
    EXPECT_EQ(Names{}, s.restore());
    for (const char* node : {"expanded", "A", kFrameStart}) s.state.succeeded_nodes->push_back(node);
    s.reserves.emplace(s.state);
    EXPECT_EQ(0, s.live("B"));
    EXPECT_EQ(Names{"r"}, s.restore());
}

TEST(ReservesTests, AReserveGoesWithAnyDroppedNodeItWaitsOn) {
    for (const bool other_dies_first : {false, true}) {
        SCOPED_TRACE(other_dies_first);
        Search s({{"P", {}}, {"A", "P"}, {"B", "P"}, {"C", "P"}});
        for (const char* node : {"A", "B", "C"}) s.queue(node);
        s.hold("both", {"A", "B"});
        s.hold("B only", {"B"});
        s.hold("P's", {"P"});
        if (other_dies_first) {
            s.take("B");
            EXPECT_EQ(Names{"B only"}, s.restore());
            s.take("B only");
        }
        s.state.pending.erase(s.state.pending.begin());  // A left the queue for its group
        const std::vector<Reserves::Gone> gone = s.reserves->drop("A");
        ASSERT_EQ(1u, gone.size());
        EXPECT_EQ("both", node_id(*gone[0].program));
        EXPECT_EQ("A", gone[0].waited_on);
        EXPECT_TRUE(s.reserves->dropped(NodeId{"A"}));
        EXPECT_TRUE(s.reserves->dropped(NodeId{"both"}));
        EXPECT_FALSE(s.reserves->dropped(NodeId{"B"}));
        s.hold("late", {"A"});  // held after the drop
        s.reserves->restore({}, by_rank);
        EXPECT_EQ(0, s.live("A"));
        while (!s.state.pending.empty()) {
            const std::string node = node_id(s.state.pending.begin()->second).value();
            EXPECT_TRUE(node != "both" && node != "late") << node;
            s.take(node);
            s.restore();
        }
        // The decision before was not dropped: what waits on it came back.
        EXPECT_EQ(1, s.state.alternatives->find("held P's")->next);
        EXPECT_EQ(0, s.state.alternatives->find("held both")->next);
        EXPECT_EQ(0, s.state.alternatives->find("held late")->next);
    }
}

TEST(ReservesTests, ADroppedNodesHeldSiblingsAndWhatWaitsOnThemGoToo) {
    // The held sibling was live work at its node, under another decision: that decision no longer waits for it.
    Search s({{"A", {}}, {"B", {}}, {"expanded", "A"}, {"held", "B"}, {"next", "B"}});
    s.queue("expanded");
    s.hold("next", {"held"});
    s.hold("r", {"B"});
    HeldAlternative sibling = reserve({at("held")}, Watch{"expanded"});
    sibling.behind = Names{"expanded"};
    s.reserves->hold("sibling", sibling);
    EXPECT_EQ(1, s.live("B"));
    s.state.pending.clear();
    const std::vector<Reserves::Gone> gone = s.reserves->drop("expanded");
    ASSERT_EQ(2u, gone.size());
    EXPECT_EQ("held", node_id(*gone[0].program));
    EXPECT_EQ("expanded", gone[0].waited_on);
    EXPECT_EQ("next", node_id(*gone[1].program));
    EXPECT_EQ("held", gone[1].waited_on);
    EXPECT_EQ(Names{"r"}, s.restore());
    EXPECT_EQ(0, s.live("held"));
    // Dropped again, nothing is counted twice; a saved state keeps it.
    Continuation saved = test::saved_and_resumed(s.state);
    Reserves again(saved);
    EXPECT_TRUE(again.dropped(NodeId{"held"}));
    EXPECT_EQ(s.live("B"), again.live("B"));
    EXPECT_TRUE(again.restore({}, by_rank).empty());
}

TEST(ReservesTests, FrameWorkKeepsItsNodeAlive) {
    Search s({{"A", {}}});
    s.queue("A");
    s.hold("r", {"A"});
    s.take("A");
    EXPECT_EQ(Names{}, s.restore({"A"}));  // added while A was in progress
    EXPECT_EQ(Names{}, s.restore());
    EXPECT_EQ(1, s.live("A"));
}

// A random search beside a reference: at each restore both must queue the same programs in the same order, and every
// node's count must equal a fresh count of the state.
struct RandomSearch {
    test::Random random;
    Search search;
    std::vector<NodeId> frame_work;  // all of it; `reported` of them were passed on
    std::size_t reported = 0;
    Names nodes{"root"};
    std::map<std::string, std::set<std::string>> alive_watch;  // by reserve, at the last restore
    std::map<std::string, std::int64_t>& seen;                 // how often each case occurred

    RandomSearch(std::uint64_t seed, std::map<std::string, std::int64_t>& cases)
        : random(seed), search({{"root", {}}}), seen(cases) {
        search.queue("root");
    }

    Program fresh(const NodeId& parent) {  // a program at a new node
        const std::string node = "n" + std::to_string(nodes.size());
        nodes.push_back(node);
        search.reserves->link(node, parent);
        return at(node, random.randbelow(3));
    }

    void enqueue(const Program& program) {
        search.reserves->add(node_id(program));
        (random.randbelow(5) ? search.state.pending : search.state.ready).emplace(by_rank(program), program);
    }

    void restore() {
        Continuation expected = search.state;
        std::vector<Program> extra;
        for (const NodeId& node : frame_work) extra.push_back(at(node));
        const std::vector<NodeId> wanted = node_ids(restore_by_walking(expected, extra, by_rank));
        const std::vector<NodeId> added(frame_work.begin() + static_cast<std::ptrdiff_t>(reported), frame_work.end());
        reported = frame_work.size();
        ASSERT_EQ(wanted, node_ids(search.reserves->restore(added, by_rank)));
        ASSERT_EQ(expected.pending.size(), search.state.pending.size());
        const std::vector<Program> left = test::waiting(expected.pending), right = test::waiting(search.state.pending);
        for (std::size_t i = 0; i < left.size(); ++i) ASSERT_EQ(node_id(left[i]), node_id(right[i]));
        for (std::size_t i = 0; i < expected.alternatives->items.size(); ++i) {
            const HeldAlternative& got = search.state.alternatives->items[i].second;
            ASSERT_EQ(expected.alternatives->items[i].second.next, got.next);
            ASSERT_EQ(expected.alternatives->items[i].second.restored, got.restored);
        }
        Reserves counted(search.state);
        for (const NodeId& node : frame_work) counted.add(node);
        for (const std::string& node : nodes) ASSERT_EQ(counted.live(node), search.live(node)) << node;
        ASSERT_EQ(counted.live(kFrameStart), search.live(kFrameStart));
        seen["returned together"] += wanted.size() > 1;
        watch_cases();
    }

    void watch_cases() {
        for (const auto& [key, held] : search.state.alternatives->items) {
            if (!held.watch || held.watch->size() < 2) continue;
            std::set<std::string> alive;
            for (const NodeId& node : *held.watch)
                if (node && search.live(*node)) alive.insert(*node);
            const auto last = alive_watch.find(key);
            if (last != alive_watch.end() && held.next == 0) {
                const std::set<std::string>& was = last->second;
                const bool died = !std::includes(alive.begin(), alive.end(), was.begin(), was.end());
                seen["moved"] += died && !alive.empty();
                seen["revived"] += !std::includes(was.begin(), was.end(), alive.begin(), alive.end());
            }
            if (held.next > 0 && last != alive_watch.end()) seen["several nodes"] += 1;
            if (held.next > 0)
                alive_watch.erase(key);
            else
                alive_watch[key] = std::move(alive);
        }
    }

    void hold(const std::string& decision) {
        HeldAlternative held = reserve({fresh(random.randbelow(3) ? NodeId{decision} : NodeId{})}, std::nullopt,
                                       random.randbelow(3));
        if (!random.randbelow(4)) held.backward = true;
        std::string key = "held " + std::to_string(nodes.size());
        if (random.randbelow(5)) {
            held.watch.emplace();
            for (std::int64_t n = random.randint(1, 4); n > 0; --n) {
                // Mostly new nodes, which are likely alive.
                const std::int64_t size = static_cast<std::int64_t>(nodes.size());
                const std::int64_t back = std::min(size, random.randbelow(2) ? 6 : size);
                held.watch->push_back(nodes[static_cast<std::size_t>(size - 1 - random.randbelow(back))]);
            }
            if (!random.randbelow(20)) held.watch->push_back(random.randbelow(2) ? NodeId{} : NodeId{kFrameStart});
            seen["held on dead nodes"] += std::none_of(held.watch->begin(), held.watch->end(),
                                                       [&](const NodeId& id) { return id && search.live(*id); });
        } else {  // a node's own alternatives, one after another
            key = decision;
            held.programs.push_back(fresh(decision));
            seen["held twice under one key"] += search.state.alternatives->contains(key);
        }
        search.reserves->hold(key, std::move(held));
    }

    void side(const std::string& decision) {
        const SideReserve sides{{fresh(decision), fresh(decision)}, {}, {}};
        search.state.side_reserves->push_back(sides);
        for (const Program& p : sides.programs) search.reserves->add(node_id(p));
    }

    void settle_side() {
        std::vector<SideReserve>& sides = *search.state.side_reserves;
        if (sides.empty()) return;
        const SideReserve settled = sides.front();
        sides.erase(sides.begin());
        const bool slack = random.randbelow(2);
        for (const Program& p : settled.programs) {
            if (slack) {
                HeldAlternative held = reserve({p}, Watch{random.choice(nodes)}, random.randbelow(3));
                held.behind = Names{*held.watch->front()};
                search.reserves->hold("side " + *node_id(p), std::move(held));
                seen["held side"] += 1;
            } else {
                enqueue(p);
            }
            search.reserves->finish(node_id(p));
        }
    }

    void succeed(std::string node) {  // with its ancestors, as DfsSearch::succeed
        for (bool more = true; more;) {
            search.state.succeeded_nodes->push_back(node);
            const NodeId* parent = search.state.decision_parents->find(node);
            more = parent && *parent;
            if (more) node = **parent;
        }
        seen["success"] += 1;
    }

    void rebuild() {
        const Continuation saved = test::saved_and_resumed(search.state);
        search.state = saved;
        search.reserves.emplace(search.state);
        reported = 0;
    }

    // Waiting programs move into an open sibling group with the counts they had, and leave it one at a time.
    void group() {
        Continuation& s = search.state;
        if (s.group) {
            SiblingGroup& g = *s.group;
            std::optional<std::string> left;
            if (!g.members.empty()) {
                left = node_id(g.members.front());
                g.members.erase(g.members.begin());
            } else {
                std::vector<SolvedSibling>& solved = g.solutions.empty() ? g.kept : g.solutions;
                left = node_id(solved.front().program);
                solved.erase(solved.begin());
            }
            if (!random.randbelow(6)) {  // a faster landing beat it
                const std::size_t went = search.reserves->drop(left.value()).size();
                seen["dropped"] += 1;
                seen["went with it"] += went > 0;
            } else {
                search.reserves->finish_at_restore(left);
            }
            if (g.members.empty() && g.solutions.empty() && g.kept.empty()) s.group.reset();
            return;
        }
        for (std::int64_t n = random.randint(1, 4); n > 0 && !s.pending.empty(); --n) {
            if (!s.group) s.group.emplace();
            const Program program = s.pending.begin()->second;
            s.pending.erase(s.pending.begin());
            const std::int64_t place = random.randbelow(3);
            if (place == 0)
                s.group->members.push_back(program);
            else
                (place == 1 ? s.group->solutions : s.group->kept).push_back({program, "taken"});
            seen["grouped"] += 1;
        }
    }

    void step() {
        restore();
        if (testing::Test::HasFatalFailure()) return;
        Continuation& s = search.state;
        if (!random.randbelow(4)) group();
        ProgramQueue& queue = !s.ready.empty() && !random.randbelow(3) ? s.ready : s.pending;
        if (queue.empty()) {  // the frame ran out: start again somewhere
            enqueue(fresh(random.choice(nodes)));
            return;
        }
        const auto taken = std::next(queue.begin(), random.randbelow(static_cast<std::int64_t>(queue.size())));
        const Program program = taken->second;
        const std::string node = node_id(program).value();
        queue.erase(taken);
        search.reserves->finish_at_restore(node);
        if (!random.randbelow(60)) {  // stopped in its solve, saved and resumed
            s.node_in_flight = program;
            rebuild();
            search.reserves->finish_at_restore(node);
            s.node_in_flight.reset();
            seen["resumed in progress"] += 1;
        }
        for (std::int64_t n = std::max<std::int64_t>(0, random.randbelow(5) - 1); n > 0; --n)
            enqueue(random.randbelow(4) ? fresh(node) : at(node, random.randbelow(3)));  // or one that opens no decision
        if (!random.randbelow(3)) hold(node);
        if (!random.randbelow(12)) side(node);
        if (!random.randbelow(12)) settle_side();
        if (!random.randbelow(40)) frame_work.push_back(random.choice(nodes));
        if (!random.randbelow(100)) {  // the frame scored its arrivals between two generations
            restore();
            if (testing::Test::HasFatalFailure()) return;
            frame_work.clear();
            if (random.randbelow(2)) succeed(random.choice(nodes));
            rebuild();
        }
    }
};

TEST(ReservesTests, RandomSearchesRestoreAsAWalkFromEveryLiveProgramDoes) {
    std::map<std::string, std::int64_t> seen;
    for (std::uint64_t seed = 0; seed < 20; ++seed) {
        SCOPED_TRACE(seed);
        RandomSearch random(seed, seen);
        for (int i = 0; i < 200; ++i) {
            random.step();
            if (HasFatalFailure()) return;
        }
    }
    for (const char* name : {"returned together", "moved", "revived", "several nodes", "held on dead nodes",
                             "held twice under one key", "held side", "success", "resumed in progress",
                             "grouped", "dropped", "went with it"})
        EXPECT_GT(seen[name], 0) << name;
}

}  // namespace
}  // namespace pkc
