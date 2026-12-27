// Held-back moves ("reserves", Continuation::alternatives) and the decision nodes they wait on: a reserve returns to the
// queue once every node it waits on has died. A node is alive while live work is at or below it: queued, in the open
// sibling group, being solved or expanded, a held side variant or sibling, or work its frame has not finished
// (FrontierHooks::frame_work).
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/search/comparison.hpp"

namespace pkc {

struct Continuation;
struct HeldAlternative;

using NodeId = std::optional<std::string>;  // a decision node; null or empty is kFrameStart

// The node a frame's initial program decides at: every node of the frame descends from it.
inline constexpr const char* kFrameStart = "frameStart";

using PriorityHook = std::function<PriorityKey(const Program& program)>;  // a program's queue key, its id left empty

// Counts the live work at each node, so that a node's death is seen when it happens and only the reserves waiting on it
// are looked at. Every place that holds live work owns exactly one count: `add` when work enters a place, then `finish`
// when it leaves the old one, so a node never looks dead while its work moves.
class Reserves {
public:
    // Counts everything live in `state`, which it then updates in place.
    explicit Reserves(Continuation& state);
    Reserves(Reserves&&) = default;  // not copyable: the nodes point at each other

    void link(const std::string& node, const NodeId& parent);  // also in state.decision_parents
    void add(const NodeId& node);
    void finish(const NodeId& node);
    void finish_at_restore(const NodeId& node);  // work in progress: its children are queued by the next restore
    void hold(const std::string& key, HeldAlternative reserve);  // stores it in state.alternatives

    // A reserve that went with a dropped node: its program, where it is in state.alternatives, and the node it waited on.
    struct Gone {
        const Program* program;
        std::string waited_on;
    };
    // The solved landing at `node`, live work until now, left the search for good (O14). Every reserve waiting on it
    // goes too, even one that also waits on others, and what waits on those in turn. Nothing of theirs ever returns.
    std::vector<Gone> drop(const std::string& node);
    bool dropped(const NodeId& node) const;

    // Adds the frame's new work, finishes the work in progress, then queues the reserves that can return: the deepest
    // decision's first, its backward variants after its others, then in priority order. Queueing one revives nodes, so
    // reserves that wait on the same decision come back one at a time. Returns the programs queued, in that order, where
    // they now are in state.pending.
    std::vector<const Program*> restore(const std::vector<NodeId>& frame_work, const PriorityHook& priority);

    std::int64_t live(const std::string& node) const;  // its own live work plus its live children

private:
    struct Node {
        Node* parent = nullptr;  // null only for kFrameStart
        bool linked = false;     // its parent is in state.decision_parents, which is slow to search
        std::int64_t live = 0;
        std::vector<std::size_t> waiting;  // the reserves filed here, by position in state.alternatives
    };

    Node& node(const NodeId& id);
    void add(Node* node);
    void finish(Node* node);
    bool returnable(const HeldAlternative& reserve, const std::string& key) const;
    // Whether a held side or sibling counts as live work at its node. It stops once a node it waits on was dropped, or
    // an arrival below one was validated: it can never return, and its own decision, not always the arrival's, must not
    // wait for it (user, 2026-12-07: reserves are dropped once their reservation parent is feasible). Arrivals are only
    // validated between two Reserves, so counting it, or not, when one is built is enough.
    bool held_live(const HeldAlternative& reserve, const std::string& key) const;
    Node* living(const HeldAlternative& reserve, const std::string& key);  // a live node it waits on, else null

    Continuation* state_;
    std::unordered_map<std::string, Node> nodes_;
    std::vector<Node*> died_;         // nodes with reserves that died since the last restore; some may live again
    std::vector<std::size_t> unfiled_;  // reserves not filed under a node yet
    std::vector<NodeId> in_progress_;
    std::unordered_set<std::string> dropped_;  // state.dropped_nodes
};

// One restore of a frame whose generation is not running. `frame_work` is all of the frame's own live work.
std::vector<const Program*> restore_alternatives(Continuation& state, const std::vector<NodeId>& frame_work,
                                                 const PriorityHook& priority);

}  // namespace pkc
