#include "pkc/search/reserves.hpp"

#include <algorithm>
#include <stdexcept>
#include <tuple>
#include <utility>

#include "pkc/search/frontier.hpp"

namespace pkc {
namespace {

NodeId node_id(const Program& program) { return program.notes.decision_node.value_or(NodeId{}); }

}  // namespace

Reserves::Reserves(Continuation& state) : state_(&state) {
    if (state.dropped_nodes) dropped_.insert(state.dropped_nodes->begin(), state.dropped_nodes->end());
    if (state.decision_parents)
        for (const auto& [id, parent] : state.decision_parents->items) {
            Node& child = node(id);
            child.parent = &node(parent);
            child.linked = true;
        }
    for (const ProgramQueue* queue : {&state.pending, &state.ready})
        for (const auto& [_, program] : *queue) add(node_id(program));
    if (state.group) {
        for (const Program& program : state.group->members) add(node_id(program));
        for (const std::vector<SolvedSibling>* solved : {&state.group->solutions, &state.group->kept})
            for (const SolvedSibling& sibling : *solved) add(node_id(sibling.program));
    }
    if (state.node_in_flight) add(node_id(*state.node_in_flight));
    if (state.expansion) add(node_id(state.expansion->program));
    if (state.side_reserves)
        for (const SideReserve& reserve : *state.side_reserves)
            for (const Program& program : reserve.programs) add(node_id(program));
    if (!state.alternatives) return;
    for (std::size_t i = 0; i < state.alternatives->items.size(); ++i) {
        const auto& [key, reserve] = state.alternatives->items[i];
        if (held_live(reserve, key)) add(node_id(reserve.programs.at(0)));
        unfiled_.push_back(i);
    }
}

Reserves::Node& Reserves::node(const NodeId& id) {
    const bool start = !id || id->empty() || *id == kFrameStart;
    const auto [found, created] = nodes_.try_emplace(start ? std::string(kFrameStart) : *id);
    Node& out = found->second;  // stays put when the map grows, unlike `found`
    if (created && !start) out.parent = &node(std::nullopt);
    return out;
}

void Reserves::add(Node* node) {
    // The first live work at a node makes it one more live child of its parent.
    while (node && node->live++ == 0) node = node->parent;
}

void Reserves::finish(Node* node) {
    for (; node; node = node->parent) {
        if (node->live <= 0) throw std::logic_error("Finished work that was never counted at its decision node");
        if (--node->live > 0) return;
        if (!node->waiting.empty()) died_.push_back(node);
    }
}

void Reserves::link(const std::string& id, const NodeId& parent) {
    Node& child = node(id);
    if (std::exchange(child.linked, true))
        (*state_->decision_parents)[id] = parent;
    else
        state_->decision_parents->items.emplace_back(id, parent);
    Node* const old = std::exchange(child.parent, &node(parent));
    if (child.live == 0 || child.parent == old) return;
    add(child.parent);
    finish(old);
}

void Reserves::add(const NodeId& id) { add(&node(id)); }

void Reserves::finish(const NodeId& id) { finish(&node(id)); }

void Reserves::finish_at_restore(const NodeId& id) { in_progress_.push_back(id); }

void Reserves::hold(const std::string& key, HeldAlternative reserve) {
    auto& items = state_->alternatives->items;
    if (held_live(reserve, key)) add(node_id(reserve.programs.at(0)));
    const auto found = std::find_if(items.begin(), items.end(), [&](const auto& item) { return item.first == key; });
    unfiled_.push_back(static_cast<std::size_t>(found - items.begin()));
    if (found == items.end()) {
        items.emplace_back(key, std::move(reserve));
        return;
    }
    // The old one may still be filed under a node: restore checks what it finds there against the new one.
    if (held_live(found->second, key)) finish(node_id(found->second.programs.at(0)));
    found->second = std::move(reserve);
}

std::vector<Reserves::Gone> Reserves::drop(const std::string& node) {
    std::vector<Gone> gone;
    if (!state_->dropped_nodes) state_->dropped_nodes.emplace();
    std::vector<std::string> left{node};
    while (!left.empty()) {
        const std::string id = std::move(left.back());
        left.pop_back();
        if (dropped_.count(id)) continue;
        if (state_->alternatives)
            for (const auto& [key, reserve] : state_->alternatives->items) {
                if (!reserve.watch || !returnable(reserve, key) ||
                    std::find(reserve.watch->begin(), reserve.watch->end(), NodeId{id}) == reserve.watch->end())
                    continue;
                const Program& next = reserve.programs.at(static_cast<std::size_t>(reserve.next));
                if (held_live(reserve, key)) finish_at_restore(node_id(next));
                gone.push_back({&next, id});
                if (const NodeId below = node_id(next)) left.push_back(*below);
            }
        dropped_.insert(id);
        state_->dropped_nodes->push_back(id);
    }
    finish_at_restore(node);
    return gone;
}

bool Reserves::dropped(const NodeId& node) const { return node && dropped_.count(*node); }

bool Reserves::returnable(const HeldAlternative& reserve, const std::string& key) const {
    // A reserve is for when everything it waits on failed.
    if (reserve.next >= static_cast<std::int64_t>(reserve.programs.size())) return false;
    if (reserve.watch && std::any_of(reserve.watch->begin(), reserve.watch->end(),
                                     [&](const NodeId& id) { return dropped(id); }))
        return false;
    if (!state_->succeeded_nodes) return true;
    const std::vector<std::string>& succeeded = *state_->succeeded_nodes;
    const auto won = [&](const std::string& id) {
        return std::find(succeeded.begin(), succeeded.end(), id) != succeeded.end();
    };
    if (won(key)) return false;
    if (reserve.watch)
        for (const NodeId& id : *reserve.watch)
            if (id && won(*id)) return false;
    return true;
}

bool Reserves::held_live(const HeldAlternative& reserve, const std::string& key) const {
    return reserve.behind && reserve.next == 0 && returnable(reserve, key);
}

Reserves::Node* Reserves::living(const HeldAlternative& reserve, const std::string& key) {
    const auto alive = [&](const std::string& id) -> Node* {
        const auto found = nodes_.find(id);
        return found != nodes_.end() && found->second.live > 0 ? &found->second : nullptr;
    };
    if (reserve.watch) {
        for (const NodeId& id : *reserve.watch)
            if (Node* const node = id ? alive(*id) : nullptr) return node;
    } else if (Node* const node = alive(key)) {
        return node;
    }
    for (const std::string& id : reserve.restored)
        if (Node* const node = alive(id)) return node;
    return nullptr;
}

std::vector<const Program*> Reserves::restore(const std::vector<NodeId>& frame_work, const PriorityHook& priority) {
    for (const NodeId& id : frame_work) add(id);
    for (const NodeId& id : std::exchange(in_progress_, {})) finish(id);
    std::vector<std::size_t> found = std::exchange(unfiled_, {});
    for (Node* const node : std::exchange(died_, {})) {
        if (node->live > 0) continue;
        found.insert(found.end(), node->waiting.begin(), node->waiting.end());
        node->waiting.clear();
    }
    if (found.empty()) return {};
    std::sort(found.begin(), found.end());
    found.erase(std::unique(found.begin(), found.end()), found.end());
    std::vector<std::tuple<std::int64_t, bool, PriorityKey, std::size_t>> order;
    for (const std::size_t i : found) {
        const auto& [key, reserve] = state_->alternatives->items[i];
        if (!returnable(reserve, key)) continue;
        if (Node* const node = living(reserve, key)) {
            node->waiting.push_back(i);
            continue;
        }
        const Program& next = reserve.programs.at(static_cast<std::size_t>(reserve.next));
        order.emplace_back(-reserve.depth.value_or(0), reserve.backward.value_or(false), priority(next), i);
    }
    std::sort(order.begin(), order.end());
    std::vector<const Program*> restored;
    for (const auto& entry : order) {
        const std::size_t i = std::get<std::size_t>(entry);
        auto& [key, reserve] = state_->alternatives->items[i];
        if (Node* const node = living(reserve, key)) {  // revived by a reserve queued before it
            node->waiting.push_back(i);
            continue;
        }
        const Program& program = reserve.programs.at(static_cast<std::size_t>(reserve.next));
        const NodeId id = node_id(program);
        restored.push_back(&state_->pending.emplace(std::get<PriorityKey>(entry), program)->second);
        add(id);
        if (held_live(reserve, key)) finish(id);
        ++reserve.next;
        // A move that opens no decision of its own (a held backward run-off at the frame start) has no node.
        reserve.restored.push_back(id.value_or(std::string(kFrameStart)));
        unfiled_.push_back(i);  // its next program waits on this one
    }
    return restored;
}

std::int64_t Reserves::live(const std::string& id) const {
    const auto found = nodes_.find(id);
    return found == nodes_.end() ? 0 : found->second.live;
}

std::vector<const Program*> restore_alternatives(Continuation& state, const std::vector<NodeId>& frame_work,
                                                 const PriorityHook& priority) {
    if (!state.alternatives) return {};
    return Reserves(state).restore(frame_work, priority);
}

}  // namespace pkc
