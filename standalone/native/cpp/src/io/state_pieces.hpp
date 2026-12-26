// The final save's encoding of the search state: the same objects as CheckpointEncoder::encode makes of the state's whole
// JSON tree, without building that tree. The state's outer records are walked field by field and their lists and maps
// item by item; each remaining part (a program, a solved node, a held alternative) becomes JSON, is encoded and dropped.
// A state that is not to be resumed leaves out the programs still to be tried, most of a long search's state, keeping
// what the solve report (tools/profiling/trace.py, node_trace) reads of them.
#pragma once

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include "../codec.hpp"
#include "../search/application_records.hpp"
#include "../value_ops.hpp"
#include "pkc/io/checkpoint_store.hpp"

namespace pkc {

class StatePieces {
public:
    // `windows` are the stored audit windows, which the DFS state's windows are written as references to.
    StatePieces(CheckpointEncoder& encoder, const std::vector<std::string>& windows, bool resumable)
        : encoder_(encoder), windows_(windows), resumable_(resumable) {}

    std::string encode(const EventSearchState& state) { return text(piece(state)); }

private:
    // An encoded part, or its JSON while it is flat: the encoder writes a container of only flat items as one JSON text,
    // so a flat part waits for its parent's other items.
    using Piece = std::variant<Value, std::string>;

    // The records walked field by field; their describe() lists the fields.
    template <class T>
    static constexpr bool kWalked =
        std::is_same_v<T, EventSearchState> || std::is_same_v<T, DfsState> || std::is_same_v<T, Frame> ||
        std::is_same_v<T, GenerationReport> || std::is_same_v<T, Continuation>;

    template <class T>
    struct IsShared : std::false_type {};
    template <class T>
    struct IsShared<std::shared_ptr<T>> : std::true_type {};

    std::string text(const Piece& piece) {
        const Value* flat = std::get_if<Value>(&piece);
        return flat ? encoder_.encode_once(*flat) : std::get<std::string>(piece);
    }

    Piece whole(const Value& value) {
        if (CheckpointEncoder::flat(value)) return value;
        return encoder_.encode_once(value);
    }

    static bool all_flat(const std::vector<std::pair<std::string, Piece>>& items) {
        for (const auto& [_, item] : items)
            if (!std::holds_alternative<Value>(item)) return false;
        return true;
    }

    Piece object_of(std::vector<std::pair<std::string, Piece>> items) {
        if (all_flat(items)) {
            Object out;
            for (auto& [key, item] : items) out.emplace_back(key, std::move(std::get<Value>(item)));
            return whole(object(std::move(out)));
        }
        std::vector<std::pair<std::string, std::string>> encoded;
        for (const auto& [key, item] : items) encoded.emplace_back(key, text(item));
        return encoder_.entries(encoded);
    }

    Piece list_of(std::vector<std::pair<std::string, Piece>> items) {  // the keys are unused
        if (all_flat(items)) {
            Array out;
            for (auto& [_, item] : items) out.push_back(std::move(std::get<Value>(item)));
            return whole(array(std::move(out)));
        }
        std::vector<std::string> encoded;
        for (const auto& [_, item] : items) encoded.push_back(text(item));
        return encoder_.list(encoded);
    }

    template <class R>
    struct Fields {  // a describe() visitor
        StatePieces& out;
        std::vector<std::pair<std::string, Piece>> items{};

        template <class T>
        void req(const char* key, const T& value) {
            if constexpr (std::is_same_v<R, DfsState>)
                if (std::string_view(key) == "windows") {
                    items.emplace_back(key, out.windows_.empty() ? Piece{array({})}
                                                                 : Piece{out.encoder_.references(out.windows_)});
                    return;
                }
            if constexpr (std::is_same_v<R, Continuation>)
                if (!out.resumable_) {
                    const std::string_view name(key);
                    if constexpr (std::is_same_v<T, ProgramQueue>)
                        items.emplace_back(key, out.waiting_nodes(value));
                    else if constexpr (std::is_same_v<T, SiblingGroup>)
                        items.emplace_back(key, out.group_nodes(value));
                    else if constexpr (std::is_same_v<T, OrderedMap<HeldAlternative>>)
                        items.emplace_back(key, out.held_alternatives(value));
                    else if (name == "seen" || name == "sideReserves")
                        items.emplace_back(key, Piece{array({})});
                    else
                        items.emplace_back(key, out.piece(value));
                    return;
                }
            items.emplace_back(key, out.piece(value));
        }
        template <class T>
        void opt(const char* key, const std::optional<T>& value) {
            if (value) req(key, *value);
        }
        template <class T>
        void opt(const char* key, const std::shared_ptr<const T>& value) {
            if (value) req(key, *value);
        }
    };

    // A program only by the nodes the report counts it under.
    static Value nodes_of(const Program& program) {
        const SearchNotes& notes = program.notes;
        Object nodes;
        if (notes.decision_parent) nodes.emplace_back("decisionParent", codec::encode(*notes.decision_parent));
        if (notes.decision_node) nodes.emplace_back("decisionNode", codec::encode(*notes.decision_node));
        if (notes.needs_node_solve) nodes.emplace_back("needsNodeSolve", codec::encode(*notes.needs_node_solve));
        return object(std::move(nodes));
    }

    // A queue's entries without their keys, their programs reduced.
    Piece waiting_nodes(const ProgramQueue& queue) {
        std::vector<std::pair<std::string, Piece>> items;
        for (const auto& [_, program] : queue) items.emplace_back("", whole(array({kNull, nodes_of(program)})));
        return list_of(std::move(items));
    }

    // The open group in its saved shape, its programs reduced.
    Piece group_nodes(const SiblingGroup& group) {
        Array members;
        for (const Program& program : group.members) members.push_back(nodes_of(program));
        const auto solved = [](const std::vector<SolvedSibling>& siblings) {
            Array out;
            for (const SolvedSibling& s : siblings)
                out.push_back(object({{"program", nodes_of(s.program)}, {"taken", codec::encode(s.taken)}}));
            return array(std::move(out));
        };
        Object out;
        if (group.sibling) out.emplace_back("sibling", codec::encode(*group.sibling));
        out.emplace_back("members", array(std::move(members)));
        out.emplace_back("solutions", solved(group.solutions));
        out.emplace_back("kept", solved(group.kept));
        return whole(object(std::move(out)));
    }

    // The report shows a held backward move's program; the others' are left out.
    Piece held_alternatives(const OrderedMap<HeldAlternative>& alternatives) {
        std::vector<std::pair<std::string, Piece>> items;
        for (const auto& [key, held] : alternatives.items) {
            if (held.backward.value_or(false))
                items.emplace_back(key, piece(held));
            else
                items.emplace_back(
                    key, piece(HeldAlternative{{}, held.restored, held.next, held.watch, held.behind, held.depth, held.backward}));
        }
        return object_of(std::move(items));
    }

    template <class T>
    Piece piece(const T& value) {
        if constexpr (kWalked<T>) {
            Fields<T> fields{*this};
            codec::describe(value, fields, static_cast<T*>(nullptr));
            return object_of(std::move(fields.items));
        } else {
            return whole(codec::encode(value));
        }
    }
    Piece piece(const Generation& generation) {
        return generation.report ? piece(*generation.report) : Piece{object({})};
    }
    template <class T>
    Piece piece(const std::optional<T>& value) {
        return value ? piece(*value) : Piece{kNull};
    }
    template <class T>
    Piece piece(const std::shared_ptr<T>& value) {
        return piece(*value);
    }
    template <class T>
    Piece piece(const std::vector<T>& values) {
        if constexpr (codec::IsRecord<T>::value || IsShared<T>::value) {
            std::vector<std::pair<std::string, Piece>> items;
            for (const T& value : values) items.emplace_back("", piece(value));
            return list_of(std::move(items));
        } else {
            return whole(codec::encode(values));
        }
    }
    template <class T>
    Piece piece(const OrderedMap<T>& map) {
        std::vector<std::pair<std::string, Piece>> items;
        for (const auto& [key, value] : map.items) items.emplace_back(key, piece(value));
        return object_of(std::move(items));
    }
    template <class K, class T>
    Piece piece(const std::multimap<K, T>& map) {
        std::vector<std::pair<std::string, Piece>> items;
        for (const auto& [key, value] : map) items.emplace_back("", whole(codec::encode(std::tie(key, value))));
        return list_of(std::move(items));
    }

    CheckpointEncoder& encoder_;
    const std::vector<std::string>& windows_;
    const bool resumable_;
};

}  // namespace pkc
