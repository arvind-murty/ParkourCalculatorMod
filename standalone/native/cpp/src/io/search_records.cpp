// The search records writer: one canonical JSON line per event of the opt-in record stream.
// Contract: docs/design/SEARCH_RECORDS.md#contract
#include "pkc/io/search_records.hpp"

#include <stdexcept>
#include <type_traits>

#include "pkc/canonical.hpp"
#include "../search/dfs_state_records.hpp"
#include "../value_ops.hpp"

namespace pkc {

SearchRecords::SearchRecords(const std::string& path, bool append)
    : out_(path, append ? std::ios::out | std::ios::app : std::ios::out | std::ios::trunc) {
    if (!out_) throw std::runtime_error("cannot write search records to " + path);
}

void SearchRecords::write(const Value& event) {
    out_ << canonical_json(event) << '\n';
    if (!out_) throw std::runtime_error("search records write failed");
}

void SearchRecords::write(const SearchEvent& event) {
    std::visit([&](const auto& e) {
        codec::Writer v(28);
        using Event = std::decay_t<decltype(e)>;
        if constexpr (std::is_same_v<Event, CandidateEvent>) {
            v.req("event", std::string("candidate"));
            v.req("frame", e.frame);
            v.req("candidate", e.candidate);
            v.req("sibling", e.sibling);
            v.req("parentNode", e.parent_node);
            v.req("parentTicks", e.parent_ticks);
            v.req("node", e.node);
            const bool expansion = std::holds_alternative<ExpansionRule>(e.rule);
            v.req("source", std::string(expansion ? "expansion" : "faster_takeoffs"));
            codec::Writer rule(3);
            if (expansion) {
                const ExpansionRule& r = std::get<ExpansionRule>(e.rule);
                rule.req("type", r.type);
                rule.req("ordinal", r.ordinal);
            } else {
                const TakeoffRule& r = std::get<TakeoffRule>(e.rule);
                rule.req("role", r.role);
                rule.req("k", r.k);
                rule.opt("entry", r.entry);
            }
            v.req("rule", rule.done());
            codec::Writer movement(8);
            movement.req("type", e.movement.type);
            movement.req("cases", e.movement.cases);
            movement.req("ticks", e.movement.ticks);
            movement.req("runTicks", e.movement.run_ticks);
            movement.req("jump", e.movement.jump);
            movement.req("support", e.movement.support);
            movement.req("target", e.movement.target);
            movement.req("sides", e.movement.sides);
            v.req("movement", movement.done());
            v.req("fate", e.fate);
            v.req("moveKey", e.move_key);
            v.opt("proof", e.proof);
            v.opt("reserve", e.reserve);
            v.opt("fit", e.fit);
            v.opt("ceilingFit", e.ceiling_fit);
            v.opt("backwardRules", e.backward_rules);
            v.opt("backward", e.backward);
            if (e.label) {
                codec::Writer label(7);
                label.req("T", e.label->T);
                label.req("start", e.label->start);
                label.req("J", e.label->J);
                label.req("R", e.label->R);
                label.req("A", e.label->A);
                label.req("tickCost", e.label->tick_cost);
                label.req("mode", e.label->mode);
                v.req("label", label.done());
            }
        } else {
            v.req("event", std::string("fate"));
            v.req("candidate", e.candidate);
            v.req("fate", e.fate);
            v.opt("frame", e.frame);
            v.opt("node", e.node);
            codec::describe_transition_details(e, v);
            v.opt("record", e.record);
            v.opt("source", e.source);
            v.opt("child", e.child);
            v.opt("proof", e.proof);
            v.opt("outcome", e.outcome);
            v.opt("decision", e.decision);
            v.opt("reserve", e.reserve);
            if (e.query) {
                codec::Writer query(2);
                if (*e.query) {
                    query.req("status", (*e.query)->status);
                    query.opt("termination", (*e.query)->termination);
                }
                v.req("query", query.done());
            }
            if (e.alternatives) {
                Array alternatives;
                for (const RecordedAlternative& a : *e.alternatives)
                    alternatives.push_back(object({{"candidate", text(a.candidate)}, {"node", codec::encode(a.node)}}));
                v.req("alternatives", array(std::move(alternatives)));
            }
            v.opt("solvedObjective", e.solved_objective);
            v.opt("guide", e.guide);
            v.opt("guideDistance", e.guide_distance);
            v.opt("kept", e.kept);
            v.opt("sameEnd", e.same_end);
            v.opt("beatenBy", e.beaten_by);
            v.opt("waitedOn", e.waited_on);
        }
        write(v.done());
    }, event);
}

}  // namespace pkc
