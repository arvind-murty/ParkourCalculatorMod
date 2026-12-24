#include "pkc/frame/moves.hpp"

#include <optional>
#include <set>
#include <string>

#include "../codec.hpp"
#include "../program_records.hpp"

namespace pkc::frame {

std::string move_of(const MovementChoice& choice) {
    std::string kind = !choice.profile.jump.empty() && choice.profile.jump.front() ? "jump" : "run";
    for (const CaseEvent& event : choice.profile.case_events) kind = std::string(codec::enum_name(event.movement_case));
    return kind;
}

std::string describe(const MovementChoice& choice) {
    std::set<std::string> sides;
    for (const ConstraintRow& row : choice.profile.position_constraints) {
        const std::string& name = row.name ? *row.name : "";
        if (name.size() > 8 && name.compare(name.size() - 8, 8, ":outside") == 0 &&
            (row.mode == ConstraintMode::x || row.mode == ConstraintMode::z))
            sides.insert(std::string(1, row.mode == ConstraintMode::x ? 'x' : 'z') +
                         (row.cmp == Comparison::greater_equal ? "+" : "-"));
    }
    std::string move = move_of(choice);
    for (const std::string& side : sides) move += " " + side;
    const std::optional<std::string>& onto = choice.terminal_support;
    return move + " " + std::to_string(choice.profile.duration) + "t onto " + (onto ? *onto : "air");
}

}  // namespace pkc::frame
