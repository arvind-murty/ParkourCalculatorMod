#include "pkc/frame/moves.hpp"

#include <algorithm>
#include <set>
#include <string>

#include "../codec.hpp"
#include "../program_records.hpp"

namespace pkc::frame {

std::optional<std::array<double, 4>> face_region(const GenerationContext& context, const Program& program) {
    if (!program.terminal_support || program.profile.position.empty()) return std::nullopt;
    const double feet = program.profile.position.back();
    std::optional<std::array<double, 4>> out;
    for (const Face* face : context_top_faces(context)) {
        if (face->plane != feet || face->name != *program.terminal_support) continue;
        for (const Rect& box : face->regions)
            out = out ? std::array<double, 4>{std::min((*out)[0], box[0]), std::min((*out)[1], box[1]),
                                              std::max((*out)[2], box[2]), std::max((*out)[3], box[3])}
                      : box;
    }
    return out;
}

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
