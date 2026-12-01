#include "pkc/frame/moves.hpp"

#include <algorithm>
#include <set>
#include <string>

#include "pkc/movement/contact_combinations.hpp"
#include "../schema.hpp"
#include "../value_ops.hpp"

namespace pkc::frame {

std::optional<std::array<double, 4>> face_region(const GenerationContext& context, const Program& program) {
    if (!program.terminal_support.value || program.profile.position.empty()) return std::nullopt;
    const double feet = program.profile.position.back().value;
    std::optional<std::array<double, 4>> out;
    for (const FaceOption& face : context_top_faces(context)) {
        if (num(face.plane).value != feet || face_name(face, context_owners(context)) != *program.terminal_support.value)
            continue;
        for (const Value& region : face.regions) {
            const Array& r = items(region);
            const std::array<double, 4> box{num(r.at(0)).value, num(r.at(1)).value, num(r.at(2)).value, num(r.at(3)).value};
            out = out ? std::array<double, 4>{std::min((*out)[0], box[0]), std::min((*out)[1], box[1]),
                                              std::max((*out)[2], box[2]), std::max((*out)[3], box[3])}
                      : box;
        }
    }
    return out;
}

std::string move_of(const MovementChoice& choice) {
    std::string kind = !choice.profile.jump.empty() && choice.profile.jump.front() ? "jump" : "run";
    for (const CaseEvent& event : choice.profile.case_events) kind = event.movement_case;
    return kind;
}

std::string describe(const MovementChoice& choice) {
    std::set<std::string> sides;
    for (const PositionConstraint& row : choice.profile.position_constraints) {
        const std::string& name = row.name ? *row.name : "";
        if (name.size() > 8 && name.compare(name.size() - 8, 8, ":outside") == 0 && (row.mode == "X" || row.mode == "Z"))
            sides.insert(std::string(1, row.mode == "X" ? 'x' : 'z') + (row.cmp == "GE" ? "+" : "-"));
    }
    std::string move = move_of(choice);
    for (const std::string& side : sides) move += " " + side;
    const auto& onto = choice.terminal_support.value;
    return move + " " + std::to_string(choice.profile.duration) + "t onto " + (onto ? *onto : "air");
}

}  // namespace pkc::frame
