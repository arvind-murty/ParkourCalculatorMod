#include "support/movement.hpp"

#include <map>
#include <memory>

#include "pkc/vertical.hpp"
#include "support/values.hpp"

namespace pkc::test {

const Value& rest_state() {
    const double kRestCarry = -kGravity * kYDrag;  // physics/vertical.REST_CARRY, read after static initialization
    static const Value state = object({{"position", real(1.)}, {"velocity", real(kRestCarry)}, {"onGround", boolean(true)},
                                       {"previousHorizontalCollision", boolean(false)}});
    return state;
}

Program scalar_program(const Value& scalar) {
    const Object& s = fields(scalar);
    Object profile = fields(json(R"({"duration": 0, "jump": [], "sneak": [], "ladderTicks": [false], "contacts": [],
        "contactEvents": [], "caseEvents": [], "positionConstraints": [], "generatedUnits": [],
        "composition": "movement_program", "landingPhase": "post"})"));
    put(profile, "position", array({at(s, "position")}));
    put(profile, "velocity", array({at(s, "velocity")}));
    put(profile, "grounded", array({at(s, "onGround")}));
    Object program = fields(json(R"({"ladderEvents": [], "movementUnits": [], "terminal": "open",
        "terminalSupport": null, "interactions": 0, "trace": null})"));
    put(program, "initial", scalar);
    put(program, "profile", object(profile));
    return program_from_value(object(program));
}

GenerationContext context(const Program& program, InteractionGate& gate) {
    GenerationContext c;
    c.program = std::make_shared<const Program>(program);
    c.state = boundary_state(program);
    c.max_inputs = 40;
    c.threshold = Num{0., false};
    c.gate = &gate;
    return c;
}

Value stepping_fixture(const std::string& name) {
    static const std::map<std::string, std::string> files{{"corner_blip", "corner_blip_up"},
                                                          {"corner_blip_up", "corner_blip_up-low"}};
    const auto renamed = files.find(name);
    const Value data = fixture("movement/stepping/" + (renamed == files.end() ? name : renamed->second) + ".json");
    return name == "corner_blip" ? object(with(fields(data), "case", text("corner_blip"))) : data;
}

}  // namespace pkc::test
