// File-local parts of choices.cpp that the C++ tests reach.
#pragma once

#include <string>
#include <vector>

#include "pkc/program.hpp"

namespace pkc {

// A ladder movement choice over the given units and ladder events, landing after its trace: none for an invalid
// trace.
std::optional<MovementChoice> ladder_choice(const std::string& kind, const ScalarState& initial, const Trace& trace,
                                            std::vector<ContactEvent> contacts, std::vector<MovementUnit> units,
                                            std::vector<LadderEvent> ladder_events);

}  // namespace pkc
