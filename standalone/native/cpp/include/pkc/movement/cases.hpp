// Stepping and ceiling case geometry and the generator helpers of movement/contact_combinations.hpp.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "pkc/movement/contact_combinations.hpp"
#include "pkc/movement/generation.hpp"
#include "pkc/value.hpp"

namespace pkc {

ConstraintRow outside_row(const Box& box, const std::string& axis, std::int64_t sign, std::int64_t state,
                          const std::string& name = "case:outside");
bool exposed_side(const GenerationContext& context, const Support& block, const std::string& axis, std::int64_t sign,
                  double y);
bool convex_corner(const GenerationContext& context, const Support& block, std::int64_t x_direction,
                   std::int64_t z_escape, double y);
std::vector<ConstraintRow> corner_rows(const Box& box, std::int64_t first, std::int64_t second,
                                       std::int64_t x_direction, std::int64_t z_escape, const std::vector<Box>& boxes);

// top_choices: zero or one (rows, regionChoices).
std::vector<std::pair<std::vector<ConstraintRow>, std::vector<RegionChoice>>> top_choices(
    const GenerationContext& context, const FaceOption& face, const std::string& owner, std::int64_t state,
    const std::string& name, bool jumping);
// ceiling_clearances(context, feet, top, jumping=...): row sets keeping a step's, slab boost's or corner jump cancel's
// take-off from `feet` out from under every low ceiling below `top` (one outside row per exposed side per ceiling).
std::vector<std::vector<ConstraintRow>> ceiling_clearances(const GenerationContext& context, double feet, double top,
                                                           bool jumping);
// corner_ledges(scene, box, x_direction, z_escape, feet, boxes): the planes, ascending, of the top faces at or below
// `feet` under a corner jump cancel's jump tick.
std::vector<double> corner_ledges(const GenerationContext& context, const Box& box, std::int64_t x_direction,
                                  std::int64_t z_escape, double feet, const std::vector<Box>& boxes);

// The first leg's contact with `option` at `offset`, named by `block_id` when given.
ContactEvent contact_event(const FaceOption& option, const std::string& axis, std::int64_t direction,
                           std::int64_t offset, const std::string& role,
                           std::optional<std::string> block_id = std::nullopt);
std::vector<RegionChoice> region_choices(const GenerationContext& context, const ContactEvent& event,
                                         const std::string& owner);
std::optional<FaceOption> reachable_option(const GenerationContext& context, const FaceOption& option,
                                           std::int64_t tick, bool jumping, const GateLabel& label);

}  // namespace pkc
