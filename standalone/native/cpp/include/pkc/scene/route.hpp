// Routes and their schedules.
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include <optional>

#include "pkc/program.hpp"
#include "pkc/scene/scene.hpp"
#include "pkc/value.hpp"

namespace pkc {

// One support of a route: collision bounds or an explicit centre region, with derived footprints once a compiler
// has computed them.
struct RouteBlock {
    std::string id;
    std::optional<Region> bounds, center_bounds, standing_bounds;
    Num top;
    std::optional<Region> derived_footprint, derived_standing_footprint;
};

// The face a leg enters its target through, and the input offsets it stays outside it.
struct ContactEntry {
    std::string axis;
    std::int64_t direction = 0, outside_from = 0, outside_through = 0, enter = 0;
};

struct WalkOffExit {
    std::string axis;
    std::int64_t direction = 0;
};

struct ProfileDerivation {
    std::string kind;
    bool supplied_airtimes = false;
    std::string vertical_model;
    bool solid_side_faces = false;
};

// A prepared route: one leg per airtime between consecutive blocks. Constraint rows, contact and ceiling events and
// vertical profiles stay JSON until their own records exist.
struct Route {
    std::int64_t version = 1;
    SceneInitial initial;
    std::vector<RouteBlock> blocks;
    InputPolicy inputs;
    Objective objective;
    std::vector<std::int64_t> airtimes;
    std::vector<std::string> kinds, landing_phases;
    std::vector<Nullable<ContactEntry>> contact_entries;
    std::vector<Nullable<WalkOffExit>> walk_off_exits;
    std::int64_t max_total_run_ticks = 0;
    std::vector<std::array<std::int64_t, 2>> run_bounds;
    std::vector<Value> constraints, passages, hit_events, ceiling_events, ladder_events;
    std::optional<Value> movement_units;
    std::vector<Value> contact_events;
    std::optional<ProfileDerivation> profile_derivation;
    std::optional<bool> shared_movement;
    std::optional<std::vector<Value>> vertical_profiles;
    std::optional<bool> terminal_support_required;
    std::optional<Num> physics_threshold;
    std::optional<std::vector<Num>> warm_yaw;
    std::optional<Value> guide_objective;
    std::optional<Value> source;  // a captured route's provenance, echoed by the allocation search
};

// The prepared route of a request. Routes with passages, wall hits or ladder events throw Unsupported.
Route prepare_route(const Value& request);
// A prepared route's JSON, strictly.
Route route_from_value(const Value& value);
Value to_value(const Route& route);
Value to_value(const RouteBlock& block);

// The plan of `allocation` run ticks per leg; stage "run" stops at the last allocated leg's run-up.
Value schedule(const Route& route, const std::vector<std::int64_t>& allocation, const std::string& stage = "jump");
bool supports(const RouteBlock& block, double x, double z, const std::string& kind = "landing");
Region center_bounds(const RouteBlock& block, const std::string& kind = "landing");
// The solver's starting yaws for the plan; parent may be null.
Value initial_guess(const Route& route, const Value& plan, const Value* parent);

}  // namespace pkc
