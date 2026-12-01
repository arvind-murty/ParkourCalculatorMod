// The field lists of the numerical problem's records, shared by their JSON conversions.
#pragma once

#include "../codec.hpp"
#include "../scene/records.hpp"
#include "pkc/numerics/disk.hpp"
#include "pkc/numerics/model.hpp"

namespace pkc::codec {

PKC_RECORD(HorizontalContact);
PKC_RECORD(NumericalObjective);
PKC_RECORD(CompiledMovement);
PKC_RECORD(Model);
PKC_RECORD(Problem);
PKC_RECORD(DiskObjective);
PKC_RECORD(DiskSpec);
PKC_RECORD(DiskDecision);
PKC_RECORD(DiskRecord);

template <class R, class V>
void describe(R& c, V& v, HorizontalContact*) {
    v.req("state", c.state);
    v.req("axis", c.axis);
    v.req("plane", c.plane);
    v.req("direction", c.direction);
}

template <class R, class V>
void describe(R& o, V& v, NumericalObjective*) {
    v.req("axis", o.axis);
    v.req("sense", o.sense);
    v.opt("customYaw", o.custom_yaw);
    v.req("tick", o.tick);
    v.req("type", o.type);
    v.req("smoothLambda", o.smooth_lambda);
}

template <class R, class V>
void describe(R& m, V& v, CompiledMovement*) {
    v.req("profile", m.profile);
    v.req("compiler", m.compiler);
    v.req("horizontalCollision", m.horizontal_collision);
    v.req("ground", m.ground);
    v.req("sprinting", m.sprinting);
    v.req("airSprinting", m.air_sprinting);
    v.req("moveForward", m.move_forward);
    v.req("moveStrafe", m.move_strafe);
}

// The order analysis_model builds: the coefficients' keys, then the plan's.
template <class R, class V>
void describe(R& m, V& v, Model*) {
    v.req("magnitude", m.magnitude);
    v.req("friction", m.friction);
    v.req("base", m.base);
    v.opt("movement", m.movement);
    v.opt("vertical", m.vertical);
    v.opt("model", m.label);
    v.req("ticks", m.ticks);
    v.req("walls", m.walls);
    v.req("contacts", m.contacts);
    v.req("position", m.position);
    v.req("velocity", m.velocity);
    v.req("threshold", m.threshold);
    v.opt("ladderTicks", m.ladder_ticks);
    v.opt("inertiaPattern", m.inertia_pattern);
    v.opt("ladderPattern", m.ladder_pattern);
    v.opt("initialIntervals", m.initial_intervals);
}

// The order numerical_problem builds and prepare_problem's defaults extend.
template <class R, class V>
void describe(R& p, V& v, Problem*) {
    v.req("magnitude", p.magnitude);
    v.req("friction", p.friction);
    v.req("base", p.base);
    v.opt("movement", p.movement);
    v.opt("vertical", p.vertical);
    v.opt("model", p.label);
    v.req("version", p.version);
    v.req("ticks", p.ticks);
    v.req("position", p.position);
    v.req("velocity", p.velocity);
    v.req("yaw", p.yaw);
    v.req("threshold", p.threshold);
    v.req("walls", p.walls);
    v.req("contacts", p.contacts);
    v.req("objective", p.objective);
    v.opt("ladderTicks", p.ladder_ticks);
    v.opt("warmYaw", p.warm_yaw);
    v.req("startYaw", p.start_yaw);
    v.req("seconds", p.seconds);
    v.req("stopOnFeasible", p.stop_on_feasible);
    v.req("objectiveMode", p.objective_mode);
    v.req("maxIterations", p.max_iterations);
    v.opt("fallbackYaw", p.fallback_yaw);
    v.opt("inertiaPattern", p.inertia_pattern);
    v.opt("ladderPattern", p.ladder_pattern);
    v.opt("initialIntervals", p.initial_intervals);
    v.opt("source", p.source);
}

template <class R, class V>
void describe(R& o, V& v, DiskObjective*) {
    v.req("tick", o.tick);
    v.req("axis", o.axis);
    v.req("sense", o.sense);
    v.req("customYaw", o.custom_yaw);
    v.req("type", o.type);
}

template <class R, class V>
void describe(R& s, V& v, DiskSpec*) {
    v.req("ticks", s.ticks);
    v.req("position", s.position);
    v.req("velocity", s.velocity);
    v.req("magnitude", s.magnitude);
    v.req("friction", s.friction);
    v.req("version", s.version);
    v.req("rows", s.rows);
    v.req("contacts", s.contacts);
    v.req("initialIntervals", s.initial_intervals);
    v.opt("objective", s.objective);
}

template <class R, class V>
void describe(R& d, V& v, DiskDecision*) {
    v.req("status", d.status);
    v.req("outcome", d.outcome);
    v.req("controls", d.controls);
    v.req("objective", d.objective);
    v.req("iterations", d.iterations);
    v.opt("solveSeconds", d.solve_seconds);
    v.opt("assemblySeconds", d.assembly_seconds);
    v.opt("setupSeconds", d.setup_seconds);
    v.opt("message", d.message);
    v.opt("retried", d.retried);
    v.opt("cached", d.cached);
}

template <class R, class V>
void describe(R& d, V& v, DiskRecord*) {
    v.req("status", d.status);
    v.req("outcome", d.outcome);
    v.req("iterations", d.iterations);
    v.req("cached", d.cached);
    v.opt("peakRelativeDeficit", d.peak_relative_deficit);
    v.opt("peakTick", d.peak_tick);
    v.opt("alarmTicks", d.alarm_ticks);
    v.opt("objective", d.objective);
}

}  // namespace pkc::codec
