// The interaction gate: its session cache, approach envelopes, queries and screens.
#include "pkc/reachability/service.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <ctime>
#include <limits>

#include "../schema.hpp"
#include "pkc/canonical.hpp"
#include "pkc/coefficients.hpp"
#include "pkc/constraints/contacts.hpp"
#include "pkc/constraints/variants.hpp"
#include "pkc/envelopes.hpp"
#include "pkc/gate.hpp"
#include "pkc/movement/normal.hpp"
#include "pkc/numerics/builders.hpp"
#include "pkc/numerics/disk.hpp"
#include "pkc/scene/geometry.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/vertical.hpp"
namespace pkc {
namespace {

using Rect4 = std::array<double, 4>;  // a horizontal rectangle [x0, z0, x1, z1]

// The horizontal rectangles a face's tangent rectangles [u0, v0, u1, v1] project to: a side's are segments.
std::vector<Rect4> horizontal(const Face& face, const Array& rects) {
    const double plane = num(face.plane).value;
    std::vector<Rect4> out;
    for (const auto& r_value : rects) {
        const Array& r = items(r_value);
        const double u0 = num(r[0]).value, v0 = num(r[1]).value, u1 = num(r[2]).value, v1 = num(r[3]).value;
        if (face.axis == 0) out.push_back({plane, v0, plane, v1});  // tangents Y, Z
        else if (face.axis == 1) out.push_back({u0, v0, u1, v1});    // tangents X, Z
        else out.push_back({u0, plane, u1, plane});                  // tangents X, Y
    }
    return out;
}

// The least horizontal distance between two sets of rectangles (infinite when either is empty).
double gap(const std::vector<Rect4>& a, const std::vector<Rect4>& b) {
    double least = std::numeric_limits<double>::infinity();
    for (const auto& p : a)
        for (const auto& q : b)
            least = std::min(least, std::hypot(std::max({0., q[0] - p[2], p[0] - q[2]}),
                                               std::max({0., q[1] - p[3], p[1] - q[3]})));
    return least;
}

Value scene_without_search(const Value& scene) {
    Object kept;
    for (const auto& [k, v] : fields(scene))
        if (k != "movementSearch") kept.emplace_back(k, v);
    return object(std::move(kept));
}

// walk_off_tick(program): the last run-off walk-off tick without a carried face selection, else nullopt.
std::optional<std::int64_t> walk_off_tick(const Program& program) {
    const Profile& p = program.profile;
    std::optional<std::int64_t> cut;
    for (std::int64_t c = p.duration - 1; c >= 0; --c)
        if (p.grounded[c] && !p.jump[c] && !p.ladder_ticks[c] && p.position[c + 1].value < p.position[c].value) {
            cut = c;
            break;
        }
    if (cut && program.walk_offs)
        for (const auto& w : *program.walk_offs)
            if (w.offset == *cut) return std::nullopt;
    return cut;
}

// landing_regions(program, cut): the regions (player space) a run-off from `cut` first lands on: a landing or step
// contact's, or a case's lower face's; null when it lands on none.
Value landing_regions(const SceneGeometry& geometry, const Program& program, std::int64_t cut) {
    std::optional<std::pair<std::int64_t, Value>> first;  // the earliest tick, the first of equal ticks
    for (const auto& e : program.profile.contact_events)
        if (e.offset >= cut && (e.role == "landing" || e.role == "step") && e.regions && (!first || e.offset < first->first))
            first = {e.offset, at(fields(to_value(e)), "regions")};
    for (const auto& e : program.profile.case_events)
        if (e.input >= cut && e.lower_face && (!first || e.input < first->first))
            first = {e.input, array(geometry.face(*e.lower_face).regions)};
    return first ? first->second : Value{nullptr};
}

// The coefficients of a preparation {route, plan, ...}: the gate's coefficient compiler seam, or
// compile_coefficients of its coefficient request.
Value compiled(const std::function<Value(const Value&, const Value&)>& compiler, const Value& prepared,
               const Value& request) {
    if (!compiler) return compile_coefficients(request);
    const Object& p = fields(prepared);
    return compiler(at(p, "route"), at(p, "plan"));
}

}  // namespace

const std::set<std::string>& FaceTable::of(const std::string& kind) const {
    if (kind == "reach") return reach;
    if (kind == "landing") return landing;
    if (kind == "stepping") return stepping;
    if (kind == "ceiling") return ceiling;
    fail("Unknown face table kind: " + kind);
}

InteractionGate::InteractionGate(Value scene)
    : scene_(std::move(scene)),
      scene_json_(canonical_json(scene_without_search(scene_))),
      geometry_(scene_geometry(scene_)) {}

void InteractionGate::count(const std::string& metric, std::int64_t by) {
    for (auto& [k, v] : metrics_)
        if (k == metric) {
            v = integer_value(as_int(v) + by);
            return;
        }
    metrics_.emplace_back(metric, integer_value(by));
}

template <class T>
std::shared_ptr<const T> InteractionGate::cached(const std::string& key, const std::string& kind,
                                                 const std::function<std::shared_ptr<const T>()>& build) {
    auto found = index_.find(key);
    count(kind + (found != index_.end() ? "Hits" : "Misses"));
    std::shared_ptr<const T> value;
    if (found != index_.end()) {
        cache_.splice(cache_.end(), cache_, found->second);
        value = std::any_cast<std::shared_ptr<const T>>(found->second->second);
    } else {
        value = build();  // a timeout never commits a result
        cache_.emplace_back(key, value);
        index_[key] = std::prev(cache_.end());
    }
    while (cache_.size() > 512) {
        index_.erase(cache_.front().first);
        cache_.pop_front();
    }
    return value;
}

const Value* InteractionGate::answer(const std::string& kind, const std::string& fingerprint) const {
    auto found = index_.find(kind + ":" + fingerprint);
    if (found == index_.end()) return nullptr;
    return std::any_cast<const std::shared_ptr<const Value>&>(found->second->second).get();
}

void InteractionGate::remember_answer(const std::string& kind, const std::string& fingerprint, const Value& result) {
    const std::string key = kind + ":" + fingerprint;
    cache_.emplace_back(key, std::make_shared<const Value>(result));
    index_[key] = std::prev(cache_.end());
}

const FaceTable& InteractionGate::reachable_faces(const std::optional<std::string>& name) {
    if (auto found = face_tables_.find(name); found != face_tables_.end()) return found->second;
    const std::clock_t started = std::clock();
    FaceTable table;
    if (name) {
        const Face& launch = geometry_.face(*name);
        if (launch.axis != 1 || launch.sign < 0) fail("A launch face must be a top face: " + *name);
        const double feet = num(launch.plane).value, peak = feet + jump_rise();
        double lowest = std::numeric_limits<double>::infinity();
        for (const Face& f : geometry_.faces(1, 1)) lowest = std::min(lowest, num(f.plane).value);
        auto trace = jump_traces_.find(feet);
        if (trace == jump_traces_.end()) {
            const ScalarState state{true, num(launch.plane), false, Num{-kGravity * kYDrag, false}};
            trace = jump_traces_.emplace(feet, replay(state, 200, true, {}, {}, Num{0., false})).first;
        }
        const auto descent = first_descent(trace->second, lowest);
        const std::int64_t flight = descent ? *descent + 1 : 200;
        // The faces of any direction whose covers lie within `radius` of the rectangles `from`, horizontally.
        auto near = [&](const std::vector<Rect4>& from, double radius) {
            std::vector<const Face*> found;
            if (from.empty()) return found;
            for (int axis = 0; axis < 3; ++axis)
                for (std::int64_t sign : {-1, 1})
                    for (const Face& f : geometry_.faces(axis, sign))
                        if (gap(from, horizontal(f, f.cover)) <= radius) found.push_back(&f);
            return found;
        };
        // A face's lowest player-space point: a top or underside's plane, a side face's lowest cover height.
        auto bottom = [](const Face& f) {
            if (f.axis == 1) return num(f.plane).value;
            double low = std::numeric_limits<double>::infinity();
            for (const auto& r : f.cover) low = std::min(low, num(items(r)[f.axis == 0 ? 0 : 1]).value);
            return low;
        };
        table.reach.insert(launch.name);
        for (const Face* f : near(horizontal(launch, launch.regions), .4 + .7 + .4 * (flight - 1))) {
            if (bottom(*f) > peak) continue;
            table.reach.insert(f->name);
            const double plane = num(f->plane).value;
            if (f->axis == 1 && f->sign > 0 && plane <= peak) table.landing.insert(f->name);
            if (f->axis == 1 && f->sign < 0 && feet <= plane) table.ceiling.insert(f->name);
        }
        table.stepping = table.landing;
        for (const auto& n : table.landing)
            for (const Face* f : near(horizontal(geometry_.face(n), geometry_.face(n).cover), .4))
                if (f->axis == 1 && f->sign > 0 && num(f->plane).value <= peak + kStepHeight)
                    table.stepping.insert(f->name);
    }
    count("blockTableBuilds");  // reports and profiling read these metric names
    double seconds = static_cast<double>(std::clock() - started) / CLOCKS_PER_SEC;
    bool found = false;
    for (auto& [k, v] : metrics_)
        if (k == "blockTableSeconds") {
            v = real(num(v).value + seconds);
            found = true;
        }
    if (!found) metrics_.emplace_back("blockTableSeconds", real(0. + seconds));
    return face_tables_.emplace(name, std::move(table)).first->second;
}

// Keyed by physics, so the cached route's warmYaw is the seed of the program that built it; a caller that solves
// from the route sets the asking program's own, as InteractionGate.prepare does.
std::shared_ptr<const GatePrepared> InteractionGate::prepared(const std::shared_ptr<const Program>& program,
                                                              bool require_complete) {
    const std::string physics = program_physics_key(*program);
    // The digest of {complete, program, scene}, with the scene's canonical JSON computed once.
    const std::string key = sha256_hex(std::string("{\"complete\": ") + (require_complete ? "true" : "false") +
                                       ", \"program\": \"" + physics + "\", \"scene\": " + scene_json_ + "}");
    return cached<GatePrepared>("prepared:" + key, "preparation", [&]() -> std::shared_ptr<const GatePrepared> {
        auto result = gate_prepare(scene_, geometry_, *program, require_complete);
        if (!result) return nullptr;
        return std::make_shared<const GatePrepared>(GatePrepared{program, std::move(*result), key});
    });
}

std::shared_ptr<const GateAnalysis> InteractionGate::analysis(const std::shared_ptr<const Program>& program) {
    return analyzed(program).second;
}

std::pair<std::shared_ptr<const GatePrepared>, std::shared_ptr<const GateAnalysis>> InteractionGate::analyzed(
    const std::shared_ptr<const Program>& program) {
    auto prepared = this->prepared(program);
    if (!prepared) return {nullptr, nullptr};
    const Value parent = program->parent_ticks ? integer_value(*program->parent_ticks) : Value{nullptr};
    // analysis_key: interaction_context_key over the preparation it models.
    const std::string key = digest(object({{"policy", integer_value(kProofPolicy)},
                                           {"context", object({{"prepared", text(prepared->key)},
                                                               {"scope", Value{nullptr}},
                                                               {"initialIntervals", Value{nullptr}},
                                                               {"parentTicks", parent}})}}));
    return {prepared, cached<GateAnalysis>("analysis:" + key, "analysis", [&]() -> std::shared_ptr<const GateAnalysis> {
        const Value request = coefficient_request(prepared->result);
        auto coefficient = cached<Value>("coefficients:" + digest(request), "coefficient",
                                         [&]() -> std::shared_ptr<const Value> {
            return std::make_shared<const Value>(compiled(coefficient_compiler, prepared->result, request));
        });
        return std::make_shared<const GateAnalysis>(analyze_prepared(
            prepared->result, *coefficient,
            program->parent_ticks ? std::optional<std::int64_t>(*program->parent_ticks) : std::nullopt, key));
    })};
}

Value InteractionGate::analyze_model(const Value& route, const Value& plan, const Value& vertical,
                                     const Value& scope) {
    const Value prepared = object({{"route", route}, {"plan", plan}, {"vertical", vertical}});
    const Value request = coefficient_request(prepared);
    auto coefficient = cached<Value>("coefficients:" + digest(request), "coefficient",
                                     [&]() -> std::shared_ptr<const Value> {
        return std::make_shared<const Value>(compiled(coefficient_compiler, prepared, request));
    });
    const Value model = analysis_model(prepared, *coefficient);
    const Value& y = at(fields(vertical), "y");
    const std::string key = interaction_context_key(
        object({{"model", model}, {"y", y}, {"scope", scope}, {"parentTicks", kNull}}));
    return *cached<Value>("analysis:" + key, "analysis", [&]() -> std::shared_ptr<const Value> {
        Object envelopes = fields(reachable_envelopes(model, y, std::nullopt));
        envelopes.emplace_back("model", model);  // the analysis result carries its model in the envelopes
        envelopes.emplace_back("modelKey", text(digest(*coefficient)));
        return std::make_shared<const Value>(object({{"key", text(key)}, {"model", model},
                                                     {"envelopes", object(std::move(envelopes))},
                                                     {"coefficient", *coefficient}, {"y", y}}));
    });
}

Value InteractionGate::required(const std::shared_ptr<const Program>& program) {
    auto analysis = this->analysis(program);
    if (!analysis) return object({{"reason", text("vertical_schedule")}});
    return required_proof(*analysis, *program, geometry_);
}

const Value& InteractionGate::remember(const std::string& key, const std::function<Value()>& build) {
    auto found = approach_index_.find(key);
    if (found == approach_index_.end()) {
        Value value = build();
        approaches_.emplace_back(key, std::move(value));
        found = approach_index_.emplace(key, std::prev(approaches_.end())).first;
        while (approaches_.size() > 512) {
            approach_index_.erase(approaches_.front().first);
            approaches_.pop_front();
        }
    }
    return found->second->second;
}

Value InteractionGate::approach(const GenerationContext& context, std::int64_t tick, bool jumping) {
    if (!context.prefix_key)
        context.prefix_key = program_physics_key(*context.program) + "/" + float_text(context.threshold.value);
    const std::string prefix = *context.prefix_key + (jumping ? "/jump/" : "/run/");
    auto approach_at = [&](std::int64_t inputs) {
        return remember(prefix + std::to_string(inputs), [&]() -> Value {
            count("approachBuilds");
            auto choice = approach_choice ? approach_choice(context, inputs, jumping)
                                          : event_choice(context, "normal", context.state, inputs, jumping, {});
            if (!choice) return Value{nullptr};
            auto child = append_choice(*context.program, *choice);
            if (!child) return Value{nullptr};
            auto analysis = this->analysis(std::make_shared<const Program>(std::move(*child)));
            return analysis ? analysis->envelopes : Value{nullptr};
        });
    };
    const std::int64_t horizon = as_int(remember(prefix + "horizon/" + std::to_string(context.max_inputs), [&] {
        double lowest = std::numeric_limits<double>::infinity();
        for (const Face& f : geometry_.faces(1, 1)) lowest = std::min(lowest, num(f.plane).value);
        std::optional<std::int64_t> landing;
        for (const auto& a : approaches(context))
            if (a.jumping == jumping) {
                landing = first_descent(a.trace, lowest);
                break;
            }
        return integer_value(landing ? std::min(*landing + 2, context.max_inputs) : context.max_inputs);
    }));
    Value envelope = tick < horizon ? approach_at(horizon) : Value{nullptr};
    if (is_null(envelope)) {
        count("approachFallbacks");
        envelope = approach_at(tick + 1);
    }
    return envelope;
}

Array InteractionGate::query_many(const GenerationContext& context, const std::vector<Array>& bounds,
                                  std::int64_t tick, const Object& label, bool jumping,
                                  const std::vector<std::string>& phases) {
    if (answer_query)
        if (std::optional<Value> proof = answer_query(label, jumping)) return Array(bounds.size(), *proof);
    struct Prepared {
        Value envelope;
        Array box;
        std::int64_t at;
    };
    std::vector<Prepared> prepared;
    Array requests;
    const double inf = std::numeric_limits<double>::infinity();
    for (const auto& given : bounds) {
        Value envelope = approach(context, tick, jumping);
        Array box = given;
        box[1] = real(-inf);
        box[4] = real(inf);
        const std::int64_t at = context.program->profile.duration + tick;
        Array alternatives;
        for (const auto& phase : phases)
            alternatives.push_back(object({{"regions", array({object({{"tick", integer_value(at)},
                                                                        {"phase", text(phase)},
                                                                        {"bounds", array(box)}})})}}));
        requests.push_back(object({{"alternatives", array(std::move(alternatives))}}));
        prepared.push_back({std::move(envelope), std::move(box), at});
    }
    auto same = [](const Value& a, const Value& b) {
        if (is_null(a) || is_null(b)) return is_null(a) && is_null(b);
        return &fields(a) == &fields(b);
    };
    Array proofs;
    std::size_t index = 0;
    while (index < prepared.size()) {
        const Value& envelope = prepared[index].envelope;
        std::size_t end = index + 1;
        while (end < prepared.size() && same(prepared[end].envelope, envelope)) ++end;
        Array checked;
        if (is_null(envelope)) {
            for (std::size_t i = index; i < end; ++i)
                checked.push_back(object({{"ruledOut", boolean(false)}, {"reason", text("unknown_approach")}}));
        } else {
            checked = items(interaction_reachability_many(
                envelope, array(Array(requests.begin() + index, requests.begin() + end))));
        }
        for (std::size_t i = index; i < end; ++i) {
            const Value& proof = checked[i - index];
            if (!is_null(prepared[i].envelope)) {
                ++this->checked;
                if (is_truthy(at(fields(proof), "ruledOut"))) {
                    const Array& box = prepared[i].box;
                    Object exclusion = label;
                    exclusion.emplace_back("frame", context.frame_id);
                    exclusion.emplace_back("horizontal", array({box[0], box[2], box[3], box[5]}));
                    exclusion.emplace_back("input", integer_value(prepared[i].at));
                    exclusion.emplace_back("proof", proof);
                    exclusions.push_back(object(std::move(exclusion)));
                }
            }
            proofs.push_back(proof);
        }
        index = end;
    }
    return proofs;
}

bool InteractionGate::walk_off(const GenerationContext& context, const Value& landing_regions, const Object& label) {
    if (answer_query)
        if (std::optional<Value> proof = answer_query(label, false)) return !is_truthy(at(fields(*proof), "ruledOut"));
    const Value envelope = approach(context, 0, false);
    if (is_null(envelope)) return true;
    const std::int64_t cut = context.program->profile.duration;
    auto faces = walk_off_faces(scene_, geometry_, *context.program, cut, envelope, landing_regions);
    ++checked;
    if (!faces || !items(at(fields(*faces), "options")).empty()) return true;
    Object exclusion = label;
    exclusion.emplace_back("frame", context.frame_id);
    exclusion.emplace_back("horizontal", at(fields(*faces), "region"));
    exclusion.emplace_back("input", integer_value(cut));
    exclusion.emplace_back("proof", object({{"ruledOut", boolean(true)}, {"reason", text("launch_support_not_left")},
                                            {"tick", integer_value(cut)}, {"face", at(fields(*faces), "face")}}));
    exclusions.push_back(object(std::move(exclusion)));
    return false;
}

Value InteractionGate::sequence(const GenerationContext& context, const MovementChoice& choice) {
    context.budget();
    auto program = append_choice(*context.program, choice);
    count("sequenceChecks");
    const Value proof = program ? required(std::make_shared<const Program>(std::move(*program)))
                                : object({{"reason", text("composition_rejected")}});
    if (is_truthy(proof)) {
        count("sequenceExclusions");
        const Value profile = to_value(choice.profile);
        exclusions.push_back(object({{"reason", text("joint_prerequisites_unreachable")},
                                     {"proof", proof},
                                     {"frame", context.frame_id},
                                     {"input", integer_value(context.program->profile.duration)},
                                     {"cases", at(fields(profile), "caseEvents")}}));
    }
    return proof;
}

Value InteractionGate::relaxation(const std::shared_ptr<const Program>& program, const GateAnalysis& analysis,
                                  const Value& objective, const Array& rows) {
    auto prepared = this->prepared(program);
    Object route = fields(at(fields(prepared->result), "route"));
    put(route, "objective", object({{"axis", text("X")}, {"sense", text("MAX")}}));
    put(route, "guideObjective", objective);
    Array constraints = items(at(route, "constraints"));
    constraints.insert(constraints.end(), rows.begin(), rows.end());
    put(route, "constraints", array(std::move(constraints)));
    // derive_footprints with the table compiler: its footprints are route_footprints'.
    Array blocks = items(at(route, "blocks"));
    const Value footprints = route_footprints(array(blocks), false);
    for (std::size_t i = 0; i < blocks.size(); ++i)
        blocks[i] = object(with(fields(blocks[i]), "_derivedFootprint", items(footprints).at(i)));
    put(route, "blocks", array(std::move(blocks)));
    const Value route_value = object(std::move(route));
    Object plan = fields(schedule(route_value));
    put(plan, "vertical", at(fields(at(fields(prepared->result), "plan")), "vertical"));
    const Value problem = numerical_problem(route_value, object(std::move(plan)), analysis.coefficient, nullptr);
    return disk_screen(problem, array({}), nullptr, DiskLimits{});
}

std::pair<Value, Value> InteractionGate::check_program(const std::shared_ptr<const Program>& program,
                                                       const Value& given_objective) {
    auto analysis = this->analysis(program);
    if (!analysis) return {object({{"reason", text("vertical_schedule")}}), Value{nullptr}};
    const Value objective = is_null(given_objective) ? at(fields(scene_), "objective") : given_objective;
    const auto cut = walk_off_tick(*program);
    const std::string key = "screen:" + analysis->key + ":" + digest(objective) + ":" +
                            (cut ? std::to_string(*cut) : std::string("None"));
    const bool wall_hits = is_truthy(get_or_null(fields(scene_), "maxWallHits"));
    auto relax = [&](const Array& rows) {
        count("relaxationChecks");
        return relaxation(program, *analysis, objective, rows);
    };
    auto infeasible = [](const Value& checked) {
        return !is_null(checked) && as_text(at(fields(checked), "outcome")) == "infeasible";
    };
    using Verdict = std::pair<Value, Value>;
    auto verdict = cached<Verdict>(key, "screen", [&]() -> std::shared_ptr<const Verdict> {
        auto made = [](Value proof, Value selection) {
            return std::make_shared<const Verdict>(std::move(proof), std::move(selection));
        };
        Value proof = required(program);
        if (is_truthy(proof)) return made(proof, Value{nullptr});
        std::optional<Value> faces;
        if (cut)
            faces = walk_off_faces(scene_, geometry_, *program, *cut, analysis->envelopes,
                                   landing_regions(geometry_, *program, *cut));        if (!faces) {
            if (wall_hits) return made(Value{nullptr}, Value{nullptr});
            const Value checked = relax({});
            return made(infeasible(checked) ? at(fields(checked), "proof") : Value{nullptr}, Value{nullptr});
        }
        const Object& f = fields(*faces);
        if (items(at(f, "options")).empty())
            return made(object({{"reason", text("launch_support_not_left")}, {"input", integer_value(*cut)},
                                {"face", at(f, "face")}}),
                        Value{nullptr});
        Array kept;
        proof = Value{nullptr};
        for (const auto& row : items(at(f, "options"))) {
            const Value checked = wall_hits ? Value{nullptr} : relax({row});
            if (infeasible(checked)) {
                proof = at(fields(checked), "proof");
                continue;
            }
            kept.push_back(row);
            // Without the relaxed screen (wall hits, or outside its class) every open reachable face goes to the
            // node solve; restricting where the screen runs widens what reaches this fallback.
            if (!is_null(checked) && !is_truthy(at(f, "diagonal"))) break;
        }
        if (kept.empty()) return made(proof, Value{nullptr});
        return made(Value{nullptr}, object({{"offset", integer_value(*cut)}, {"face", at(f, "face")},
                                            {"options", array(std::move(kept))}}));
    });
    return *verdict;
}

std::vector<Face> candidate_faces(const GenerationContext& context, const std::string& kind) {
    if (!context.launch_face) return context_top_faces(context);
    InteractionGate* gate = context.gate;
    if (!gate) return context_top_faces(context);
    const std::set<std::string>& kept = gate->reachable_faces(*context.launch_face).of(kind);
    std::vector<Face> out;
    for (const auto& f : gate->top_faces())
        if (kept.count(f.name)) out.push_back(f);
    return out;
}

bool candidate_option(const GenerationContext& context, const Face& option, const std::string& kind) {
    if (!context.launch_face) return true;
    InteractionGate* gate = context.gate;
    if (!gate) return true;
    return gate->reachable_faces(*context.launch_face).of(kind).count(option.name) > 0;
}

std::vector<bool> bounds_allowed_many(const GenerationContext& context, const std::vector<Array>& bounds,
                                      std::int64_t tick, const Object& label, bool jumping,
                                      const std::vector<std::string>& phases) {
    if (bounds.empty()) return {};
    InteractionGate* gate = context.gate;
    if (!gate) return std::vector<bool>(bounds.size(), true);
    std::vector<bool> out;
    for (const auto& proof : gate->query_many(context, bounds, tick, label, jumping, phases))
        out.push_back(!is_truthy(at(fields(proof), "ruledOut")));
    return out;
}

bool interaction_allowed(const GenerationContext& context, const Face& face, std::int64_t tick, const Object& label,
                         bool jumping) {
    std::vector<Array> bounds;
    for (std::size_t k = 0; k < face.cover.size(); ++k) {
        Array b;
        for (const Num& n : contact_region(face, k)) b.push_back(value(n));
        bounds.push_back(std::move(b));
    }
    const std::vector<bool> allowed = bounds_allowed_many(context, bounds, tick, label, jumping, {"Y", "X", "Z"});
    return std::find(allowed.begin(), allowed.end(), true) != allowed.end();
}

bool behind_decision(const GenerationContext& context, const Array& region, std::int64_t tick, bool jumping,
                     const Object& label) {
    if (!context.forward) return false;
    const Forward& forward = *context.forward;
    InteractionGate* gate = context.gate;
    const std::int64_t at_tick = context.program->profile.duration + tick;
    const Value envelope = gate ? gate->approach(context, tick, jumping) : Value{nullptr};
    const Object* reach = nullptr;
    if (!is_null(envelope)) {
        const Array& states = items(at(fields(envelope), "states"));
        if (at_tick < static_cast<std::int64_t>(states.size())) reach = &fields(states[at_tick]);
    }
    double x0 = num(region[0]).value, z0 = num(region[1]).value, x1 = num(region[2]).value, z1 = num(region[3]).value;
    if (reach) {
        const Array &rx = items(at(*reach, "X")), &rz = items(at(*reach, "Z"));
        x0 = std::max(x0, num(rx[0]).value);
        x1 = std::min(x1, num(rx[1]).value);
        z0 = std::max(z0, num(rz[0]).value);
        z1 = std::min(z1, num(rz[1]).value);
        if (x0 > x1 || z0 > z1) return false;
    }
    // max((need, side)) over the disallowed moves: the larger need, then the larger side name.
    std::optional<std::pair<double, std::string>> worst;
    for (const std::string axis : {"X", "Z"})
        for (std::int64_t sign : {-1, 1}) {
            if (forward.allowed.count({axis, sign})) continue;
            const double point = forward.point[axis == "X" ? 0 : 1];
            const double need = sign < 0 ? point - (axis == "X" ? x1 : z1) : (axis == "X" ? x0 : z0) - point;
            std::pair<double, std::string> candidate{need, axis + (sign > 0 ? "+" : "-")};
            if (!worst || candidate > *worst) worst = std::move(candidate);
        }
    if (worst->first <= forward.margin.value) return false;
    if (!gate) return true;
    Object exclusion = label;
    exclusion.emplace_back("frame", context.frame_id);
    exclusion.emplace_back("horizontal", array(region));
    exclusion.emplace_back("input", integer_value(at_tick));
    exclusion.emplace_back("proof", object({{"reason", text("behind_decision_point")}, {"side", text(worst->second)},
                                            {"need", real(worst->first)}, {"margin", value(forward.margin)}}));
    gate->exclusions.push_back(object(std::move(exclusion)));
    return true;
}

bool entry_backward(const GenerationContext& context, const std::string& axis, std::int64_t sign, const Array& region,
                    const Object& label) {
    if (!context.forward || context.forward->allowed.count({axis, -sign})) return false;
    InteractionGate* gate = context.gate;
    if (!gate) return true;
    Object exclusion = label;
    exclusion.emplace_back("frame", context.frame_id);
    exclusion.emplace_back("horizontal", array(region));
    exclusion.emplace_back("input", integer_value(context.program->profile.duration));
    exclusion.emplace_back("proof", object({{"reason", text("entry_against_guide")},
                                            {"side", text(axis + (sign > 0 ? "+" : "-"))}}));
    gate->exclusions.push_back(object(std::move(exclusion)));
    return true;
}

bool walk_off_allowed(const GenerationContext& context, const Value& landing_regions, const Object& label) {
    InteractionGate* gate = context.gate;
    return !gate || gate->walk_off(context, landing_regions, label);
}

}  // namespace pkc
