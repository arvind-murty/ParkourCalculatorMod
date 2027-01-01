// File-local parts of worker.cpp that the C++ tests reach.
#pragma once

#include <casadi/casadi.hpp>

#include <array>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "pkc/numerics/model.hpp"
#include "pkc/numerics/result.hpp"
#include "pkc/program.hpp"

namespace pkc {

using Rows = std::vector<Branches>;

struct Contact {
    double plane;  // world coordinate
    double direction{};
    double past{}, most = std::numeric_limits<double>::infinity();
};

// A problem's numbers as casadi takes them: doubles, contacts by (state, axis) and a ladder flag per state.
struct CasadiInputs {
    explicit CasadiInputs(const Problem& request);
    const Contact* contact(std::int64_t state, std::int64_t axis) const {
        auto found = contacts.find({state, axis});
        return found == contacts.end() ? nullptr : &found->second;
    }

    const Problem& request;
    std::int64_t n;
    std::vector<double> position, velocity, magnitude, friction, base;
    double threshold;
    std::map<std::pair<std::int64_t, std::int64_t>, Contact> contacts;
    std::vector<bool> ladder;
    bool has_ladders = false;
};

// iteration_candidates false: IPOPT's iteration callbacks record nothing, so only the final point is checked.
class Monitor : public casadi::Callback {
public:
    Monitor(casadi_int nx, casadi::Function decode, casadi::Function constraints, std::vector<double> lower,
            std::vector<double> upper, bool stop, const std::function<bool(const std::vector<double>&)>& on_candidate,
            bool iteration_candidates = true);

    casadi_int get_n_in() override;
    casadi_int get_n_out() override;
    std::string get_name_in(casadi_int i) override;
    std::string get_name_out(casadi_int) override;
    casadi::Sparsity get_sparsity_in(casadi_int i) override;
    bool record(const casadi::DM& x, double f) const;
    std::vector<casadi::DM> eval(const std::vector<casadi::DM>& arguments) const override;

    mutable double best = std::numeric_limits<double>::infinity();
    mutable std::optional<std::vector<double>> best_yaw;

private:
    casadi_int nx_;
    casadi::Function decode_, constraints_;
    std::vector<double> lower_, upper_;
    bool stop_;
    std::function<bool(const std::vector<double>&)> on_candidate_;
    bool iteration_candidates_;
};

struct PhaseOutcome {
    std::vector<double> yaw;
    std::string status;
    double cost;
};

PhaseOutcome fixed_phase(const CasadiInputs& problem, const std::vector<double>& yaw_value, const Rows& pattern,
                         double seconds, bool stop, const std::function<bool(const std::vector<double>&)>& on_candidate,
                         WorkerPhaseKind kind, WorkerSeed seed_name, const Rows& caps, std::int64_t attempt,
                         bool iteration_candidates = true);

void send(const Value& message);
int main_worker();

}  // namespace pkc
