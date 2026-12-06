#include "support/numerics.hpp"

#include <cmath>
#include <filesystem>

#include "pkc/numerics/model.hpp"
#include "support/values.hpp"
#include "tools/executable.hpp"

namespace pkc::test {

Array repeated(std::int64_t n, const Value& item) { return Array(static_cast<std::size_t>(n), item); }

Object problem(std::int64_t ticks) {
    return {{"version", integer_value(1)},
            {"ticks", integer_value(ticks)},
            {"position", json("[0.0, 0.0]")},
            {"velocity", json("[0.1, 0.2]")},
            {"magnitude", array(repeated(ticks, real(0.0)))},
            {"friction", array(repeated(ticks, real(0.5)))},
            {"base", array(repeated(ticks, real(M_PI / 2)))},
            {"yaw", array(repeated(ticks, real(0.0)))},
            {"threshold", real(0.0)},
            {"contacts", json("[]")},
            {"walls", json("[]")},
            {"objective", object({{"axis", text("X")}, {"sense", text("MAX")}, {"tick", integer_value(ticks)}})},
            {"seconds", real(2.0)}};
}

Problem alarmed(const std::string& kind) {
    static const Value requests = key(fixture("post_alarm/alarmed-requests.json.gz"), "requests");
    return prepare_problem(object(with(fields(key(key(requests, kind), "problem")), "objectiveMode", text("configured"))));
}

Value read(const std::string& name) { return fixture("numerics/" + name); }

Value wall(const std::string& mode, std::int64_t t1, const std::string& cmp, double rhs) {
    return object({{"mode", text(mode)}, {"t1", integer_value(t1)}, {"cmp", text(cmp)}, {"rhs", real(rhs)}});
}

std::string worker() {
    return (std::filesystem::path(executable_path("")).parent_path().parent_path() / "pkc_numerics_worker").string();
}

}  // namespace pkc::test
