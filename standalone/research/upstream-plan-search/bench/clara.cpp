#include <algorithm>
#include <fstream>
#include <iostream>
#include "pkc/numerics/disk.hpp"
using namespace pkc;
int main(int, char** a) {
    std::ifstream in(a[1]); std::ofstream out(a[2]); int count; in >> count;
    for (int i = 0; i < count; ++i) {
        DiskSpec s; int rows; in >> s.ticks >> rows;
        s.magnitude.resize(s.ticks); s.friction.resize(s.ticks);
        for (int t = 0; t < s.ticks; ++t) in >> s.magnitude[t] >> s.friction[t];
        for (int k = 0; k < rows; ++k) {
            int t, axis, upper; double v; in >> t >> axis >> upper >> v;
            s.rows.push_back({axis ? ConstraintMode::z : ConstraintMode::x, t, std::nullopt, RowOperation::plus,
                              upper ? Comparison::less_equal : Comparison::greater_equal, v});
        }
        std::sort(s.rows.begin(), s.rows.end());
        for (int obj = 0; obj < 2; ++obj) {
            if (obj) { DiskObjective o; o.tick = s.ticks; o.axis = Axis::x; o.sense = ObjectiveSense::maximize; s.objective = o; }
            std::vector<double> ms; DiskDecision d;
            for (int k = 0; k < 7; ++k) {
                DiskProblem p(s, 10., 500); d = p.run();
                ms.push_back(1e3 * (p.assembly_seconds + p.setup_seconds + d.solve_seconds.value_or(0)));
            }
            std::sort(ms.begin(), ms.end());
            out << s.ticks << ' ' << ms[3] << ' ' << d.status << ' ' << d.iterations << (obj ? "\n" : " ");
        }
    }
}
