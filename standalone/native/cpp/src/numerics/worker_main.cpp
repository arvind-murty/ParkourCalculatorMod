// The pkc_numerics_worker executable: worker.cpp's protocol loop, reporting any error as a protocol message.
#include <cstdio>
#include <exception>

#include "../value_ops.hpp"
#include "worker_internal.hpp"

int main() {
    try {
        return pkc::main_worker();
    } catch (const std::exception& error) {
        pkc::send(pkc::object({{"type", pkc::text("error")}, {"message", pkc::text(error.what())}}));
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
