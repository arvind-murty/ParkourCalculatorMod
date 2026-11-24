// The running executable's path, to find the pkc_numerics_worker built beside it.
#pragma once

#include <cstdint>
#include <filesystem>
#include <string>
#include <system_error>

#ifdef __APPLE__
#include <mach-o/dyld.h>
#endif

namespace pkc {

inline std::string executable_path(const char* argv0) {
#ifdef __APPLE__
    std::uint32_t size = 0;
    _NSGetExecutablePath(nullptr, &size);
    std::string path(size, '\0');
    if (_NSGetExecutablePath(path.data(), &size) == 0) return std::filesystem::canonical(path.c_str()).string();
#else
    std::error_code error;
    const auto path = std::filesystem::read_symlink("/proc/self/exe", error);
    if (!error) return path.string();
#endif
    return std::filesystem::canonical(argv0).string();
}

inline std::string worker_beside(const char* argv0) {
    return (std::filesystem::path(executable_path(argv0)).parent_path() / "pkc_numerics_worker").string();
}

}  // namespace pkc
