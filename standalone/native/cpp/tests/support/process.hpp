// Running the native executables as the Python tests did: no Python and no PKC_* variables reach them.
#pragma once

#include <filesystem>
#include <string>
#include <vector>

namespace pkc::test {

struct Completed {
    int code;
    std::string out, err;
};

// The program with these arguments under PATH=/usr/bin:/bin only; stdout and stderr captured.
Completed run(const std::string& program, const std::vector<std::string>& arguments);

// A fresh directory removed with the object.
class TemporaryDirectory {
public:
    TemporaryDirectory();
    ~TemporaryDirectory();
    const std::filesystem::path& path() const { return path_; }

private:
    std::filesystem::path path_;
};

}  // namespace pkc::test
