// Running the native executables as the Python tests did: no Python and no PKC_* variables reach them.
#pragma once

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace pkc::test {

struct Completed {
    int code;  // -1 when killed at the timeout
    std::string out, err;
    bool timed_out = false;
};

// The program with these arguments under PATH=/usr/bin:/bin only; stdout and stderr captured. With a timeout, the
// program is killed once it has run that many seconds (subprocess.run's timeout).
Completed run(const std::string& program, const std::vector<std::string>& arguments,
              std::optional<double> timeout_seconds = std::nullopt);

// A fresh directory removed with the object.
class TemporaryDirectory {
public:
    TemporaryDirectory();
    ~TemporaryDirectory();
    const std::filesystem::path& path() const { return path_; }

private:
    std::filesystem::path path_;
};

// tests/unit/io/test_checkpoint_store.StoreCase: a fresh report.json.gz path per test.
class StoreCase : public testing::Test {
protected:
    TemporaryDirectory directory;
    std::filesystem::path path = directory.path() / "report.json.gz";
};

}  // namespace pkc::test
