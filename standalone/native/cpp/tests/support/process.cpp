#include "support/process.hpp"

#include <sys/wait.h>
#include <unistd.h>

#include <cstdlib>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace pkc::test {
namespace {

std::string quoted(const std::string& word) {
    std::string out = "'";
    for (char c : word) out += c == '\'' ? std::string("'\\''") : std::string(1, c);
    return out + "'";
}

std::string slurp(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    std::ostringstream text;
    text << in.rdbuf();
    return text.str();
}

}  // namespace

Completed run(const std::string& program, const std::vector<std::string>& arguments) {
    TemporaryDirectory capture;
    std::string command = "env -i PATH=/usr/bin:/bin " + quoted(program);
    for (const std::string& argument : arguments) command += " " + quoted(argument);
    command += " > " + quoted((capture.path() / "out").string()) + " 2> " + quoted((capture.path() / "err").string());
    const int status = std::system(command.c_str());
    if (status == -1 || !WIFEXITED(status)) throw std::runtime_error("could not run " + program);
    return {WEXITSTATUS(status), slurp(capture.path() / "out"), slurp(capture.path() / "err")};
}

TemporaryDirectory::TemporaryDirectory() {
    std::string pattern = (std::filesystem::temp_directory_path() / "pkc-test-XXXXXX").string();
    if (!mkdtemp(pattern.data())) throw std::runtime_error("mkdtemp failed");
    path_ = pattern;
}

TemporaryDirectory::~TemporaryDirectory() {
    std::error_code ignored;
    std::filesystem::remove_all(path_, ignored);
}

}  // namespace pkc::test
