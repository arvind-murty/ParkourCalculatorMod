#include "pkc/canonical.hpp"

#include <cmath>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "pkc/io/store.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::golden;
using test::key;

// Python's str of these code points, as UTF-8.
std::string utf8(std::uint32_t c) {
    std::string out;
    if (c < 0x80) {
        out += static_cast<char>(c);
    } else if (c < 0x800) {
        out += static_cast<char>(0xc0 | (c >> 6));
        out += static_cast<char>(0x80 | (c & 0x3f));
    } else if (c < 0x10000) {
        out += static_cast<char>(0xe0 | (c >> 12));
        out += static_cast<char>(0x80 | ((c >> 6) & 0x3f));
        out += static_cast<char>(0x80 | (c & 0x3f));
    } else {
        out += static_cast<char>(0xf0 | (c >> 18));
        out += static_cast<char>(0x80 | ((c >> 12) & 0x3f));
        out += static_cast<char>(0x80 | ((c >> 6) & 0x3f));
        out += static_cast<char>(0x80 | (c & 0x3f));
    }
    return out;
}

void walk(const Value& value, std::vector<std::string>& out) {
    out.push_back(digest(value));
    if (is_object(value))
        for (const auto& [name, child] : fields(value)) walk(child, out);
    if (is_list(value))
        for (const Value& child : items(value)) walk(child, out);
}

// The native encoder must reproduce parkour_solver.canonical byte for byte: search order ties break on it.
TEST(CanonicalIdentityTests, EdgeValuesMatchPythonBytes) {
    const Value g = golden("native_core/canonical");
    for (const Value& row : items(key(g, "edge"))) {
        const Array& r = items(row);
        EXPECT_EQ(as_text(r.at(1)), canonical_json(r.at(0)));
        EXPECT_EQ(as_text(r.at(2)), digest(r.at(0)));
    }
}

TEST(CanonicalIdentityTests, SeededFloatAndStringFuzz) {
    const Value g = golden("native_core/canonical");
    test::SplitMix stream(20261120);
    const Array& floats = items(key(g, "floats"));
    std::size_t next = 0;
    for (int i = 0; i < 20000; ++i) {
        const std::uint64_t bits = stream.next();
        double x;
        std::memcpy(&x, &bits, sizeof x);
        if (std::isfinite(x)) EXPECT_EQ(as_text(floats.at(next++)), float_repr(x));
    }
    EXPECT_EQ(floats.size(), next);
    const std::uint32_t ranges[3][2] = {{0, 0x80}, {0x80, 0xd800}, {0xe000, 0x110000}};
    for (const Value& expected : items(key(g, "texts"))) {
        std::string s;
        for (std::uint64_t n = stream.next() % 12; n > 0; --n) {
            const auto& range = ranges[stream.next() % 3];
            s += utf8(static_cast<std::uint32_t>(range[0] + stream.next() % (range[1] - range[0])));
        }
        EXPECT_EQ(as_text(expected), canonical_json(text(s)));
    }
    for (const Value& expected : items(key(g, "sha256"))) {
        std::string data(stream.next() % 300, '\0');
        for (char& c : data) c = static_cast<char>(stream.next() & 0xff);
        EXPECT_EQ(as_text(expected), sha256_hex(data));
    }
}

TEST(CanonicalIdentityTests, EveryValueInTheReal11RequestsMatches) {
    const Value g = golden("native_core/canonical");
    const Object& expected = fields(key(g, "real11"));
    const std::filesystem::path cases = std::filesystem::path(PKC_TEST_FIXTURES) / "../../cases/real11";
    std::size_t files = 0;
    for (const auto& entry : std::filesystem::directory_iterator(cases)) {
        if (entry.path().extension() != ".json") continue;
        std::vector<std::string> digests;
        walk(read_json(entry.path().string()), digests);
        const Value& recorded = at(expected, entry.path().filename().string());
        ASSERT_EQ(items(recorded).size(), digests.size()) << entry.path();
        for (std::size_t i = 0; i < digests.size(); ++i) EXPECT_EQ(as_text(items(recorded)[i]), digests[i]);
        ++files;
    }
    EXPECT_EQ(expected.size(), files);
}

// The Python test's TypeError cases (non-string keys, 2**64, objects, sets) are pybind conversions: no Value holds them.
TEST(CanonicalIdentityTests, RejectsWhatJsonRejectsOrIdentityNeverUses) {
    for (const Value& value : {real(std::nan("")), array({real(INFINITY)}), object({{"a", real(-INFINITY)}})})
        EXPECT_THROW(digest(value), std::invalid_argument);
}

}  // namespace
}  // namespace pkc
