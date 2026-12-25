#include "key_bytes.hpp"

#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "program_records.hpp"

namespace pkc {
namespace {

using codec::KeyBytes;

template <class... T>
std::string bytes_of(const T&... values) {
    KeyBytes key;
    (key.add(values), ...);
    return key.bytes;
}

TEST(KeyBytesTests, DifferentValuesNeverGiveTheSameBytes) {
    using Texts = std::vector<std::string>;
    EXPECT_NE(bytes_of(std::string("ab"), std::string("c")), bytes_of(std::string("a"), std::string("bc")));
    EXPECT_NE(bytes_of(Texts{"a"}, Texts{}), bytes_of(Texts{}, Texts{"a"}));
    EXPECT_NE(bytes_of(std::optional<Texts>{}), bytes_of(std::optional<Texts>{Texts{}}));
    EXPECT_NE(bytes_of(-0.), bytes_of(0.));
    EXPECT_NE(bytes_of(MovementType::normal), bytes_of(MovementType::stepping));
    EXPECT_EQ(bytes_of(Texts{"a", "b"}, .1), bytes_of(Texts{"a", "b"}, .1));
}

TEST(KeyBytesTests, RejectsNaNAndInfinity) {
    EXPECT_THROW(bytes_of(std::numeric_limits<double>::quiet_NaN()), std::invalid_argument);
    EXPECT_THROW(bytes_of(std::numeric_limits<double>::infinity()), std::invalid_argument);
}

// Skipping "name" leaves out the record's own name, not the name of a record inside it.
TEST(KeyBytesTests, SkipsOnlyTheOutermostRecordsFields) {
    const auto skipping = [](const auto& record, const char* field) {
        KeyBytes key{field};
        key.fields(record);
        return key.bytes;
    };
    const ConstraintRow row{Comparison::less_equal, ConstraintMode::x, "one", 1., 2};
    ConstraintRow renamed = row;
    renamed.name = "two";
    EXPECT_EQ(skipping(row, "name"), skipping(renamed, "name"));
    EXPECT_NE(bytes_of(row), bytes_of(renamed));
    ContactEvent event, other;
    event.avoid_after = std::vector<ConstraintRow>{row};
    other.avoid_after = std::vector<ConstraintRow>{renamed};
    EXPECT_NE(skipping(event, "name"), skipping(other, "name"));
    EXPECT_EQ(skipping(event, "avoidAfter"), skipping(other, "avoidAfter"));
}

}  // namespace
}  // namespace pkc
