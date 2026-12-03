// The opt-in search records: one canonical JSON event per line for every candidate the anchor search checks and every
// later change of its fate (docs/design/SEARCH_RECORDS.md). Writing them never changes the search.
#pragma once

#include <fstream>
#include <string>

#include "pkc/value.hpp"
#include "pkc/search/events.hpp"

namespace pkc {

class SearchRecords {
public:
    // Opens `path`, truncating it, or appending to it for a resumed run; an unwritable path throws std::runtime_error.
    SearchRecords(const std::string& path, bool append);
    void write(const Value& event);
    void write(const SearchEvent& event);

private:
    std::ofstream out_;
};

}  // namespace pkc
