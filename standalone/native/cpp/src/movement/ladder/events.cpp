// Refusing route ladder events.
#include "pkc/movement/ladder/events.hpp"

#include "../../schema.hpp"

namespace pkc {

void validate_ladder_events(Object& route) {
    const Value entries_value = get_or_insert(route, "ladderEvents", array({}));
    if (!is_list(entries_value)) fail("ladderEvents must be a list");
    if (!items(entries_value).empty())
        throw Unsupported("a route with ladder events is not supported (deprecated; see "
                          "docs/design/ROUTE_EVENT_EVALUATION.md)");
}

}  // namespace pkc
