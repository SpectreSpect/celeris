#pragma once

enum class SearchTermination {
    not_finished,
    found,
    frontier_exhausted,
    expansion_limit,
    invalid_endpoints,
    no_reference,
    error,
    cancelled
};
