#pragma once

#include "clock.h"

namespace celeris {
    template<class State>
    struct StateEstimate {
        State state;
        simulation::Timestamp timestamp;
    };
}
