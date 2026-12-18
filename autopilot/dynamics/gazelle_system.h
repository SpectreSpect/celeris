#pragma once

#include "hybrid_dynamical_system.h"
#include "models/ackermann.h"

namespace celeris::models {
    using GazelleSystem = HybridDynamicalSystem<
        VehicleState,
        VehicleEvent,
        AckermannFlow,
        VehicleTransition>;
}
