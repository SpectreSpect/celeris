#pragma once

#include <glm/vec2.hpp>

namespace planning {
    struct Pose {
        glm::dvec2 position; // Rear axle in X/Z metres.
        double heading; // Radians from +X toward +Z.
    };

    struct PathPoint {
        Pose pose;
        int direction; // +1 forward or -1 reverse on the interval arriving at this point.
    };
}
