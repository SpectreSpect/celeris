#pragma once

#include <vector>

#include <glm/vec3.hpp>

enum class MotionTraceKind {
    explored, // The incoming motion of a state accepted from the search queue.
    blocked
};

struct TracedMotionSegment {
    glm::vec3 from;
    glm::vec3 to;
    MotionTraceKind kind;
};

struct MotionTrace {
    // Consecutive samples of evaluated motions in the planner's world frame.
    // The final trace omits the edges used by a successful route.
    std::vector<TracedMotionSegment> segments;
    bool truncated = false;
};
