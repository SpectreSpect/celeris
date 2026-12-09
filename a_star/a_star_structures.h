#pragma once

#include <cmath>
#include <cstddef>
#include <glm/glm.hpp>
#include <vector>

#include "kinematic_path.h"
#include "../renderer/transform.h"
#include "../vulkan_self/utils.h"
#include "../camera/camera.h"

struct AStarCell {
    float g;
    float f;
    glm::ivec3 pos;
    glm::ivec3 came_from;
    bool no_parent = true;

    bool has_intermediate_pos = false;
    glm::ivec3 intermediate_pos;
};

// struct ByPriority {
//     bool operator()(const AStarCell& a, const AStarCell& b) const {
//         return a.f > b.f; // higher priority first
//     }
// };

struct ByPriority {
    bool operator()(const AStarCell& a, const AStarCell& b) const {
        if (a.f != b.f)
            return a.f > b.f; // Lower f first

        return a.g < b.g;     // On ties, larger g first
    }
};

struct PlainAstarData {
    std::vector<glm::ivec3> path;
    std::vector<float> dist_to_end;
    bool reached_precipice = false;
};

struct NonholonomicAStarCell {
    float g;
    float f;
    NonholonomicPos pos;
    NonholonomicPos came_from;
    std::vector<NonholonomicPos> simulated_motion;
    std::size_t trace_begin = 0;
    std::size_t trace_end = 0;
    bool no_parent = true;
};

struct NonholonomicByPriority {
    bool operator()(const NonholonomicAStarCell& a, const NonholonomicAStarCell& b) const {
        return a.f > b.f; // higher priority first
    }
};

struct DistToPathData {
    float dist;
    int id;
};

struct VehiclePathPoint {
    glm::vec2 position = glm::vec2{0.0f};
    float heading = 0.0f;
    float dir = 1.0f;
};

inline std::vector<VehiclePathPoint> make_forward_vehicle_path(
    const std::vector<glm::vec2>& polyline)
{
    std::vector<VehiclePathPoint> path;
    path.reserve(polyline.size());

    for (glm::vec2 position : polyline) {
        path.push_back(VehiclePathPoint{
            .position = position,
            .heading = 0.0f,
            .dir = 1.0f
        });
    }

    float last_heading = 0.0f;
    for (size_t i = 0; i < path.size(); i++) {
        bool found_heading = false;

        for (size_t j = i + 1; j < path.size(); j++) {
            const glm::vec2 segment = path[j].position - path[i].position;
            if (glm::length(segment) > Utils::eps) {
                last_heading = std::atan2(segment.y, segment.x);
                found_heading = true;
                break;
            }
        }

        if (!found_heading && i > 0) {
            for (size_t j = i; j > 0; j--) {
                const glm::vec2 segment = path[j].position - path[j - 1].position;
                if (glm::length(segment) > Utils::eps) {
                    last_heading = std::atan2(segment.y, segment.x);
                    break;
                }
            }
        }

        path[i].heading = last_heading;
    }

    return path;
}

inline std::vector<VehiclePathPoint> make_vehicle_path(
    const std::vector<NonholonomicPos>& nonholonomic_path)
{
    std::vector<VehiclePathPoint> path;
    path.reserve(nonholonomic_path.size());

    for (const NonholonomicPos& point : nonholonomic_path) {
        path.push_back(VehiclePathPoint{
            .position = glm::vec2{point.pos.x, point.pos.z},
            .heading = point.theta,
            .dir = point.dir < 0.0f ? -1.0f : 1.0f
        });
    }

    return path;
}
