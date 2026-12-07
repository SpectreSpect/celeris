#pragma once

#include <cstddef>
#include <optional>
#include <span>

#include <glm/vec2.hpp>

#include "../../autopilot/vehicle_geometry.h"
#include "../../voxel_grid_vulkan/terrain/flat_terrain.h"

namespace planner_benchmark {
    struct Pose {
        glm::dvec2 position; // Rear axle in world X/Z metres.
        double heading; // Radians from +X toward +Z.
    };

    struct PathPoint {
        Pose pose;
        int direction; // +1 forward or -1 reverse on the interval arriving at this point.
    };

    struct PathMetrics {
        double length_m = 0.0;
        double reverse_length_m = 0.0;
        std::size_t gear_changes = 0;
        std::optional<double> min_clearance_m;
        double goal_position_error_m = 0.0;
        double goal_heading_error_rad = 0.0;
        bool starts_at_requested_pose = false;
        bool reaches_requested_pose = false;
        bool collision_free = true;
    };

    /*
        Evaluate a nonempty route on a flat map. Each interval interpolates the rear axle
        linearly and the yaw along its shortest wrapped difference. Distance is the sum
        of the interval lengths. A zero-length interval does not change gear, and its
        yaw change still sweeps the body. Endpoint tolerances are 0.01 m and 0.01 rad.

        Check the horizontal footprint of the full oriented body against all closed
        cells of positive-height pillars. Contact or a sweep that cannot be certified
        clear within 0.001 m of body motion counts as a collision, with zero clearance.
        For a clear sweep the sampled minimum overestimates clearance by at most 0.005 m.
        With no occupied cells clearance is absent. This measures the supplied
        interpolation, so paths defined by primitives need adequate sampling first.

        Throw std::invalid_argument for empty paths, non-finite poses, invalid directions,
        unusable footprint dimensions or voxel size, negative pillar heights, or
        distances that the numeric representation cannot express.
    */
    [[nodiscard]]
    PathMetrics measure_path(
        std::span<const PathPoint> path,
        Pose start,
        Pose goal,
        const VehicleGeometry& vehicle,
        std::span<const terrain::Pillar> obstacles,
        double voxel_size);
}
