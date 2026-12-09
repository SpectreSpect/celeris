#pragma once

#include <cstddef>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include <glm/vec3.hpp>

#include "planner_route.h"
#include "vehicle_geometry.h"
#include "../voxel_grid_vulkan/terrain/flat_terrain.h"

namespace planning {
    struct SmacGridView {
        glm::vec3 camera; // Camera in the local voxel grid, in metres.
        float radius;
        glm::ivec3 chunk_size;
        glm::dvec2 origin; // World X/Z at the local grid's origin, aligned to chunks.
    };

    enum class SmacTermination {
        found,
        no_path,
        expansion_limit,
        invalid_endpoints,
        error
    };

    struct SmacResult {
        std::vector<PathPoint> path;
        double plan_ms = 0.0;
        std::size_t expanded_states = 0;
        SmacTermination termination = SmacTermination::error;
        std::string error;
    };

    /*
        Runs the installed Nav2 Smac Hybrid-A* search on a binary 2D costmap.
        Use one sequential runner at a time because Nav2 Humble shares Hybrid state
        between search instances. Load a scene before planning, and keep it loaded for
        the duration of a request.
    */
    class SmacRunner {
    public:
        SmacRunner(
            const VehicleGeometry& vehicle,
            double minimum_turning_radius_m,
            double goal_position_tolerance_m,
            int expansion_limit);

        ~SmacRunner();

    // Project obstacle spans against the body above each column's declared support height.
    // Pillars use absolute voxel indices. Planning poses are local.
        void load(std::span<const terrain::Pillar> pillars, const SmacGridView& view);

        /*
            Coordinates refer to the rear axle. The native samples are returned in
            start-to-goal order. The gear of each sampled interval is inferred from its
            displacement and heading because the upstream result carries poses only.
            Planning time includes per-request search setup and excludes map construction
            and conversion of the result. The common validator judges the returned path.
        */
        [[nodiscard]]
        SmacResult plan(
            const Pose& start,
            const Pose& goal);

    private:
        class Impl;
        std::unique_ptr<Impl> m_impl;
    };
}
