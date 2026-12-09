#pragma once

#include <cstddef>
#include <memory>
#include <vector>

#include "../autopilot/planner_route.h"
#include "goal_connection_mode.h"
#include "motion_direction_policy.h"
#include "reference_path_mode.h"
#include "search_termination.h"
#include "state_key_mode.h"

struct VehicleGeometry;

namespace planning {
    struct PlanarOccupancyGrid;

    enum class VoxNav2DCollisionMode {
        inflated_map,
        rectangular_body
    };

    struct VoxNav2DConfig {
        VoxNav2DCollisionMode collision_mode = VoxNav2DCollisionMode::inflated_map;
        int expansion_limit = 5000; // Independent budget for each search stage.
        int heading_bins = 128;
        int integration_steps = 8;
        int periodic_connection_interval = 100;
        int footprint_samples = 5;
        int guide_window = 64;
        double max_steer = 0.6;
        double primitive_length = 1.5;
        double goal_position_tolerance = 0.7;
        double goal_heading_tolerance = 0.3;
        bool allow_diagonal_moves = true;
    };

    struct VoxNav2DOptions {
        ReferencePathMode reference_mode = ReferencePathMode::unimpended;
        GoalConnectionMode goal_connection = GoalConnectionMode::normal;
        MotionDirectionPolicy direction_policy = MotionDirectionPolicy::allow_reverse;
        StateKeyMode state_key_mode = StateKeyMode::pose;
        bool require_exact_goal = false;
        bool use_reference_clearance = false;
    };

    struct VoxNav2DResult {
        SearchTermination termination = SearchTermination::not_finished;
        std::vector<PathPoint> path;
        std::vector<glm::dvec2> guide;
        std::size_t plain_astar_points = 0;
        std::size_t expanded_states = 0;
        std::size_t grid_expanded_states = 0;
        double plan_ms = 0.0;
        double plain_astar_ms = 0.0;
        double unimpended_path_ms = 0.0;
        double nonholonomic_astar_ms = 0.0;
        double initialize_ms = 0.0;
    };

    /*
        Weighted grid search, passability-window guide compression, and kinematic
        search with Reeds–Shepp connections on a finite binary X/Z map. Coordinates
        are metres at the rear axle, with yaw measured from +X toward +Z.
        Occupied and unknown cells are unavailable. Rectangle checks use the
        vehicle's oriented footprint; inflated checks use longitudinal samples.
        load() replaces the snapshot and prepares its collision masks. Calls on
        one instance are sequential; the map must be loaded before planning.
        plan_ms includes the search stages and sampled route reconstruction.
    */
    class VoxNav2DPlanner {
    public:
        explicit VoxNav2DPlanner(
            const VehicleGeometry& vehicle,
            VoxNav2DConfig config = {});

        ~VoxNav2DPlanner();

        VoxNav2DPlanner(VoxNav2DPlanner&&) noexcept;
        VoxNav2DPlanner& operator=(VoxNav2DPlanner&&) noexcept;

        void load(const PlanarOccupancyGrid& map);

        [[nodiscard]]
        VoxNav2DResult plan(
            const Pose& start,
            const Pose& goal,
            const VoxNav2DOptions& options = {});

    private:
        class Impl;
        std::unique_ptr<Impl> m_impl;
    };
}
