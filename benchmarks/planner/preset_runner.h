#pragma once

#include <cstdint>
#include <optional>

#include "autopilot/path_planner.h"
#include "autopilot/planner_test_scene.h"
#include "tests/terrain/voxel_grid_fixture.h"

namespace planner_benchmark {
    [[nodiscard]]
    VehicleGeometry load_preset_vehicle();

    /*
        A single caller loads one flat scene, then submits requests against its frozen
        grid. The fixture uses a hidden Vulkan window. Generation happens in load(),
        outside the planner's reported timings.
    */
    class PresetRunner {
    public:
        enum class GoalAcceptance {
            tolerance,
            exact
        };

        explicit PresetRunner(
            GoalAcceptance goal_acceptance = GoalAcceptance::tolerance,
            Footprint::CollisionMode collision_mode = Footprint::CollisionMode::terrain_vehicle_bounds,
            bool use_reference_clearance = true,
            bool batch_chunk_reads = false,
            bool profile_nonholonomic = false);

        void load(const planner_test_scene::Scene& scene);

        void preload_voxel_cache();

        [[nodiscard]]
        const VehicleGeometry& vehicle() const noexcept;

        /*
            Poses use world X/Z in metres at the rear axle, and yaw in radians.
            Returns the new request's result, including planner errors or an empty
            path. If waiting times out, the map stays frozen until that request ends.
        */
        [[nodiscard]]
        PathPlanner::PathPlannerResult plan(
            const planner_test_scene::Pose& start,
            const planner_test_scene::Pose& goal,
            ReferencePathMode mode = ReferencePathMode::unimpended,
            GoalConnectionMode connection = GoalConnectionMode::normal,
            MotionDirectionPolicy motion_direction_policy = MotionDirectionPolicy::allow_reverse,
            StateKeyMode state_key_mode = StateKeyMode::pose);

    private:
        struct Worker {
            Worker(
                terrain_test::VoxelGridFixture& fixture,
                const VehicleGeometry& vehicle,
                VulkanSubmitContext submit,
                GoalAcceptance goal_acceptance,
                Footprint::CollisionMode collision_mode,
                bool use_reference_clearance,
                bool batch_chunk_reads,
                bool profile_nonholonomic);

            PathIntersectionDetector detector;
            PathPlanner planner;
        };

        void require_idle();

        VehicleGeometry m_vehicle;
        terrain_test::VoxelGridFixture m_fixture;
        Worker m_worker;
        bool m_scene_loaded = false;
        std::optional<std::uint64_t> m_generation_at_submission;
    };
}
