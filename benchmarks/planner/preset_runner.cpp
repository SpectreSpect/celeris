#include "preset_runner.h"

#include <chrono>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <glm/common.hpp>

#include "camera/camera.h"
#include "path_utils.h"
#include "preset_grid.h"
#include "vulkan_self/vulkan_submit_context.h"

namespace planner_benchmark {
    namespace {
        VoxelGrid::VoxelGridDesc preset_grid_desc(
            const VehicleGeometry& vehicle,
            Footprint::CollisionMode collision_mode)
        {
            auto desc = terrain_test::test_grid_desc();
            desc.chunk_size = preset_grid_chunk_size;
            desc.voxel_size = glm::vec3(planner_test_scene::voxel_size);
            desc.render_distance = preset_grid_radius;
            desc.count_active_chunks = preset_grid_capacity;
            desc.allocation_retry_list_size = desc.count_active_chunks;
            if (collision_mode == Footprint::CollisionMode::inflated_map) {
                const auto inflation = Footprint::inflation_for(vehicle, desc.voxel_size);
                desc.terrain_footprint_inflation = true;
                desc.inflation_size = inflation.horizontal;
                desc.car_height_voxels = inflation.vertical;
            }
            return desc;
        }

        PathPlanner::Desc preset_planner_desc(
            const VehicleGeometry& vehicle,
            const VoxelGrid::VoxelGridParams& grid,
            PresetRunner::GoalAcceptance goal_acceptance,
            Footprint::CollisionMode collision_mode,
            bool use_reference_clearance,
            bool batch_chunk_reads,
            bool profile_nonholonomic)
        {
            PathPlanner::Desc desc;
            desc.footprint_horizontal_inflation = grid.terrain_footprint_inflation
                ? grid.inflation_size : 0;
            desc.footprint_vertical_inflation = grid.terrain_footprint_inflation
                ? grid.car_height_voxels : 0;
            desc.footprint_collision = collision_mode;
            desc.publish_search_progress = false;
            desc.batch_chunk_reads = batch_chunk_reads;

            auto& search = desc.nonholonomic_astar;
            search.wheel_base = vehicle.front_axle_from_rear - vehicle.rear_axle_from_rear;
            search.allow_flying_over_precipices = false;
            search.require_exact_goal = goal_acceptance == PresetRunner::GoalAcceptance::exact;
            search.use_reed_shepps_fallback = true;
            search.track_explored_paths = false;
            search.max_motion_trace_segments = 0;
            if (use_reference_clearance && !grid.terrain_footprint_inflation) {
                search.reference_clearance_m = vehicle.size.x * 0.5f;
            }
            search.profile_search = profile_nonholonomic;
            return desc;
        }

        NonholonomicPos ground_pose(const planner_test_scene::Pose& pose) {
            const glm::vec2 xz(pose.position);
            return {.pos = {xz.x, 0, xz.y}, .theta = pose.heading};
        }
    }

    VehicleGeometry load_preset_vehicle() {
        return load_vehicle_geometry(
            path_utils::executable_dir() / "configs/vehicles/gazelle_next_sim.yaml"
        );
    }

    PresetRunner::Worker::Worker(
        terrain_test::VoxelGridFixture& fixture,
        const VehicleGeometry& vehicle,
        VulkanSubmitContext submit,
        GoalAcceptance goal_acceptance,
        Footprint::CollisionMode collision_mode,
        bool use_reference_clearance,
        bool batch_chunk_reads,
        bool profile_nonholonomic)
        :   detector(
                fixture.engine().physical_device(),
                fixture.engine().device(),
                submit,
                fixture.compute(),
                fixture.grid(),
                128
            ),
            planner(
                fixture.engine(),
                submit,
                fixture.compute(),
                fixture.grid(),
                detector,
                vehicle,
                preset_planner_desc(
                    vehicle,
                    fixture.grid().params(),
                    goal_acceptance,
                    collision_mode,
                    use_reference_clearance,
                    batch_chunk_reads,
                    profile_nonholonomic
                )
            )
    {
        planner.start(std::move(submit));
    }

    PresetRunner::PresetRunner(
        GoalAcceptance goal_acceptance,
        Footprint::CollisionMode collision_mode,
        bool use_reference_clearance,
        bool batch_chunk_reads,
        bool profile_nonholonomic)
        :   m_vehicle(load_preset_vehicle()),
            m_fixture(preset_grid_desc(m_vehicle, collision_mode)),
            m_worker(
                m_fixture,
                m_vehicle,
                VulkanSubmitContext(
                    m_fixture.engine().device(),
                    m_fixture.engine().graphics_queue()
                ),
                goal_acceptance,
                collision_mode,
                use_reference_clearance,
                batch_chunk_reads,
                profile_nonholonomic
            )
    {}

    void PresetRunner::require_idle() {
        if (m_generation_at_submission &&
            m_worker.planner.request_result_generation() == *m_generation_at_submission) {
            throw std::logic_error("The previous planner request is still running");
        }
        m_generation_at_submission.reset();
    }

    void PresetRunner::load(const planner_test_scene::Scene& scene) {
        require_idle();
        Camera camera(preset_grid_view);
        m_scene_loaded = false;
        m_worker.planner.clear_occupancy_cache();
        m_fixture.grid().update_flat_terrain(m_fixture.window(), camera, scene.pillars);
        m_scene_loaded = true;
    }

    void PresetRunner::preload_voxel_cache() {
        require_idle();
        if (!m_scene_loaded) {
            throw std::logic_error("Load a scene before preloading its voxel chunks.");
        }

        const auto chunk_extent =
            glm::vec3(preset_grid_chunk_size) * planner_test_scene::voxel_size;
        const glm::ivec3 first = glm::ivec3(glm::floor(
            (preset_grid_view - preset_grid_radius) / chunk_extent
        )) - 1;
        const glm::ivec3 last = glm::ivec3(glm::floor(
            (preset_grid_view + preset_grid_radius) / chunk_extent
        )) + 1;

        // Include unloaded neighbors that a boundary or footprint check can query.
        std::vector<glm::ivec3> positions;
        const auto size = last - first + 1;
        positions.reserve(static_cast<std::size_t>(size.x * size.y * size.z));
        for (int z = first.z; z <= last.z; ++z) {
            for (int y = first.y; y <= last.y; ++y) {
                for (int x = first.x; x <= last.x; ++x) {
                    positions.emplace_back(x, y, z);
                }
            }
        }
        m_worker.planner.preload_occupancy_chunks(positions);
    }

    const VehicleGeometry& PresetRunner::vehicle() const noexcept {
        return m_vehicle;
    }

    PathPlanner::PathPlannerResult PresetRunner::plan(
        const planner_test_scene::Pose& start,
        const planner_test_scene::Pose& goal,
        ReferencePathMode mode,
        GoalConnectionMode connection,
        MotionDirectionPolicy motion_direction_policy,
        StateKeyMode state_key_mode)
    {
        require_idle();
        if (!m_scene_loaded) {
            throw std::logic_error("Load a scene before requesting a route");
        }

        using namespace std::chrono_literals;
        auto& planner = m_worker.planner;
        const auto generation = planner.request_result_generation();
        const auto deadline = std::chrono::steady_clock::now() + 45s;
        const auto id = planner.request_path_replan(
            ground_pose(start),
            ground_pose(goal),
            mode,
            connection,
            motion_direction_policy,
            state_key_mode
        );
        m_generation_at_submission = generation;
        while (planner.request_result_generation() == generation) {
            if (std::chrono::steady_clock::now() >= deadline) {
                throw std::runtime_error("Planner request " + std::to_string(id) + " timed out");
            }
            std::this_thread::sleep_for(2ms);
        }

        m_generation_at_submission.reset();
        auto result = planner.request_result_snapshot();
        if (result.request_id != id) {
            throw std::runtime_error("Published the result of a different planner request");
        }
        return result;
    }
}
