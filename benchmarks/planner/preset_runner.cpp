#include "preset_runner.h"

#include <chrono>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

#include "camera/camera.h"
#include "path_utils.h"
#include "vulkan_self/vulkan_submit_context.h"

namespace planner_benchmark {
    namespace {
        VoxelGrid::VoxelGridDesc preset_grid_desc() {
            auto desc = terrain_test::test_grid_desc();
            desc.voxel_size = glm::vec3(planner_test_scene::voxel_size);
            desc.render_distance = 32.0f;
            desc.count_active_chunks = 512;
            desc.allocation_retry_list_size = desc.count_active_chunks;
            return desc;
        }

        PathPlanner::Desc preset_planner_desc(const VehicleGeometry& vehicle) {
            PathPlanner::Desc desc;
            desc.footprint_horizontal_inflation = 0;
            desc.footprint_vertical_inflation = 0;
            desc.publish_search_progress = false;

            auto& search = desc.nonholonomic_astar;
            search.wheel_base = vehicle.front_axle_from_rear - vehicle.rear_axle_from_rear;
            search.allow_flying_over_precipices = false;
            search.require_exact_goal = true;
            search.use_reed_shepps_fallback = true;
            search.track_explored_paths = false;
            search.max_motion_trace_segments = 0;
            return desc;
        }

        NonholonomicPos ground_pose(const planner_test_scene::Pose& pose) {
            const glm::vec2 xz(pose.position);
            return {.pos = {xz.x, 0, xz.y}, .theta = pose.heading};
        }
    }

    PresetRunner::Worker::Worker(
        terrain_test::VoxelGridFixture& fixture,
        const VehicleGeometry& vehicle,
        VulkanSubmitContext submit)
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
                preset_planner_desc(vehicle)
            )
    {
        planner.start(std::move(submit));
    }

    PresetRunner::PresetRunner()
        :   m_fixture(preset_grid_desc()),
            m_vehicle(load_vehicle_geometry(
                path_utils::executable_dir() / "configs/vehicles/gazelle_next_sim.yaml"
            )),
            m_worker(
                m_fixture,
                m_vehicle,
                VulkanSubmitContext(
                    m_fixture.engine().device(),
                    m_fixture.engine().graphics_queue()
                )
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
        Camera camera({0, 4, 0});
        m_scene_loaded = false;
        m_fixture.grid().update_flat_terrain(m_fixture.window(), camera, scene.pillars);
        m_scene_loaded = true;
    }

    const VehicleGeometry& PresetRunner::vehicle() const noexcept {
        return m_vehicle;
    }

    PathPlanner::PathPlannerResult PresetRunner::plan(
        const planner_test_scene::Pose& start,
        const planner_test_scene::Pose& goal)
    {
        require_idle();
        if (!m_scene_loaded) {
            throw std::logic_error("Load a scene before requesting a route");
        }

        using namespace std::chrono_literals;
        auto& planner = m_worker.planner;
        const auto generation = planner.request_result_generation();
        const auto deadline = std::chrono::steady_clock::now() + 15s;
        const auto id = planner.request_path_replan(ground_pose(start), ground_pose(goal));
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
