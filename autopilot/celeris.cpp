#include "celeris.h"

#include <algorithm>
#include <stdexcept>
#include <utility>

#include "../managers/manager_bundle.h"
#include "../path_utils.h"
#include "../voxel_grid_vulkan/voxel_grid.h"
#include "../vulkan_self/vulkan_engine.h"
#include "../vulkan_self/vulkan_submit_context.h"

namespace {
    std::filesystem::path resolve_celeris_file_path(const std::filesystem::path& path) {
        if (path.is_absolute()) {
            return path;
        }

#ifdef CELERIS_SOURCE_DIR
        const std::filesystem::path source_root = CELERIS_SOURCE_DIR;
        if (std::filesystem::exists(source_root)) {
            return source_root / path;
        }
#endif
        return path_utils::executable_dir() / path;
    }

    SensorReceiverBlock::Desc sensor_settings(const Celeris::CelerisDesc& desc, VoxelGrid& grid) {
        auto sensors = desc.sensors;
        sensors.max_voxel_writes = std::max(sensors.max_voxel_writes, desc.point_map.max_points);
        if (sensors.max_voxel_writes > grid.params().max_write_count) {
            throw std::invalid_argument("Voxel write capacity must fit one scan or saved map");
        }
        return sensors;
    }

    PathPlanner::Desc planner_settings(
        PathPlanner::Desc planner,
        const VehicleGeometry& geometry,
        VoxelGrid& grid)
    {
        const auto inflation = Footprint::inflation_for(geometry, grid.voxel_size());
        planner.footprint_horizontal_inflation = inflation.horizontal;
        planner.footprint_vertical_inflation = inflation.vertical;
        planner.footprint_collision = Footprint::CollisionMode::inflated_map;
        planner.nonholonomic_astar.wheel_base =
            geometry.front_axle_from_rear - geometry.rear_axle_from_rear;
        planner.nonholonomic_astar.track_explored_paths = false;
        return planner;
    }
}

Celeris::Celeris(
    VulkanEngine& engine,
    ManagerBundle& managers,
    VulkanSubmitContext& submit_context,
    VoxelGrid& grid,
    const VehicleGeometry& geometry,
    const CelerisDesc& desc)
    :   m_engine(engine),
        m_grid(grid),
        m_geometry(geometry),
        m_sensors(engine, managers, engine.compute_queue(), sensor_settings(desc, grid)),
        m_map(engine, managers, desc.point_map),
        m_trajectory(geometry, desc.max_steering_angle),
        m_intersections(
            engine.physical_device(),
            engine.device(),
            submit_context,
            managers.compute_pass_manager(),
            grid,
            desc.max_intersection_points
        ),
        m_planner(
            engine,
            submit_context,
            managers,
            grid,
            m_intersections,
            m_geometry,
            planner_settings(desc.planner, geometry, grid)
        ),
        m_navigation(geometry, desc.max_steering_angle, desc.local_planner)
{}

Celeris::~Celeris() {
    stop();
}

void Celeris::start(VulkanSubmitContext&& planner_context) {
    if (m_started) {
        return;
    }
    m_sensors.start();
    m_planner.start(std::move(planner_context));
    m_started = true;
}

void Celeris::stop() {
    m_navigation.clear();
    if (m_started) {
        m_planner.stop();
        m_sensors.stop();
        m_started = false;
        m_request = 0;
    }
}

void Celeris::update_local_planner() {
    if (m_started && !m_saved_map && !path_planning_busy() && has_planned_path()) {
        m_navigation.update(m_trajectory, m_planner.footprint());
    }
}

celeris::local::Navigation& Celeris::navigation() noexcept {
    return m_navigation;
}

void Celeris::update() {
    sync_path_planner_result();
    if (!m_saved_map && m_started) {
        m_sensors.update(m_map, &m_grid);
        update_vehicle();
    }
}

void Celeris::update_vehicle() {
    const auto& samples = m_sensors.measurements();
    const bool starting = !m_trajectory.has_pose();
    if (starting && samples.fused_scan) {
        m_trajectory.correct_pose(*samples.fused_scan);
    }
    for (const auto& imu : samples.imu) {
        m_trajectory.observe_imu(imu);
    }
    if (!starting && samples.fused_scan) {
        m_trajectory.correct_pose(*samples.fused_scan);
    }
    if (samples.steering) {
        m_trajectory.set_steering(*samples.steering);
    }
}

OdometryEstimator& Celeris::odometry_estimator() {
    return m_sensors.odometry_estimator();
}

bool Celeris::has_vehicle_pose() const noexcept {
    return m_trajectory.has_pose();
}

const celeris::models::LiveVehicleTrajectory& Celeris::vehicle_trajectory() const noexcept {
    return m_trajectory;
}

const Transform& Celeris::vehicle_transform() const noexcept {
    return m_trajectory.transform();
}

float Celeris::vehicle_speed() const noexcept {
    return static_cast<float>(m_trajectory.state().forward_velocity);
}

float Celeris::vehicle_steering_angle() const noexcept {
    return static_cast<float>(m_trajectory.state().steering_angle);
}

const VehicleGeometry& Celeris::vehicle_geometry() const noexcept {
    return m_geometry;
}

float Celeris::wheel_radius() const noexcept {
    return m_geometry.wheel_radius;
}

uint32_t Celeris::received_scan_count() const noexcept {
    return m_sensors.processed_scan_count();
}

uint32_t Celeris::processed_imu_count() const noexcept {
    return m_sensors.processed_imu_count();
}

uint64_t Celeris::dynamics_steps() const noexcept {
    return m_trajectory.steps();
}

uint64_t Celeris::pose_corrections() const noexcept {
    return m_trajectory.corrections();
}

void Celeris::set_start(const NonholonomicPos& position) {
    m_start = position;
    invalidate_path();
}

void Celeris::set_goal(const NonholonomicPos& position) {
    m_goal = position;
    invalidate_path();
}

bool Celeris::has_start_position() const noexcept {
    return m_start.has_value();
}

bool Celeris::has_goal_position() const noexcept {
    return m_goal.has_value();
}

NonholonomicPos Celeris::start_position() const {
    return m_start.value();
}

NonholonomicPos Celeris::goal_position() const {
    return m_goal.value();
}

bool Celeris::adjust_to_ground(
    glm::vec3& position,
    int max_step_up,
    int max_drop,
    int max_y_diff,
    bool allow_flying_over_precipices)
{
    if (path_planning_busy()) {
        return false;
    }
    m_planner.clear_occupancy_cache();
    return m_planner.request_adjust_to_ground(
        position,
        max_step_up,
        max_drop,
        max_y_diff,
        allow_flying_over_precipices
    );
}

void Celeris::invalidate_path() {
    m_navigation.clear();
    m_result = {};
    m_request = 0;
    ++m_path_generation;
}

void Celeris::request_path_replan() {
    if (!m_started || !m_start || !m_goal || path_planning_busy()) {
        return;
    }

    invalidate_path();
    m_planner.clear_occupancy_cache();
    m_request = m_planner.request_path_replan(*m_start, *m_goal);
}

void Celeris::sync_path_planner_result() {
    if (!m_request || m_planner.request_result_generation() == m_result_generation) {
        return;
    }

    auto result = m_planner.request_result_snapshot();
    m_result_generation = result.generation;
    if (result.request_id == m_request) {
        m_result = std::move(result);
        m_request = 0;
        if (!m_saved_map && m_result.termination == SearchTermination::found) {
            m_navigation.set_route(m_result.nonholonomic_astar_path);
        }
        ++m_path_generation;
    }
}

bool Celeris::path_planning_busy() const {
    return m_request || m_planner.request_has_pending_replan() || m_planner.request_is_planning();
}

bool Celeris::has_planned_path() const noexcept {
    return !m_result.nonholonomic_astar_path.empty();
}

const char* Celeris::path_status() const noexcept {
    if (m_request) {
        return "Planning global path...";
    }
    if (!m_start || !m_goal) {
        return "Set both markers to plan a route.";
    }
    switch (m_result.termination) {
    case SearchTermination::found:
        return "Global path ready.";
    case SearchTermination::expansion_limit:
        return "Search reached the expansion limit.";
    case SearchTermination::no_reference:
        return "No reference path on this map.";
    case SearchTermination::invalid_endpoints:
        return "Start or goal is not on usable ground.";
    case SearchTermination::frontier_exhausted:
        return "No feasible route found.";
    case SearchTermination::error:
        return m_result.error.c_str();
    case SearchTermination::cancelled:
        return "Search cancelled.";
    default:
        return "Ready to plan.";
    }
}

uint64_t Celeris::path_generation() const noexcept {
    return m_path_generation;
}

const PathPlanner::PathPlannerResult& Celeris::path_result_snapshot() const noexcept {
    return m_result;
}

VulkanEngine* Celeris::engine() noexcept {
    return &m_engine;
}

VoxelGrid* Celeris::voxel_grid() noexcept {
    return &m_grid;
}

glm::vec3 Celeris::voxel_size() const noexcept {
    return m_grid.voxel_size();
}

VoxelPointMap& Celeris::voxel_point_map() noexcept {
    return m_map.point_map();
}

void Celeris::rebuild_inflation(glm::uvec3 negative, glm::uvec3 positive) {
    if (path_planning_busy()) {
        throw std::logic_error("Cannot change inflation during a search");
    }

    const auto& params = m_grid.params();
    if (glm::any(glm::greaterThan(negative, params.chunk_size)) ||
        glm::any(glm::greaterThan(positive, params.chunk_size))) {
        throw std::invalid_argument("Inflation extents must fit within a chunk");
    }

    m_engine.device().wait_idle();
    m_grid.clear_map();
    m_grid.set_inflated_voxel_debug_display(
        params.display_inflated_voxels,
        params.inflated_voxel_color,
        params.inflated_curvature_limit_exceeded_voxel_color,
        negative.x,
        positive.x,
        negative.y,
        positive.y,
        negative.z,
        positive.z
    );
    m_planner.clear_occupancy_cache();
    invalidate_path();
    m_sensors.voxelize_map(m_map, m_grid);
}

std::filesystem::path Celeris::saved_maps_directory() {
    return resolve_celeris_file_path("saved_maps");
}

void Celeris::save_map(const std::filesystem::path& path) {
    auto destination = resolve_celeris_file_path(path);
    destination.replace_extension(".vpm");
    std::filesystem::create_directories(destination.parent_path());
    voxel_point_map().save(destination);
}

void Celeris::reset_map_tracking() {
    m_grid.clear_map();
    m_planner.clear_occupancy_cache();
    m_sensors.reset_tracking();
    m_trajectory.reset();
    m_start.reset();
    m_goal.reset();
    invalidate_path();
}

void Celeris::load_map(const std::filesystem::path& path) {
    if (path_planning_busy()) {
        throw std::logic_error("Wait for the current search before loading another map");
    }
    m_engine.device().wait_idle();
    voxel_point_map().load(resolve_celeris_file_path(path));
    reset_map_tracking();
    m_saved_map = true;
    m_sensors.voxelize_map(m_map, m_grid);
}

void Celeris::resume_live_map() {
    if (!m_saved_map || path_planning_busy()) {
        return;
    }
    m_engine.device().wait_idle();
    m_map.clear();
    reset_map_tracking();
    m_saved_map = false;
}

bool Celeris::using_saved_map() const noexcept {
    return m_saved_map;
}
