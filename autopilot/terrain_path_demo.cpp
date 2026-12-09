#include "terrain_path_demo.h"

#include <chrono>
#include <cmath>
#include <exception>
#include <limits>
#include <utility>
#include <vector>

#include "terrain_route_overlay.h"
#include "../camera/camera.h"
#include "../voxel_grid_vulkan/voxel_grid.h"
#include "../vulkan_self/vulkan_engine.h"
#include "../vulkan_self/vulkan_submit_context.h"

namespace {
    constexpr terrain::Settings flat_surface{.amplitude = 0.0f, .projection = 1.0f};

    PathPlanner::Desc planner_desc(
        const VehicleGeometry& vehicle,
        const VoxelGrid::VoxelGridParams& grid)
    {
        PathPlanner::Desc desc;
        desc.publish_search_progress = true;
        desc.footprint_horizontal_inflation = grid.inflation_size;
        desc.footprint_vertical_inflation = grid.car_height_voxels;
        desc.footprint_collision = Footprint::CollisionMode::inflated_map;
        auto& search = desc.nonholonomic_astar;
        search.wheel_base = vehicle.front_axle_from_rear - vehicle.rear_axle_from_rear;
        search.allow_flying_over_precipices = false;
        search.track_explored_paths = false;
        search.max_motion_trace_segments = 300'000;
        search.use_reed_shepps_fallback = true;
        return desc;
    }

    bool set_pillar(std::vector<terrain::Pillar>& pillars, terrain::Pillar pillar) {
        for (auto& existing : pillars) {
            if (existing.x != pillar.x || existing.z != pillar.z ||
                existing.base != pillar.base || existing.is_support != pillar.is_support) {
                continue;
            }
            if (existing.height == pillar.height) {
                return false;
            }
            existing.height = pillar.height;
            return true;
        }
        pillars.push_back(pillar);
        return true;
    }

#ifdef CELERIS_HAS_SMAC
    planning::Pose planar_pose(const NonholonomicPos& pose) {
        return {{pose.pos.x, pose.pos.z}, pose.theta};
    }

    planning::SmacResult run_smac(
        VehicleGeometry vehicle,
        std::vector<terrain::Pillar> pillars,
        planning::SmacGridView grid_view,
        planning::Pose start,
        planning::Pose goal)
    {
        constexpr NonholonomicAStar::NonholonomicAStarParams search{};
        const auto wheelbase = vehicle.front_axle_from_rear - vehicle.rear_axle_from_rear;
        try {
            planning::SmacRunner runner(
                vehicle,
                wheelbase / std::tan(search.max_steer),
                search.max_goal_position_error,
                search.iteration_limit
            );
            runner.load(pillars, grid_view);
            return runner.plan(start, goal);
        } catch (const std::exception& error) {
            return {.error = error.what()};
        }
    }
#endif

    std::string smac_status(const planning::SmacResult& result) {
        if (!result.error.empty()) {
            return result.error;
        }
        switch (result.termination) {
            case planning::SmacTermination::found:
                return "Smac route ready.";
            case planning::SmacTermination::expansion_limit:
                return "Smac reached the expansion limit.";
            case planning::SmacTermination::no_path:
                return "Smac did not find a route within its search budget.";
            case planning::SmacTermination::invalid_endpoints:
                return "Smac could not use the requested start or goal.";
            case planning::SmacTermination::error:
                return "Smac search failed.";
        }
        return "Smac search failed.";
    }

    std::string with_expansion_count(std::string status, uint64_t count) {
        status += " " + std::to_string(count);
        status += count == 1 ? " state expanded." : " states expanded.";
        return status;
    }

    std::string voxnav_status(const PathPlanner::PathPlannerResult& result) {
        if (!result.error.empty()) {
            return result.error;
        }
        switch (result.termination) {
            case SearchTermination::found:
                return "VoxNav route ready.";
            case SearchTermination::expansion_limit:
                return "VoxNav reached the expansion limit.";
            case SearchTermination::no_reference:
                return "VoxNav could not build a grid route.";
            case SearchTermination::invalid_endpoints:
                return "VoxNav could not use the requested start or goal.";
            default:
                return "VoxNav did not find a route.";
        }
    }
}

TerrainPathDemo::TerrainPathDemo(
    VulkanEngine& engine,
    VulkanSubmitContext&& submit,
    ComputePassManager& compute,
    VoxelGrid& grid,
    TerrainRouteOverlay& overlay,
    const VehicleGeometry& vehicle)
    :   m_grid(grid),
        m_overlay(overlay),
        m_boundary_margin(
            glm::length(glm::vec3(grid.params().chunk_size) * grid.params().voxel_size) * 0.5f +
            glm::length(vehicle.size)
        ),
        m_collision_detector(
            engine.physical_device(),
            engine.device(),
            submit,
            compute,
            grid,
            1024
        ),
        m_planner(
            engine,
            submit,
            compute,
            grid,
            m_collision_detector,
            vehicle,
            planner_desc(vehicle, grid.params())
        ),
        m_vehicle(vehicle)
{
    m_planner.start(std::move(submit));
}

std::optional<planner_test_scene::Preset> TerrainPathDemo::test_scene() const noexcept {
    return m_test_scene ? std::optional(m_test_scene->preset) : std::nullopt;
}

void TerrainPathDemo::select_test_scene(std::optional<planner_test_scene::Preset> preset) {
    if (busy()) {
        return;
    }
    m_goal_connection_mode = GoalConnectionMode::normal;
    m_motion_direction_policy = MotionDirectionPolicy::allow_reverse;
    if (preset && planner_test_scene::is_right_angle_turn(*preset)) {
        m_goal_connection_mode = GoalConnectionMode::near_goal_only;
        m_motion_direction_policy = MotionDirectionPolicy::prefer_forward;
    }

    if (preset) {
        m_test_scene = ActiveScene{*preset, planner_test_scene::make(*preset)};
        m_start = world_marker(m_test_scene->scene.start);
        m_goal = world_marker(m_test_scene->scene.goal);
        m_overlay.set_start(m_start->pose, m_start->origin);
        m_overlay.set_goal(m_goal->pose, m_goal->origin);
        clear_result("Ready to build the route.");
        return;
    }
    m_test_scene.reset();
    m_selected_planner = TerrainPlanner::voxnav;
    m_start.reset();
    m_goal.reset();
    m_overlay.set_start(std::nullopt, {});
    m_overlay.set_goal(std::nullopt, {});
    clear_result("Set a start and a goal to build a route.");
}

void TerrainPathDemo::place_pillar(const Camera& camera, int height) {
    if (busy() || !m_test_scene || height <= 0) {
        return;
    }
    const auto world = m_grid.terrain_world_position(camera);
    const auto size = m_grid.params().voxel_size;
    const auto column = glm::floor(glm::dvec2(world.x / size.x, world.z / size.z));
    constexpr double lower = static_cast<double>(std::numeric_limits<std::int64_t>::min());
    if (!(column.x >= lower && column.x < -lower && column.y >= lower && column.y < -lower)) {
        return;
    }
    const terrain::Pillar pillar{
        .x = static_cast<std::int64_t>(column.x),
        .z = static_cast<std::int64_t>(column.y),
        .height = height
    };
    if (set_pillar(m_test_scene->scene.pillars, pillar)) {
        clear_result("Pillar placed. Build the route again.");
    }
}

void TerrainPathDemo::update_terrain(
    Window& window,
    Camera& camera,
    const terrain::Settings& perlin,
    std::optional<glm::dvec3> world_view)
{
    if (m_test_scene) {
        m_grid.update_flat_terrain(window, camera, m_test_scene->scene.pillars, world_view);
        update_surface(flat_surface, camera);
    } else {
        m_grid.update_terrain(window, camera, perlin);
        update_surface(perlin, camera);
    }
}

TerrainPathDemo::Marker TerrainPathDemo::world_marker(const planner_test_scene::Pose& pose) {
    return {NonholonomicPos{.theta = pose.heading}, pose.position};
}

void TerrainPathDemo::update_surface(const terrain::Settings& settings, const Camera& camera) {
    const bool planning_surface_changed = !settings.same_height_field(m_surface) ||
        settings.max_drivable_slope != m_surface.max_drivable_slope;
    if ((m_voxnav_result || m_smac_result) && planning_surface_changed) {
        clear_result("Terrain or slope limit changed. Build the route again.");
    }

    m_surface = settings;
    const auto origin = m_grid.terrain_world_position(camera) - glm::dvec3(camera.position);
    m_render_origin = {origin.x, origin.z};
    m_overlay.set_terrain(settings, m_render_origin);
}

std::optional<TerrainPathDemo::Marker> TerrainPathDemo::camera_marker(const Camera& camera) const {
    NonholonomicPos pose;
    if (!NonholonomicPos::from_camera(camera, pose)) {
        return std::nullopt;
    }
    return Marker{pose, m_render_origin};
}

void TerrainPathDemo::set_start(const Camera& camera) {
    const auto marker = camera_marker(camera);
    if (!marker) {
        m_status = "Look toward the start heading.";
        return;
    }
    m_start = marker;
    m_overlay.set_start(marker->pose, marker->origin);
    clear_result(has_goal() ? "Ready to build the route." : "Set the goal and its heading.");
}

void TerrainPathDemo::set_goal(const Camera& camera) {
    const auto marker = camera_marker(camera);
    if (!marker) {
        m_status = "Look toward the arrival heading.";
        return;
    }
    m_goal = marker;
    m_overlay.set_goal(marker->pose, marker->origin);
    clear_result(has_start() ? "Ready to build the route." : "Set the start and its heading.");
}

NonholonomicPos TerrainPathDemo::local_pose(const Marker& marker) const {
    const glm::dvec2 local(marker.pose.pos.x, marker.pose.pos.z);
    const auto world = marker.origin + local;
    const auto offset = world - m_render_origin;
    const auto size = m_grid.params().voxel_size;
    const glm::dvec2 horizontal_size(size.x, size.z);
    const auto column = marker.origin + glm::floor(local / horizontal_size) * horizontal_size;
    NonholonomicPos pose = marker.pose;
    pose.pos = {
        static_cast<float>(offset.x),
        terrain::surface_height(m_surface, column.x, column.y, size.y),
        static_cast<float>(offset.y)
    };
    return pose;
}

bool TerrainPathDemo::is_loaded(const NonholonomicPos& pose, const Camera& camera) const {
    return glm::length(pose.pos - camera.position) + m_boundary_margin <=
        m_grid.params().render_distance;
}

TerrainPlanner TerrainPathDemo::planner() const noexcept {
    return m_selected_planner;
}

bool TerrainPathDemo::smac_is_built() noexcept {
#ifdef CELERIS_HAS_SMAC
    return true;
#else
    return false;
#endif
}

void TerrainPathDemo::set_planner(TerrainPlanner planner) {
    if (busy() || planner == m_selected_planner ||
        (planner == TerrainPlanner::smac && !(m_test_scene && smac_is_built()))) {
        return;
    }
    m_selected_planner = planner;
    show_cached_route();
}

ReferencePathMode TerrainPathDemo::reference_path_mode() const noexcept {
    return m_reference_path_mode;
}

void TerrainPathDemo::set_reference_path_mode(ReferencePathMode mode) {
    if (busy() || m_reference_path_mode == mode) {
        return;
    }
    m_reference_path_mode = mode;
    clear_voxnav_result("Reference changed. Build the route again.");
}

GoalConnectionMode TerrainPathDemo::goal_connection_mode() const noexcept {
    return m_goal_connection_mode;
}

void TerrainPathDemo::set_goal_connection_mode(GoalConnectionMode mode) {
    if (busy() || m_goal_connection_mode == mode) {
        return;
    }
    m_goal_connection_mode = mode;
    clear_voxnav_result("Goal connection mode changed. Build the route again.");
}

MotionDirectionPolicy TerrainPathDemo::motion_direction_policy() const noexcept {
    return m_motion_direction_policy;
}

void TerrainPathDemo::set_motion_direction_policy(MotionDirectionPolicy policy) {
    if (busy() || m_motion_direction_policy == policy) {
        return;
    }
    m_motion_direction_policy = policy;
    clear_voxnav_result("Direction preference changed. Build the route again.");
}

bool TerrainPathDemo::build_path(const Camera& camera) {
    if (busy() || !m_start || !m_goal) {
        return false;
    }

    const auto start = local_pose(*m_start);
    const auto goal = local_pose(*m_goal);
    if (!is_loaded(start, camera) || !is_loaded(goal, camera)) {
        m_status = "Fly closer so both markers are inside the loaded terrain.";
        return false;
    }

    if (m_selected_planner == TerrainPlanner::smac) {
        return start_smac(camera, start, goal);
    }

    m_overlay.begin_search(m_render_origin);
    m_voxnav_result.reset();
    m_status = "Preparing the search...";
    const auto previous_result = m_planner.request_result_generation();
    const auto request_id = m_planner.request_path_replan(
        start,
        goal,
        m_reference_path_mode,
        m_goal_connection_mode,
        m_motion_direction_policy
    );
    m_active_search = ActiveSearch{
        request_id,
        previous_result,
        m_render_origin
    };
    return true;
}

bool TerrainPathDemo::start_smac(
    [[maybe_unused]] const Camera& camera,
    [[maybe_unused]] const NonholonomicPos& start,
    [[maybe_unused]] const NonholonomicPos& goal)
{
#ifdef CELERIS_HAS_SMAC
    if (m_test_scene) {
        const planning::SmacGridView view{
            .camera = camera.position,
            .radius = m_grid.params().render_distance,
            .chunk_size = glm::ivec3(m_grid.params().chunk_size),
            .origin = m_render_origin
        };
        try {
            m_smac_search = std::async(
                std::launch::async,
                run_smac,
                m_vehicle,
                m_test_scene->scene.pillars,
                view,
                planar_pose(start),
                planar_pose(goal)
            );
        } catch (const std::exception& error) {
            m_status = error.what();
            return false;
        }
        m_smac_origin = m_render_origin;
        m_smac_result.reset();
        m_overlay.begin_search(m_smac_origin);
        m_status = "Smac is searching...";
        return true;
    }
#endif
    m_status = "Smac requires a flat test scene and a build with Nav2.";
    return false;
}

void TerrainPathDemo::set_search_speed(uint32_t expansions_per_second) {
    m_planner.set_search_speed(expansions_per_second);
}

void TerrainPathDemo::poll_result() {
    if (m_smac_search.valid()) {
        poll_smac();
        return;
    }
    if (!m_active_search) {
        return;
    }

    const auto search = *m_active_search;
    if (m_planner.request_result_generation() != search.previous_result_generation) {
        const auto result = m_planner.request_result_snapshot();
        if (result.request_id == search.request_id) {
            m_active_search.reset();
            show_result(result, search.origin);
            return;
        }
    }

    const auto progress = m_planner.take_search_progress(search.request_id);
    if (progress.request_id != search.request_id) {
        return;
    }
    if (!progress.reference_path && !progress.reference_waypoints &&
        progress.expanded_states == 0 && progress.segments.empty()) {
        return;
    }
    if (progress.reference_path) {
        m_overlay.set_guide_path(*progress.reference_path);
    }
    if (progress.reference_waypoints) {
        m_overlay.set_reference_waypoints(*progress.reference_waypoints, m_reference_path_mode);
    }
    if (!progress.segments.empty()) {
        m_overlay.append_motion_trace(progress.segments);
    }
    const char* expansion_label = progress.expanded_states == 1
        ? " state expanded."
        : " states expanded.";
    m_status = "Searching... " + std::to_string(progress.expanded_states) + expansion_label;
    if (progress.trace_truncated) {
        m_status += " The search display reached its segment limit.";
    }
}

void TerrainPathDemo::poll_smac() {
    if (m_smac_search.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        const auto result = m_smac_search.get();
        show_route({
            TerrainRouteOverlay::geometry(result.path),
            m_smac_origin,
            with_expansion_count(smac_status(result), result.expanded_states)
        });
    }
}

void TerrainPathDemo::show_result(const PathPlanner::PathPlannerResult& result, glm::dvec2 origin) {
    auto status = with_expansion_count(voxnav_status(result), result.expanded_states);
    if (result.motion_trace.truncated) {
        status += " The search display reached its segment limit.";
    }
    show_route({m_overlay.geometry(result, m_reference_path_mode), origin, std::move(status)});
}

void TerrainPathDemo::show_route(DisplayedRoute route) {
    selected_result() = std::move(route);
    show_cached_route();
}

void TerrainPathDemo::show_cached_route() {
    const auto& result = selected_result();
    if (result) {
        m_overlay.set_segments(result->geometry, result->origin);
        m_status = result->status;
    } else {
        m_overlay.clear_result();
        m_status = has_start() && has_goal()
            ? "Ready to build the route."
            : "Set a start and a goal to build a route.";
    }
}

std::optional<TerrainPathDemo::DisplayedRoute>& TerrainPathDemo::selected_result() {
    return m_selected_planner == TerrainPlanner::smac ? m_smac_result : m_voxnav_result;
}

void TerrainPathDemo::clear_result(const char* status) {
    m_overlay.clear_result();
    m_voxnav_result.reset();
    m_smac_result.reset();
    m_status = status;
}

void TerrainPathDemo::clear_voxnav_result(const char* status) {
    if (!m_voxnav_result) {
        return;
    }
    m_voxnav_result.reset();
    if (m_selected_planner == TerrainPlanner::voxnav) {
        m_overlay.clear_result();
        m_status = status;
    }
}

void TerrainPathDemo::stop() noexcept {
    m_planner.stop();
    if (m_smac_search.valid()) {
        m_smac_search.wait();
    }
}

bool TerrainPathDemo::has_start() const noexcept {
    return m_start.has_value();
}

bool TerrainPathDemo::has_goal() const noexcept {
    return m_goal.has_value();
}

bool TerrainPathDemo::busy() const noexcept {
    return m_active_search.has_value() || m_smac_search.valid();
}

const std::string& TerrainPathDemo::status() const noexcept {
    return m_status;
}
