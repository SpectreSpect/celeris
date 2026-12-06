#include "terrain_path_demo.h"

#include <utility>

#include "terrain_route_overlay.h"
#include "../camera/camera.h"
#include "../voxel_grid_vulkan/voxel_grid.h"
#include "../vulkan_self/vulkan_engine.h"
#include "../vulkan_self/vulkan_submit_context.h"

namespace {
    PathPlanner::Desc planner_desc(const VehicleGeometry& vehicle) {
        PathPlanner::Desc desc;
        desc.publish_search_progress = true;
        desc.footprint_horizontal_inflation = 0;
        desc.footprint_vertical_inflation = 0;
        auto& search = desc.nonholonomic_astar;
        search.wheel_base = vehicle.front_axle_from_rear - vehicle.rear_axle_from_rear;
        search.allow_flying_over_precipices = false;
        search.track_explored_paths = false;
        search.max_motion_trace_segments = 300'000;
        search.require_exact_goal = true;
        search.use_reed_shepps_fallback = true;
        return desc;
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
            planner_desc(vehicle)
        )
{
    m_planner.start(std::move(submit));
}

void TerrainPathDemo::update_surface(const terrain::Settings& settings, const Camera& camera) {
    const bool planning_surface_changed = !settings.same_height_field(m_surface) ||
        settings.max_drivable_slope != m_surface.max_drivable_slope;
    if (m_has_result && planning_surface_changed) {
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

    m_overlay.begin_search(m_render_origin);
    m_has_result = false;
    m_status = "Preparing the search...";
    const auto previous_result = m_planner.request_result_generation();
    m_active_search = ActiveSearch{
        m_planner.request_path_replan(start, goal),
        previous_result,
        m_render_origin
    };
    return true;
}

void TerrainPathDemo::set_search_speed(uint32_t expansions_per_second) {
    m_planner.set_search_speed(expansions_per_second);
}

void TerrainPathDemo::poll_result() {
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
    if (progress.request_id != search.request_id ||
        (!progress.reference_path && progress.expanded_states == 0 && progress.segments.empty())) {
        return;
    }
    if (progress.reference_path) {
        m_overlay.set_guide_path(*progress.reference_path);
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

void TerrainPathDemo::show_result(const PathPlanner::PathPlannerResult& result, glm::dvec2 origin) {
    m_has_result = true;
    if (!result.error.empty()) {
        m_status = result.error;
        return;
    }

    m_overlay.set_result(result, origin);
    m_status = result.nonholonomic_astar_path.empty()
        ? "No route found to the goal with the requested heading."
        : "Route ready.";
    if (result.motion_trace.truncated) {
        m_status += " The search display reached its segment limit.";
    }
}

void TerrainPathDemo::clear_result(const char* status) {
    m_overlay.clear_result();
    m_has_result = false;
    m_status = status;
}

void TerrainPathDemo::stop() noexcept {
    m_planner.stop();
}

bool TerrainPathDemo::has_start() const noexcept {
    return m_start.has_value();
}

bool TerrainPathDemo::has_goal() const noexcept {
    return m_goal.has_value();
}

bool TerrainPathDemo::busy() const noexcept {
    return m_active_search.has_value();
}

const std::string& TerrainPathDemo::status() const noexcept {
    return m_status;
}
