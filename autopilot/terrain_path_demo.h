#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include <glm/glm.hpp>

#include "path_planner.h"
#include "../voxel_grid_vulkan/terrain/perlin_terrain.h"

class Camera;
class TerrainRouteOverlay;

/*
    The scene supplies the terrain rendered by the grid and the camera after rebasing.
    A successful build_path starts a worker that reads the grid. The caller keeps its
    contents and origin fixed until poll_result clears busy().
*/
class TerrainPathDemo {
public:
    TerrainPathDemo(
        VulkanEngine& engine,
        VulkanSubmitContext&& submit,
        ComputePassManager& compute,
        VoxelGrid& grid,
        TerrainRouteOverlay& overlay,
        const VehicleGeometry& vehicle);

    void update_surface(const terrain::Settings& settings, const Camera& camera);

    void set_start(const Camera& camera);

    void set_goal(const Camera& camera);

    [[nodiscard]]
    bool build_path(const Camera& camera);

    void set_search_speed(uint32_t expansions_per_second);

    void poll_result();

    void stop() noexcept;

    [[nodiscard]]
    bool has_start() const noexcept;

    [[nodiscard]]
    bool has_goal() const noexcept;

    [[nodiscard]]
    bool busy() const noexcept;

    [[nodiscard]]
    const std::string& status() const noexcept;

private:
    struct Marker {
        NonholonomicPos pose;
        glm::dvec2 origin;
    };

    struct ActiveSearch {
        uint64_t request_id;
        uint64_t previous_result_generation;
        glm::dvec2 origin;
    };

    std::optional<Marker> camera_marker(const Camera& camera) const;

    NonholonomicPos local_pose(const Marker& marker) const;

    bool is_loaded(const NonholonomicPos& pose, const Camera& camera) const;

    void clear_result(const char* status);

    void show_result(const PathPlanner::PathPlannerResult& result, glm::dvec2 origin);

    VoxelGrid& m_grid;
    TerrainRouteOverlay& m_overlay;
    float m_boundary_margin;
    PathIntersectionDetector m_collision_detector;
    PathPlanner m_planner;

    terrain::Settings m_surface;
    glm::dvec2 m_render_origin{0.0};
    std::optional<Marker> m_start;
    std::optional<Marker> m_goal;
    std::optional<ActiveSearch> m_active_search;
    bool m_has_result = false;
    std::string m_status = "Set a start and a goal to build a route.";
};
