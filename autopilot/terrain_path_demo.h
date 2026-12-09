#pragma once

#include <cstdint>
#include <future>
#include <optional>
#include <string>

#include <glm/glm.hpp>

#include "path_planner.h"
#include "planar_occupancy_grid.h"
#include "planner_test_scene.h"
#include "terrain_planner.h"
#include "terrain_route_overlay.h"
#include "../voxel_grid_vulkan/terrain/perlin_terrain.h"

class Camera;
class Window;

/*
    Scene changes and pillar edits are applied before update_terrain. A successful
    build_path starts a worker that reads the grid. Until poll_result clears busy(),
    the caller may update only the grid's view.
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

    [[nodiscard]]
    std::optional<planner_test_scene::Preset> test_scene() const noexcept;

    void select_test_scene(std::optional<planner_test_scene::Preset> preset);

    void place_pillar(const Camera& camera, int height);

    void update_terrain(
        Window& window,
        Camera& camera,
        const terrain::Settings& perlin,
        std::optional<glm::dvec3> world_view);

    void set_start(const Camera& camera);

    void set_goal(const Camera& camera);

    [[nodiscard]]
    TerrainPlanner planner() const noexcept;

    [[nodiscard]]
    static bool smac_is_built() noexcept;

    void set_planner(TerrainPlanner planner);

    [[nodiscard]]
    ReferencePathMode reference_path_mode() const noexcept;

    void set_reference_path_mode(ReferencePathMode mode);

    [[nodiscard]]
    GoalConnectionMode goal_connection_mode() const noexcept;

    void set_goal_connection_mode(GoalConnectionMode mode);

    [[nodiscard]]
    MotionDirectionPolicy motion_direction_policy() const noexcept;

    void set_motion_direction_policy(MotionDirectionPolicy policy);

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
    struct ActiveScene {
        planner_test_scene::Preset preset;
        planner_test_scene::Scene scene;
    };

    struct Marker {
        NonholonomicPos pose;
        glm::dvec2 origin;
    };

    struct ActiveSearch {
        uint64_t request_id;
        uint64_t previous_result_generation;
        glm::dvec2 origin;
    };

    struct DisplayedRoute {
        TerrainRouteOverlay::Geometry geometry;
        glm::dvec2 origin;
        std::string status;
    };

    static Marker world_marker(const planner_test_scene::Pose& pose);

    void update_surface(const terrain::Settings& settings, const Camera& camera);

    std::optional<Marker> camera_marker(const Camera& camera) const;

    NonholonomicPos local_pose(const Marker& marker) const;

    bool is_loaded(const NonholonomicPos& pose, const Camera& camera) const;

    void clear_result(const char* status);

    void clear_voxnav_result(const char* status);

    static DisplayedRoute plan_on_projection(
        TerrainPlanner planner,
        VehicleGeometry vehicle,
        std::vector<terrain::Pillar> pillars,
        planning::PlanarGridView view,
        planning::Pose start,
        planning::Pose goal,
        ReferencePathMode reference_mode,
        GoalConnectionMode goal_connection_mode,
        MotionDirectionPolicy direction_policy);

    bool start_planar_search(
        const Camera& camera,
        const NonholonomicPos& start,
        const NonholonomicPos& goal);

    void poll_planar();

    void show_result(const PathPlanner::PathPlannerResult& result, glm::dvec2 origin);

    void show_route(DisplayedRoute route);

    void show_cached_route();

    std::optional<DisplayedRoute>& selected_result();

    VoxelGrid& m_grid;
    TerrainRouteOverlay& m_overlay;
    float m_boundary_margin;
    PathIntersectionDetector m_collision_detector;
    PathPlanner m_planner;
    VehicleGeometry m_vehicle;

    std::optional<ActiveScene> m_test_scene;
    terrain::Settings m_surface;
    glm::dvec2 m_render_origin{0.0};
    std::optional<Marker> m_start;
    std::optional<Marker> m_goal;
    ReferencePathMode m_reference_path_mode = ReferencePathMode::unimpended;
    GoalConnectionMode m_goal_connection_mode = GoalConnectionMode::normal;
    MotionDirectionPolicy m_motion_direction_policy = MotionDirectionPolicy::allow_reverse;
    TerrainPlanner m_selected_planner = TerrainPlanner::voxnav;
    std::optional<ActiveSearch> m_active_search;
    std::future<DisplayedRoute> m_planar_search;
    std::optional<DisplayedRoute> m_voxnav_result;
    std::optional<DisplayedRoute> m_voxnav_2d_result;
    std::optional<DisplayedRoute> m_smac_result;
    std::string m_status = "Set a start and a goal to build a route.";
};
