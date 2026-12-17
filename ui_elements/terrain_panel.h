#pragma once

#include <cstdint>
#include <optional>

#include <glm/vec3.hpp>

#include "../a_star/goal_connection_mode.h"
#include "../a_star/motion_direction_policy.h"
#include "../a_star/reference_path_mode.h"
#include "../autopilot/planner_test_scene.h"
#include "../autopilot/terrain_planner.h"
#include "../voxel_grid_vulkan/terrain/perlin_terrain.h"

class TerrainPanel {
public:
    struct PlanningState {
        bool has_start;
        bool has_goal;
        bool busy;
        const char* status;
        TerrainPlanner planner = TerrainPlanner::voxnav;
        bool smac_is_built = false;
        ReferencePathMode reference_mode = ReferencePathMode::unimpended;
        GoalConnectionMode goal_connection_mode = GoalConnectionMode::normal;
        MotionDirectionPolicy motion_direction_policy = MotionDirectionPolicy::allow_reverse;
    };

    struct SceneChange {
        std::optional<planner_test_scene::Preset> preset;
    };

    struct PlanningActions {
        bool open_dynamics = false;
        bool set_start = false;
        bool set_goal = false;
        bool build_path = false;
        std::optional<uint32_t> search_speed;
        std::optional<SceneChange> scene_change;
        std::optional<int> pillar_height;
        std::optional<TerrainPlanner> planner;
        std::optional<ReferencePathMode> reference_mode;
        std::optional<GoalConnectionMode> goal_connection_mode;
        std::optional<MotionDirectionPolicy> motion_direction_policy;
    };

    [[nodiscard]]
    const terrain::Settings& settings() const noexcept;

    [[nodiscard]]
    PlanningActions update(
        float elapsed_seconds,
        glm::dvec3 world_position,
        const PlanningState& planning,
        std::optional<planner_test_scene::Preset> scene);

    void pause_animation();

private:
    static constexpr float default_slice_speed = 0.12f;

    void draw_slice_controls();

    void draw_scene_controls(
        std::optional<planner_test_scene::Preset> scene,
        bool busy,
        PlanningActions& actions);

    void draw_search_speed(PlanningActions& actions);

    terrain::Settings m_settings;
    bool m_animate = false;
    float m_slice_speed = default_slice_speed;
    bool m_limit_search_speed = false;
    int m_search_speed = 100;
    int m_pillar_height = 8;
};
