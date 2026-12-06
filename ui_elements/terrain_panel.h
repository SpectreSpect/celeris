#pragma once

#include <cstdint>
#include <optional>

#include <glm/vec3.hpp>

#include "../voxel_grid_vulkan/terrain/perlin_terrain.h"

class TerrainPanel {
public:
    struct PlanningState {
        bool has_start;
        bool has_goal;
        bool busy;
        const char* status;
    };

    struct PlanningActions {
        bool set_start = false;
        bool set_goal = false;
        bool build_path = false;
        std::optional<uint32_t> search_speed;
    };

    [[nodiscard]]
    const terrain::Settings& settings() const noexcept;

    [[nodiscard]]
    PlanningActions update(
        float elapsed_seconds,
        glm::dvec3 world_position,
        const PlanningState& planning);

    void pause_animation();

private:
    static constexpr float default_slice_speed = 0.12f;

    void draw_slice_controls();

    void draw_search_speed(PlanningActions& actions);

    terrain::Settings m_settings;
    bool m_animate = false;
    float m_slice_speed = default_slice_speed;
    bool m_limit_search_speed = false;
    int m_search_speed = 100;
};
