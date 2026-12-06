#pragma once

#include <glm/vec3.hpp>

#include "../voxel_grid_vulkan/terrain/perlin_terrain.h"

class TerrainPanel {
public:
    [[nodiscard]]
    const terrain::Settings& settings() const noexcept;

    void update(float elapsed_seconds, glm::dvec3 world_position);

private:
    static constexpr float default_slice_speed = 0.12f;

    void draw_slice_controls();

    terrain::Settings m_settings;
    bool m_animate = false;
    float m_slice_speed = default_slice_speed;
};
