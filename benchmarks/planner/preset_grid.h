#pragma once

#include <cstdint>

#include <glm/vec3.hpp>

namespace planner_benchmark {
    inline constexpr glm::vec3 preset_grid_view{0.0f, 4.0f, 0.0f};
    inline constexpr float preset_grid_radius = 32.0f;
    inline constexpr glm::ivec3 preset_grid_chunk_size{16};
    inline constexpr std::uint32_t preset_grid_capacity = 512;
}
