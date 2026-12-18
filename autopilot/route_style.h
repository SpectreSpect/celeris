#pragma once

#include "arrow.h"

namespace route_style {
    inline constexpr glm::vec4 start_color(0.119f, 0.580f, 1.0f, 1.0f);
    inline constexpr glm::vec4 goal_color(1.0f, 0.247f, 0.009f, 1.0f);
    inline constexpr glm::vec4 forward_color(1.0f, 0.016f, 0.012f, 1.0f);
    inline constexpr glm::vec4 reverse_color(0.016f, 0.11f, 1.0f, 1.0f);
    inline constexpr glm::vec4 guide_color(0.31f, 1.0f, 0.012f, 1.0f);
    inline constexpr glm::vec4 reference_color(0.02f, 0.70f, 1.0f, 1.0f);
    inline constexpr glm::vec4 waypoint_color(0.42f, 0.93f, 1.0f, 1.0f);

    [[nodiscard]]
    inline Arrow make_marker(
        VulkanEngine& engine,
        Mesh& line_quad,
        SlotPassInstance& line_material,
        glm::vec4 color)
    {
        return Arrow(
            engine,
            line_quad,
            line_material,
            color,
            3.5f,
            4.5f,
            glm::vec3(0),
            glm::vec3(1, 0, 0),
            1.15f,
            glm::radians(32.0f)
        );
    }
}
