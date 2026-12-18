#pragma once

#include <optional>

#include <glm/glm.hpp>

/*
    Select original points along one ordered trace. A marker closer than the
    requested pixel distance to the last accepted one shares its marker.
    Start a new selector when the view changes. Zero keeps every visible point.
*/
class PointSpacing {
public:
    PointSpacing(const glm::mat4& view_projection, glm::vec2 viewport, float pixels)
        :   m_view_projection(view_projection),
            m_half_viewport(viewport * 0.5f),
            m_min_distance_squared(pixels * pixels)
    {}

    [[nodiscard]]
    bool accept(glm::vec3 point) {
        const auto clip = m_view_projection * glm::vec4(point, 1.0f);
        if (clip.w <= 0.0f) {
            return false;
        }

        const glm::vec2 screen = glm::vec2(clip) * m_half_viewport / clip.w;
        if (m_previous) {
            const auto delta = screen - *m_previous;
            if (glm::dot(delta, delta) < m_min_distance_squared) {
                return false;
            }
        }
        m_previous = screen;
        return true;
    }

private:
    glm::mat4 m_view_projection;
    glm::vec2 m_half_viewport;
    float m_min_distance_squared;
    std::optional<glm::vec2> m_previous;
};
