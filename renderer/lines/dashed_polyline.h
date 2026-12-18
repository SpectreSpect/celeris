#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <span>

#include "line_instance.h"

/*
    Append a dash pattern measured in metres along the 3D polyline. A dash may
    contain several straight pieces at bends. The sink copies each LineInstance.
    Invalid lengths produce no output. Stop at a non-finite edge or when further
    progress is unrepresentable. Bound both input edges and dash/gap pieces per
    call so a bad prediction cannot exhaust the render thread or its buffers.
*/
template<class Sink>
void append_dashed_polyline(
    std::span<const glm::vec3> points,
    float dash_length,
    float gap_length,
    glm::vec4 color,
    Sink& output)
{
    if (!std::isfinite(dash_length) || dash_length <= 0 ||
        !std::isfinite(gap_length) || gap_length <= 0) {
        return;
    }

    constexpr std::size_t limit = 65'536;
    std::size_t pieces = 0;
    bool drawing = true;
    double remaining = dash_length;
    for (std::size_t i = 1; i < points.size() && i <= limit; ++i) {
        const glm::dvec3 start(points[i - 1]);
        const glm::dvec3 end(points[i]);
        const double length = glm::distance(start, end);
        if (!std::isfinite(length)) {
            return;
        }

        double offset = 0;
        glm::vec3 from = points[i - 1];
        while (offset < length) {
            const double advance = std::min(remaining, length - offset);
            const double next = std::min(length, offset + advance);
            if (next <= offset || pieces == limit) {
                return;
            }
            ++pieces;

            const glm::vec3 to = glm::mix(start, end, next / length);
            if (drawing && from != to) {
                output.push_back(LineInstance{from, to, color});
            }
            from = to;
            offset = next;
            remaining -= advance;
            if (remaining == 0) {
                drawing = !drawing;
                remaining = drawing ? dash_length : gap_length;
            }
        }
    }
}
