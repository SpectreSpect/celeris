#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

#include "renderer/lines/dashed_polyline.h"
#include "renderer/lines/point_spacing.h"

namespace {
    constexpr glm::vec4 color{0.25f, 0.75f, 1.0f, 1.0f};

    void require(bool condition, const char* message) {
        if (!condition) {
            throw std::runtime_error(message);
        }
    }

    void check_segment(const LineInstance& line, glm::vec3 start, glm::vec3 end) {
        require(glm::distance(line.p0, start) < 1e-5f, "Wrong start of dash");
        require(glm::distance(line.p1, end) < 1e-5f, "Wrong end of dash");
        require(line.color == color, "Wrong dash color");
    }

    void check_straight_line() {
        const std::vector<glm::vec3> points{{4, 0, 0}, {-1, 0, 0}};
        std::vector<LineInstance> lines{{{6, 0, 0}, {5, 0, 0}, color}};
        append_dashed_polyline(points, 1.5f, 0.5f, color, lines);

        require(lines.size() == 4, "Expected three dashes after the existing line");
        check_segment(lines[0], {6, 0, 0}, {5, 0, 0});
        check_segment(lines[1], {4, 0, 0}, {2.5f, 0, 0});
        check_segment(lines[2], {2, 0, 0}, {0.5f, 0, 0});
        check_segment(lines[3], {0, 0, 0}, {-1, 0, 0});
    }

    void check_bends() {
        const std::vector<glm::vec3> points{
            {0, 0, 0},
            {0, 0.5f, 0},
            {0, 0.5f, 0},
            {0, 0.5f, 1.25f},
            {1, 0.5f, 1.25f}
        };
        std::vector<LineInstance> lines;
        append_dashed_polyline(points, 1, 1, color, lines);

        require(lines.size() == 3, "Dash or gap restarted at a vertex");
        check_segment(lines[0], {0, 0, 0}, {0, 0.5f, 0});
        check_segment(lines[1], {0, 0.5f, 0}, {0, 0.5f, 0.5f});
        check_segment(lines[2], {0.25f, 0.5f, 1.25f}, {1, 0.5f, 1.25f});
    }

    void check_degenerate_inputs() {
        const auto infinity = std::numeric_limits<float>::infinity();
        const auto nan = std::numeric_limits<float>::quiet_NaN();
        std::vector<glm::vec3> points;
        std::vector<LineInstance> lines;
        append_dashed_polyline(points, 1, 1, color, lines);
        points.push_back({0, 0, 0});
        append_dashed_polyline(points, 1, 1, color, lines);
        points.push_back({1, 0, 0});
        for (const float invalid : {0.0f, -1.0f, infinity, nan}) {
            append_dashed_polyline(points, invalid, 1, color, lines);
            append_dashed_polyline(points, 1, invalid, color, lines);
        }
        points.back().x = nan;
        append_dashed_polyline(points, 1, 1, color, lines);
        require(lines.empty(), "Degenerate inputs created geometry");

        points.back().x = std::numeric_limits<float>::max();
        append_dashed_polyline(points, 1, 1, color, lines);
        require(!lines.empty() && lines.size() <= 65'536, "Unbounded dash generation");
        check_segment(lines.front(), {0, 0, 0}, {1, 0, 0});
    }

    void check_event_spacing() {
        const glm::mat4 view(1.0f);
        const glm::vec2 viewport{200, 100};
        PointSpacing spacing(view, viewport, 10.0f);
        require(spacing.accept({0, 0, 0}), "First marker was dropped");
        require(!spacing.accept({0.06f, 0, 0}), "Overlapping markers were drawn");
        require(spacing.accept({0.12f, 0, 0}), "Hidden point moved the spacing origin");
        require(!spacing.accept({0.12f, 0.15f, 0}), "Wrong vertical pixel spacing");

        PointSpacing zoomed(view, viewport * 2.0f, 10.0f);
        require(
            zoomed.accept({0, 0, 0}) && zoomed.accept({0.06f, 0, 0}),
            "Increased screen distance did not reveal the second marker"
        );

        PointSpacing every(view, viewport, 0.0f);
        require(
            every.accept({0, 0, 0}) && every.accept({0, 0, 0}),
            "Zero spacing filtered repeated positions"
        );
        PointSpacing behind(glm::mat4(-1.0f), viewport, 10.0f);
        require(!behind.accept({0, 0, 0}), "A marker behind the camera was accepted");
    }
}

int main() {
    try {
        check_straight_line();
        check_bends();
        check_degenerate_inputs();
        check_event_spacing();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
