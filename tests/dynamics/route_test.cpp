#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

#include "autopilot/local_planner/route.h"

namespace {
    using celeris::local::Route;
    using planning::PathPoint;

    PathPoint point(double x, double z, int direction = 1) {
        return {{{x, z}, 0.0}, direction};
    }

    void require(bool condition, const char* message) {
        if (!condition) {
            throw std::runtime_error(message);
        }
    }

    void check_legs() {
        std::vector<PathPoint> path{
            point(0, 0, -1),
            point(3, 4),
            point(3, 4, -1),
            point(6, 8),
            point(3, 4, -1),
            point(3, 4),
            point(0, 0, -1),
            point(1, 0)
        };
        const Route route(path);
        path.clear();
        require(route.length() == 21 && route.leg_count() == 3, "Incorrect leg count or length");
        require(
            route.direction(0) == 1 && route.direction(1) == -1 && route.direction(2) == 1,
            "An edge did not take its arrival direction"
        );
        require(
            route.begin(0) == 0 && route.end(0) == 10 &&
            route.begin(1) == 10 && route.end(1) == 20 &&
            route.begin(2) == 20 && route.end(2) == 21,
            "Gear change at the wrong vertex"
        );
        require(route.position(10) == glm::dvec2(6, 8), "Cusp position changed");
        require(route.position(12.5) == glm::dvec2(4.5, 6), "Incorrect reverse interpolation");
        require(route.position(-1) == glm::dvec2(0, 0), "Negative s did not clamp to start");
        require(route.position(23) == glm::dvec2(1, 0), "Overshoot did not clamp to end");
        const auto reverse = route.project({3, 4}, route.begin(1), route.end(1));
        require(reverse.s == 15 && reverse.distance == 0, "Projected onto the overlapping leg");
    }

    void check_projection_windows() {
        const std::vector path{point(0, 0), point(10, 0), point(10, 10)};
        const Route route(path);
        const auto clipped = route.project({7, 4}, 2, 4);
        require(clipped.s == 4 && clipped.distance == 5, "Failed to clip inside a long edge");
        const auto lower = route.project({10, 1}, 13, 30);
        require(lower.s == 13 && lower.distance == 2, "Lower bound not respected");
        const auto single = route.project({10, 7}, 10, 10);
        require(single.s == 10 && single.distance == 7, "Empty-width interval at a corner");
        const auto tie = route.project({7, 3}, -10, 30);
        require(tie.s == 7 && tie.distance == 3, "Did not choose the first equal projection");
        const auto beyond = route.project({10, 0}, 21, 22);
        require(beyond.s == 20 && beyond.distance == 10, "Window past the finish");
    }

    void check_self_intersection() {
        const std::vector path{
            point(-3, -3),
            point(3, 3),
            point(3, 0),
            point(-3, 0)
        };
        const Route route(path);
        require(route.leg_count() == 1, "A crossing introduced a stop");
        const double first = std::sqrt(18.0);
        const double second = route.length() - 3;
        const auto tie = route.project({0, 0}, 0, route.length());
        require(std::abs(tie.s - first) < 1e-12, "Crossing tie jumped to the later visit");
        const auto early = route.project({-0.1, 0}, first - 1, first + 1);
        require(
            early.s < first && early.distance > 0.05,
            "A closer branch outside the progression window captured the first visit"
        );
        const auto late = route.project({0.1, 0.1}, second - 1, second + 1);
        require(
            std::abs(late.s - (second - 0.1)) < 1e-12 && std::abs(late.distance - 0.1) < 1e-12,
            "Returned to an earlier branch at the second visit"
        );
    }

    void reject_path(const std::vector<PathPoint>& path) {
        try {
            const Route route(path);
        } catch (const std::invalid_argument&) {
            return;
        }
        throw std::runtime_error("Invalid path accepted");
    }

    void check_invalid_inputs() {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        reject_path({});
        reject_path({point(0, 0), point(0, 0, -1)});
        reject_path({point(0, 0), point(2, 1, 0)});
        reject_path({point(0, nan), point(2, 1)});
        auto invalid = point(2, 1);
        invalid.pose.heading = nan;
        reject_path({point(0, 0), invalid});

        const std::vector path{point(0, 0), point(1, 0)};
        const Route route(path);
        try {
            (void)route.project({0, 0}, 1, 0);
            throw std::runtime_error("Reversed window accepted");
        } catch (const std::invalid_argument&) {}
        try {
            (void)route.position(nan);
            throw std::runtime_error("Non-finite coordinate accepted");
        } catch (const std::invalid_argument&) {}
    }
}

int main() {
    try {
        check_legs();
        check_projection_windows();
        check_self_intersection();
        check_invalid_inputs();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
