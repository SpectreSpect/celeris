#include <array>
#include <cmath>
#include <iostream>
#include <numbers>
#include <stdexcept>

#include "autopilot/vehicle_geometry.h"
#include "benchmarks/planner/path_metrics.h"

namespace {
    using planner_benchmark::PathPoint;
    using planner_benchmark::Pose;

    const VehicleGeometry vehicle{
        .size = {2.0f, 2.0f, 4.0f},
        .rear_axle_from_rear = 1.0f
    };

    void require(bool condition, const char* message) {
        if (!condition) {
            throw std::runtime_error(message);
        }
    }

    void check_swept_translation() {
        constexpr Pose start{{-4.0, 0.0}, 0.0};
        constexpr Pose goal{{4.0, 0.0}, 0.0};
        constexpr std::array path{PathPoint{start, 1}, PathPoint{goal, 1}};
        constexpr std::array blocking_wall{terrain::Pillar{0, 0, 3}};
        const auto blocked = planner_benchmark::measure_path(
            path, start, goal, vehicle, blocking_wall, 0.5
        );
        require(!blocked.collision_free, "A pillar between clear endpoint poses was missed.");
        require(blocked.min_clearance_m == 0.0, "A colliding route must have zero clearance.");

        constexpr std::array beside_route{terrain::Pillar{0, 5, 3}};
        const auto clear = planner_benchmark::measure_path(
            path, start, goal, vehicle, beside_route, 0.5
        );
        require(clear.collision_free, "A pillar alongside the route was counted as a collision.");
        require(clear.min_clearance_m.has_value(), "Clearance was not measured.");
        require(std::abs(*clear.min_clearance_m - 1.5) <= 0.0051, "Wrong body-to-pillar gap.");
    }

    void check_swept_rotation() {
        constexpr double angle = std::numbers::pi_v<double> / 4.0;
        constexpr Pose start{{0.0, 0.0}, -angle};
        constexpr Pose goal{{0.0, 0.0}, angle};
        constexpr std::array path{PathPoint{start, 1}, PathPoint{goal, 1}};
        constexpr std::array obstacles{terrain::Pillar{11, 0, 3}};
        const auto result = planner_benchmark::measure_path(
            path, start, goal, vehicle, obstacles, 0.25
        );
        require(result.length_m == 0.0, "An in-place rotation should have zero travel distance.");
        require(!result.collision_free, "A collision between clear headings was missed.");
    }

    void check_motion_and_goal_errors() {
        constexpr Pose start{{-4.0, 0.0}, 0.0};
        constexpr Pose turn{{4.0, 0.0}, 0.0};
        constexpr Pose end{{2.0, 0.0}, 0.0};
        constexpr Pose goal{{2.02, 0.0}, 0.04};
        constexpr std::array path{
            PathPoint{start, 1},
            PathPoint{turn, 1},
            PathPoint{turn, -1},
            PathPoint{end, -1}
        };
        const auto result = planner_benchmark::measure_path(path, start, goal, vehicle, {}, 0.5);
        require(result.length_m == 10.0, "Incorrect route length.");
        require(result.reverse_length_m == 2.0, "Incorrect length in reverse.");
        require(result.gear_changes == 1, "A duplicate pose counted as extra motion.");
        require(result.starts_at_requested_pose, "An exact starting pose was rejected.");
        require(!result.reaches_requested_pose, "A goal outside the pose tolerance was accepted.");
        require(
            std::abs(result.goal_position_error_m - 0.02) < 1e-10 &&
            std::abs(result.goal_heading_error_rad - 0.04) < 1e-10,
            "The goal errors were not stored in metres and radians."
        );
        require(result.collision_free, "The empty map should be free of collisions.");
        require(!result.min_clearance_m.has_value(), "The empty map has no finite clearance.");
    }

    void check_heading_wrap() {
        constexpr double pi = std::numbers::pi_v<double>;
        constexpr Pose sample{{1.0, 0.0}, pi - 0.002};
        constexpr Pose goal{{1.0, 0.0}, -pi + 0.002};
        constexpr std::array route{PathPoint{sample, 1}};
        const auto result = planner_benchmark::measure_path(route, sample, goal, vehicle, {}, 0.5);
        require(result.reaches_requested_pose, "The goal across the angle wrap was rejected.");
        require(std::abs(result.goal_heading_error_rad - 0.004) < 1e-10, "Wrong wrapped error.");
    }
}

int main() {
    try {
        check_swept_translation();
        check_swept_rotation();
        check_motion_and_goal_errors();
        check_heading_wrap();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
