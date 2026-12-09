#include <array>
#include <cmath>
#include <iostream>
#include <numbers>
#include <stdexcept>
#include <vector>

#include "autopilot/vehicle_geometry.h"
#include "benchmarks/planner/volume_path_metrics.h"

namespace {
    using planner_benchmark::PathPoint;
    using planner_benchmark::Pose;
    using planner_benchmark::VolumePathPoint;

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

    void check_vertical_clearance() {
        constexpr Pose start{{-6.0, 0.25}, 0.0};
        constexpr Pose goal{{6.0, 0.25}, 0.0};
        constexpr std::array planar{PathPoint{start, 1}, PathPoint{goal, 1}};
        constexpr std::array roof{terrain::Pillar{0, 0, 1, 6}};
        constexpr double voxel_size = 0.5;
        const VehicleGeometry tall_vehicle{
            .name = "Tall test vehicle",
            .size = {2.0f, 2.75f, 4.0f},
            .rear_axle_from_rear = 1.0f
        };
        const auto flat = planner_benchmark::lift_path_to_support(planar, roof, voxel_size);
        const auto under_roof = planner_benchmark::measure_volume_path(
            flat, start, goal, tall_vehicle, roof, voxel_size
        );
        require(under_roof.collision_free, "A floating obstacle closed the flat passage.");
        require(under_roof.min_clearance_m.has_value(), "Expected an overhead clearance.");
        require(std::abs(*under_roof.min_clearance_m - 0.25) <= 0.0051, "Wrong overhead clearance.");

        std::vector<terrain::Pillar> raised;
        for (int x = -6; x <= 6; ++x) {
            for (int z = -2; z <= 2; ++z) {
                raised.push_back({x, z, 1, 0, true});
            }
        }
        const auto lifted = planner_benchmark::lift_path_to_support(planar, raised, voxel_size);
        const auto step_only = planner_benchmark::measure_volume_path(
            lifted, start, goal, tall_vehicle, raised, voxel_size
        );
        require(step_only.collision_free, "The supported one-voxel step was rejected.");
        require(step_only.length_m == 12.0, "Support lifting changed the flat route length.");

        raised.push_back(roof.front());
        const auto raised_under_roof = planner_benchmark::measure_volume_path(
            lifted, start, goal, tall_vehicle, raised, voxel_size
        );
        require(!raised_under_roof.collision_free, "The raised vehicle missed the roof.");
        require(raised_under_roof.min_clearance_m == 0.0, "A hit must report zero clearance.");

        bool rejected_bad_height = false;
        try {
            constexpr Pose middle{{0.25, 0.25}, 0.0};
            constexpr std::array ungrounded{
                VolumePathPoint{{start, 1}, 0.0},
                VolumePathPoint{{middle, 1}, 0.0},
                VolumePathPoint{{goal, 1}, 0.0}
            };
            static_cast<void>(planner_benchmark::measure_volume_path(
                ungrounded, start, goal, tall_vehicle, raised, voxel_size
            ));
        } catch (const std::invalid_argument&) {
            rejected_bad_height = true;
        }
        require(rejected_bad_height, "The invalid reported height was not diagnosed.");

        raised.back() = {7, 0, 1, 6};
        const auto just_after_step = planner_benchmark::measure_volume_path(
            lifted, start, goal, tall_vehicle, raised, voxel_size
        );
        require(
            !just_after_step.collision_free,
            "The nose reached the low roof while the rear axle was still on the platform."
        );

        raised.back() = {15, 0, 1, 6};
        const auto after_descent = planner_benchmark::measure_volume_path(
            lifted, start, goal, tall_vehicle, raised, voxel_size
        );
        require(after_descent.collision_free, "The vehicle had already descended before the roof.");
    }
}

int main() {
    try {
        check_swept_translation();
        check_swept_rotation();
        check_motion_and_goal_errors();
        check_heading_wrap();
        check_vertical_clearance();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
