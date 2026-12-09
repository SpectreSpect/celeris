#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "a_star/voxnav_2d.h"
#include "autopilot/planar_occupancy_grid.h"
#include "autopilot/vehicle_geometry.h"
#include "benchmarks/planner/path_metrics.h"

namespace {
    using planning::PlanarCell;
    using planning::PlanarOccupancyGrid;
    using planning::Pose;

    const VehicleGeometry vehicle{
        .size = {1.0f, 2.75f, 2.5f},
        .rear_axle_from_rear = 0.6f,
        .front_axle_from_rear = 1.8f
    };

    void require(bool condition, const char* message) {
        if (!condition) {
            throw std::runtime_error(message);
        }
    }

    PlanarCell& cell(PlanarOccupancyGrid& map, int x, int z) {
        const auto row = static_cast<std::size_t>(z - map.lower.y);
        const auto column = static_cast<std::size_t>(x - map.lower.x);
        return map.cells.at(row * map.size.x + column);
    }

    PlanarOccupancyGrid open_map() {
        return {{-36, -36}, {72, 72}, 0.5, std::vector<PlanarCell>(72 * 72, PlanarCell::free)};
    }

    void check_projection() {
        constexpr planning::PlanarGridView view{
            .camera = {0.0f, 0.0f, 0.0f},
            .radius = 20.0f,
            .chunk_size = {16, 16, 16},
            .origin = {0.0, 0.0}
        };
        constexpr std::array spans{
            terrain::Pillar{0, 0, 1, 6}, // 3.0 metres over the base floor.
            terrain::Pillar{1, 0, 1, 0, true},
            terrain::Pillar{1, 0, 1, 6},
            terrain::Pillar{-1, 0, 2}
        };
        auto map = planning::project_planar_occupancy(spans, view, vehicle.size.y, 0.5);
        require(map.has_valid_layout(), "Projection produced an inconsistent array.");
        require(cell(map, 0, 0) == PlanarCell::free, "The vehicle fits below the first roof.");
        require(
            cell(map, 1, 0) == PlanarCell::occupied,
            "The same roof overlaps the body above the raised support."
        );
        require(cell(map, -1, 0) == PlanarCell::occupied, "The wall spans the body.");
        require(
            cell(map, map.lower.x, map.lower.y) == PlanarCell::unknown,
            "Unloaded columns must remain unknown."
        );
    }

    void check_route_and_reload() {
        constexpr Pose start{{-6.0, 0.25}, 0.0};
        constexpr Pose goal{{6.0, 0.25}, 0.0};
        planning::VoxNav2DPlanner planner(vehicle);
        auto map = open_map();
        planner.load(map);
        const auto forward = planner.plan(start, goal);
        require(forward.termination == SearchTermination::found, "Open route was not found.");
        const auto forward_metrics = planner_benchmark::measure_path(
            forward.path, start, goal, vehicle, {}, map.cell_size
        );
        require(
            forward_metrics.starts_at_requested_pose && forward_metrics.reaches_requested_pose &&
            forward_metrics.reverse_length_m == 0.0,
            "The straight shot must preserve the endpoint poses and move forward."
        );

        constexpr Pose reverse_goal{{4.5, 0.25}, 0.0};
        const auto reverse = planner.plan(goal, reverse_goal);
        require(reverse.termination == SearchTermination::found, "Open reverse route was not found.");
        const auto reverse_metrics = planner_benchmark::measure_path(
            reverse.path, goal, reverse_goal, vehicle, {}, map.cell_size
        );
        require(
            reverse_metrics.reaches_requested_pose && reverse_metrics.reverse_length_m > 1.49,
            "The sampled reverse route lost its driving direction."
        );

        for (int z = map.lower.y; z < map.lower.y + static_cast<int>(map.size.y); ++z) {
            cell(map, 0, z) = PlanarCell::occupied;
        }
        planner.load(map);
        const auto blocked = planner.plan(start, goal);
        require(
            blocked.path.empty() && blocked.termination == SearchTermination::no_reference,
            "Reloaded grid must reject a disconnected goal before the vehicle search."
        );
    }

    void check_thin_obstacle() {
        auto map = open_map();
        constexpr Pose start{{-7.5, 0.25}, 0.0};
        constexpr Pose goal{{7.5, 0.25}, 0.0};
        constexpr std::array obstacles{terrain::Pillar{0, 0, 4}};
        cell(map, 0, 0) = PlanarCell::occupied;
        planning::VoxNav2DPlanner planner(
            vehicle,
            {.collision_mode = planning::VoxNav2DCollisionMode::rectangular_body}
        );
        planner.load(map);
        const auto result = planner.plan(start, goal);
        require(result.termination == SearchTermination::found, "No route around the pillar.");
        const auto swept = planner_benchmark::measure_path(
            result.path, start, goal, vehicle, obstacles, map.cell_size
        );
        require(
            swept.collision_free && swept.reaches_requested_pose,
            "A shortcut through the pillar must be rejected."
        );
    }
}

int main() {
    try {
        check_projection();
        check_route_and_reload();
        check_thin_obstacle();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
