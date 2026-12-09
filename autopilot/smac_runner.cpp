#include "smac_runner.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <vector>

#include <glm/geometric.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_smac_planner/a_star.hpp>

#include "planner_test_scene.h"

namespace planning {
    namespace {
        using Clock = std::chrono::steady_clock;
        using SmacSearch = nav2_smac_planner::AStarAlgorithm<nav2_smac_planner::NodeHybrid>;

        using glm::ivec3;
        using glm::vec3;
        using std::fma;

        #include "../shaders/voxel_grid/chunk_render_distance.inc"

        constexpr double cell_size = planner_test_scene::voxel_size;
        constexpr unsigned int heading_bins = 72;
        constexpr double full_turn = 2.0 * std::numbers::pi_v<double>;
        constexpr double bin_width = full_turn / heading_bins;
        constexpr double time_limit_s = 45.0;
        constexpr int approach_iterations = 1000;
        constexpr float distance_lookup_cells = 41.0f;
        constexpr bool allow_unknown = false;

        struct GridPose {
            unsigned int x;
            unsigned int y;
            unsigned int heading_bin;
        };

        bool chunk_is_loaded(int voxel_x, int voxel_z, int chunk_y, const SmacGridView& view) {
            const auto chunk_x = static_cast<int>(std::floor(
                static_cast<double>(voxel_x) / view.chunk_size.x
            ));
            const auto chunk_z = static_cast<int>(std::floor(
                static_cast<double>(voxel_z) / view.chunk_size.z
            ));
            const auto chunk_extent =
                glm::vec3(view.chunk_size) * planner_test_scene::voxel_size;
            const auto center = chunk_center_metres({chunk_x, chunk_y, chunk_z}, chunk_extent);
            return within_render_distance(center, view.camera, view.radius);
        }

        geometry_msgs::msg::Point corner(double x, double y) {
            geometry_msgs::msg::Point point;
            point.x = x;
            point.y = y;
            return point;
        }

        nav2_costmap_2d::Footprint rear_axle_footprint(const VehicleGeometry& vehicle) {
            const double half_width = vehicle.size.x * 0.5;
            const double rear = -vehicle.rear_axle_from_rear;
            const double front = vehicle.size.z + rear;
            if (!std::isfinite(half_width) || half_width <= 0.0 ||
                !std::isfinite(rear) || rear > 0.0 ||
                !std::isfinite(front) || front <= 0.0) {
                throw std::invalid_argument("Smac needs valid vehicle dimensions and axle offset.");
            }
            return {
                corner(rear, -half_width),
                corner(front, -half_width),
                corner(front, half_width),
                corner(rear, half_width)
            };
        }

        nav2_smac_planner::SearchInfo search_settings(double minimum_turning_radius_m) {
            const auto radius_cells = static_cast<float>(minimum_turning_radius_m / cell_size);
            // Humble builds its shortest turning primitive from a sqrt(2)-cell chord.
            if (!std::isfinite(4.0f * radius_cells) ||
                radius_cells < std::numbers::sqrt2_v<double> / 2.0) {
                throw std::invalid_argument("Turning radius is out of range for Smac motion.");
            }
            return {
                .minimum_turning_radius = radius_cells,
                .non_straight_penalty = 1.2f,
                .change_penalty = 0.0f,
                .reverse_penalty = 2.0f,
                .cost_penalty = 2.0f,
                .retrospective_penalty = 0.015f,
                .rotation_penalty = 0.0f,
                .analytic_expansion_ratio = 3.5f,
                .analytic_expansion_max_length = 4.0f * radius_cells,
                .lattice_filepath = {},
                .cache_obstacle_heuristic = false,
                .allow_reverse_expansion = true
            };
        }

        std::optional<GridPose> grid_pose(
            const nav2_costmap_2d::Costmap2D& map,
            const Pose& pose)
        {
            GridPose result{};
            if (!std::isfinite(pose.position.x) || !std::isfinite(pose.position.y) ||
                !std::isfinite(pose.heading) ||
                pose.position.x >= map.getOriginX() + map.getSizeInCellsX() * cell_size ||
                pose.position.y >= map.getOriginY() + map.getSizeInCellsY() * cell_size ||
                !map.worldToMap(pose.position.x, pose.position.y, result.x, result.y) ||
                map.getCost(result.x, result.y) == nav2_costmap_2d::NO_INFORMATION) {
                return std::nullopt;
            }

            const double heading = std::remainder(pose.heading, full_turn);
            const auto nearest_bin = std::lround(heading / bin_width);
            result.heading_bin =
                static_cast<unsigned int>((nearest_bin + heading_bins) % heading_bins);
            return result;
        }

        int arriving_direction(const PathPoint& previous, const Pose& current) {
            const auto displacement = current.position - previous.pose.position;
            if (displacement == glm::dvec2(0.0)) {
                return previous.direction;
            }
            const auto heading_change =
                std::remainder(current.heading - previous.pose.heading, full_turn);
            const auto midpoint_heading = previous.pose.heading + heading_change * 0.5;
            const glm::dvec2 forward(std::cos(midpoint_heading), std::sin(midpoint_heading));
            return glm::dot(displacement, forward) < 0.0 ? -1 : 1;
        }

        std::vector<PathPoint> world_path(
            const SmacSearch::CoordinateVector& coordinates,
            const nav2_costmap_2d::Costmap2D& map)
        {
            std::vector<PathPoint> result;
            result.reserve(coordinates.size());
            for (auto node = coordinates.rbegin(); node != coordinates.rend(); ++node) {
                const Pose pose{
                    {
                        map.getOriginX() + (node->x + 0.5) * cell_size,
                        map.getOriginY() + (node->y + 0.5) * cell_size
                    },
                    node->theta
                };
                const auto direction = result.empty() ? 1 : arriving_direction(result.back(), pose);
                result.push_back({pose, direction});
            }
            return result;
        }
    }

    class SmacRunner::Impl {
    public:
        Impl(
            const VehicleGeometry& vehicle,
            double minimum_turning_radius_m,
            double goal_position_tolerance_m,
            int expansion_limit)
            :   m_collision_checker(&m_map, heading_bins, nullptr),
                m_search(
                    nav2_smac_planner::MotionModel::REEDS_SHEPP,
                    search_settings(minimum_turning_radius_m)
                ),
                m_vehicle_height(vehicle.size.y),
                m_tolerance_cells(static_cast<float>(goal_position_tolerance_m / cell_size)),
                m_expansion_limit(expansion_limit)
        {
            if (!std::isfinite(m_tolerance_cells) || m_tolerance_cells < 0.0f ||
                m_expansion_limit <= 0) {
                throw std::invalid_argument("Smac needs a valid tolerance and expansion limit.");
            }

            // A zero threshold checks the polygon at every pose on the non-inflated map.
            m_collision_checker.setFootprint(rear_axle_footprint(vehicle), false, 0.0);
            m_search.initialize(
                allow_unknown,
                m_expansion_limit,
                approach_iterations,
                time_limit_s,
                distance_lookup_cells,
                heading_bins
            );
        }

        void load(std::span<const terrain::Pillar> pillars, const SmacGridView& view) {
            m_loaded = false;
            // Pad the sphere with an unknown chunk so searches stay away from array edges.
            const glm::ivec2 padding = glm::ivec2(view.chunk_size.x, view.chunk_size.z) +
                static_cast<int>(std::ceil(view.radius / cell_size));
            const glm::ivec2 center{
                std::floor(view.camera.x / cell_size), std::floor(view.camera.z / cell_size)
            };
            const glm::ivec2 lower = center - padding;
            const glm::uvec2 size = glm::uvec2(padding * 2);
            m_map.resizeMap(size.x, size.y, cell_size, lower.x * cell_size, lower.y * cell_size);

            for (unsigned int y = 0; y < size.y; ++y) {
                for (unsigned int x = 0; x < size.x; ++x) {
                    const auto column = lower + glm::ivec2(x, y);
                    const bool loaded = chunk_is_loaded(column.x, column.y, -1, view);
                    m_map.setCost(
                        x, y, loaded ? nav2_costmap_2d::FREE_SPACE : nav2_costmap_2d::NO_INFORMATION
                    );
                }
            }

            std::vector<std::int64_t> support(static_cast<std::size_t>(size.x) * size.y);
            for (const auto& pillar : pillars) {
                if (pillar.height < 0 || pillar.base < 0) {
                    throw std::invalid_argument("Smac needs nonnegative span bases and heights.");
                }
                if (pillar.is_support && pillar.height > 0) {
                    const auto cell = map_cell(pillar, view, lower, size);
                    if (cell) {
                        auto& top = support[cell->y * size.x + cell->x];
                        top = std::max(top, pillar.top());
                    }
                }
            }
            for (const auto& pillar : pillars) {
                if (pillar.is_support || pillar.height == 0) {
                    continue;
                }
                const auto cell = map_cell(pillar, view, lower, size);
                if (!cell) {
                    continue;
                }
                const auto ground = support[cell->y * size.x + cell->x];
                if (pillar.top() >= ground &&
                    (pillar.base - ground) * cell_size <= m_vehicle_height) {
                    m_map.setCost(cell->x, cell->y, nav2_costmap_2d::LETHAL_OBSTACLE);
                }
            }
            m_loaded = true;
        }

        SmacResult plan(const Pose& start, const Pose& goal) {
            if (!m_loaded) {
                throw std::logic_error("Load a scene before requesting a Smac route.");
            }

            SmacResult result;
            const auto started = Clock::now();
            const auto start_pose = grid_pose(m_map, start);
            const auto goal_pose = grid_pose(m_map, goal);
            if (!start_pose || !goal_pose || start_in_collision(*start_pose)) {
                result.termination = SmacTermination::invalid_endpoints;
                result.error = "Smac start is blocked or an endpoint lies outside the loaded map.";
                result.plan_ms = elapsed_ms(started);
                return result;
            }

            SmacSearch::CoordinateVector raw_path;
            int iterations = 0;
            try {
                // Smac clears the previous graph here and resets its obstacle heuristic in setGoal.
                m_search.setCollisionChecker(&m_collision_checker);
                m_search.setStart(start_pose->x, start_pose->y, start_pose->heading_bin);
                m_search.setGoal(goal_pose->x, goal_pose->y, goal_pose->heading_bin);
                const bool found = m_search.createPath(raw_path, iterations, m_tolerance_cells);
                result.plan_ms = elapsed_ms(started);
                if (found) {
                    result.termination = SmacTermination::found;
                    result.path = world_path(raw_path, m_map);
                } else if (iterations >= m_expansion_limit) {
                    result.termination = SmacTermination::expansion_limit;
                } else {
                    // Humble returns the same false result on frontier exhaustion and timeout.
                    result.termination = SmacTermination::no_path;
                }
            } catch (const std::exception& error) {
                result.plan_ms = elapsed_ms(started);
                result.termination = SmacTermination::error;
                result.error = error.what();
            }
            result.expanded_states = static_cast<std::size_t>(iterations);
            return result;
        }

    private:
        static double elapsed_ms(Clock::time_point started) {
            return std::chrono::duration<double, std::milli>(Clock::now() - started).count();
        }

        std::optional<glm::uvec2> map_cell(
            const terrain::Pillar& pillar,
            const SmacGridView& view,
            glm::ivec2 lower,
            glm::uvec2 size) const
        {
            const auto x = static_cast<long double>(pillar.x) - view.origin.x / cell_size - lower.x;
            const auto y = static_cast<long double>(pillar.z) - view.origin.y / cell_size - lower.y;
            if (x < 0 || y < 0 || x >= size.x || y >= size.y) {
                return std::nullopt;
            }

            const glm::uvec2 cell(x, y);
            const auto column = lower + glm::ivec2(cell);
            if (m_map.getCost(cell.x, cell.y) == nav2_costmap_2d::NO_INFORMATION ||
                !chunk_is_loaded(column.x, column.y, 0, view)) {
                return std::nullopt;
            }
            return cell;
        }

        bool start_in_collision(const GridPose& start) {
            return m_collision_checker.inCollision(
                static_cast<float>(start.x),
                static_cast<float>(start.y),
                static_cast<float>(start.heading_bin),
                allow_unknown
            );
        }

        nav2_costmap_2d::Costmap2D m_map;
        nav2_smac_planner::GridCollisionChecker m_collision_checker;
        SmacSearch m_search;
        double m_vehicle_height;
        float m_tolerance_cells;
        int m_expansion_limit;
        bool m_loaded = false;
    };

    SmacRunner::SmacRunner(
        const VehicleGeometry& vehicle,
        double minimum_turning_radius_m,
        double goal_position_tolerance_m,
        int expansion_limit)
        :   m_impl(std::make_unique<Impl>(
                vehicle, minimum_turning_radius_m, goal_position_tolerance_m, expansion_limit
            ))
    {}

    SmacRunner::~SmacRunner() = default;

    void SmacRunner::load(std::span<const terrain::Pillar> pillars, const SmacGridView& view) {
        m_impl->load(pillars, view);
    }

    SmacResult SmacRunner::plan(const Pose& start, const Pose& goal) {
        return m_impl->plan(start, goal);
    }
}
