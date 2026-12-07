#include "smac_runner.h"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <numbers>
#include <optional>
#include <stdexcept>

#include <glm/geometric.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <nav2_smac_planner/a_star.hpp>

#include "preset_grid.h"

namespace planner_benchmark {
    namespace {
        using Clock = std::chrono::steady_clock;
        using SmacSearch = nav2_smac_planner::AStarAlgorithm<nav2_smac_planner::NodeHybrid>;

        using glm::ivec3;
        using glm::vec3;
        using std::fma;

        #include "../../shaders/voxel_grid/chunk_render_distance.inc"

        constexpr double cell_size = planner_test_scene::voxel_size;
        constexpr unsigned int heading_bins = 72;
        constexpr double full_turn = 2.0 * std::numbers::pi_v<double>;
        constexpr double bin_width = full_turn / heading_bins;
        constexpr double time_limit_s = 45.0;
        constexpr int approach_iterations = 1000;
        constexpr float distance_lookup_cells = 41.0f;
        constexpr bool allow_unknown = false;

        // An unknown chunk of padding keeps all explored cells away from the array edge.
        constexpr int origin_offset = static_cast<int>(preset_grid_radius / cell_size) +
            preset_grid_chunk_size.x;
        constexpr unsigned int map_size = 2 * origin_offset;
        constexpr double map_origin = -origin_offset * cell_size;
        constexpr double map_upper_edge = map_origin + map_size * cell_size;

        struct GridPose {
            unsigned int x;
            unsigned int y;
            unsigned int heading_bin;
        };

        bool has_loaded_floor(int voxel_x, int voxel_z) {
            const auto chunk_x = static_cast<int>(std::floor(
                static_cast<double>(voxel_x) / preset_grid_chunk_size.x
            ));
            const auto chunk_z = static_cast<int>(std::floor(
                static_cast<double>(voxel_z) / preset_grid_chunk_size.z
            ));
            const auto chunk_extent =
                glm::vec3(preset_grid_chunk_size) * planner_test_scene::voxel_size;
            const auto floor_chunk_center =
                chunk_center_metres({chunk_x, -1, chunk_z}, chunk_extent);
            return within_render_distance(floor_chunk_center, preset_grid_view, preset_grid_radius);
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
            const planner_test_scene::Pose& pose)
        {
            GridPose result{};
            if (!std::isfinite(pose.position.x) || !std::isfinite(pose.position.y) ||
                !std::isfinite(pose.heading) ||
                pose.position.x >= map_upper_edge || pose.position.y >= map_upper_edge ||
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
            m_search.setCollisionChecker(&m_collision_checker);
        }

        void load(const planner_test_scene::Scene& scene) {
            m_loaded = false;
            for (unsigned int y = 0; y < map_size; ++y) {
                for (unsigned int x = 0; x < map_size; ++x) {
                    const bool loaded = has_loaded_floor(
                        static_cast<int>(x) - origin_offset,
                        static_cast<int>(y) - origin_offset
                    );
                    m_map.setCost(
                        x, y, loaded ? nav2_costmap_2d::FREE_SPACE : nav2_costmap_2d::NO_INFORMATION
                    );
                }
            }

            for (const auto& pillar : scene.pillars) {
                place_pillar(pillar);
            }
            m_loaded = true;
        }

        SmacResult plan(
            const planner_test_scene::Pose& start,
            const planner_test_scene::Pose& goal)
        {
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

        void place_pillar(const terrain::Pillar& pillar) {
            if (pillar.height < 0) {
                throw std::invalid_argument("A Smac pillar must have a nonnegative height.");
            }
            if (pillar.height == 0) {
                return;
            }
            if (pillar.x < -origin_offset || pillar.x >= origin_offset ||
                pillar.z < -origin_offset || pillar.z >= origin_offset) {
                return;
            }

            const auto x = static_cast<unsigned int>(pillar.x + origin_offset);
            const auto y = static_cast<unsigned int>(pillar.z + origin_offset);
            if (m_map.getCost(x, y) != nav2_costmap_2d::NO_INFORMATION) {
                m_map.setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
            }
        }

        bool start_in_collision(const GridPose& start) {
            return m_collision_checker.inCollision(
                static_cast<float>(start.x),
                static_cast<float>(start.y),
                static_cast<float>(start.heading_bin),
                allow_unknown
            );
        }

        nav2_costmap_2d::Costmap2D m_map{
            map_size, map_size, cell_size, map_origin, map_origin, nav2_costmap_2d::NO_INFORMATION
        };
        nav2_smac_planner::GridCollisionChecker m_collision_checker;
        SmacSearch m_search;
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

    void SmacRunner::load(const planner_test_scene::Scene& scene) {
        m_impl->load(scene);
    }

    SmacResult SmacRunner::plan(
        const planner_test_scene::Pose& start,
        const planner_test_scene::Pose& goal)
    {
        return m_impl->plan(start, goal);
    }
}
