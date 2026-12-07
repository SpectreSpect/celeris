#include "path_metrics.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <numeric>
#include <stdexcept>
#include <vector>

#include <glm/common.hpp>
#include <glm/geometric.hpp>

namespace planner_benchmark {
    namespace {
        constexpr double position_tolerance_m = 0.01;
        constexpr double heading_tolerance_rad = 0.01;
        constexpr double clearance_precision_m = 0.005;
        constexpr double contact_resolution_m = 0.001;
        constexpr double full_turn = 2.0 * std::numbers::pi_v<double>;

        bool finite(glm::dvec2 point) {
            return std::isfinite(point.x) && std::isfinite(point.y);
        }

        void check_pose(Pose pose) {
            if (!finite(pose.position) || !std::isfinite(pose.heading)) {
                throw std::invalid_argument("Benchmark poses need finite coordinates and yaw.");
            }
        }

        void check_path_point(const PathPoint& point) {
            check_pose(point.pose);
            if (point.direction != -1 && point.direction != 1) {
                throw std::invalid_argument("Benchmark path direction must be +1 or -1.");
            }
        }

        double distance(glm::dvec2 from, glm::dvec2 to) {
            const auto displacement = to - from;
            const double length = std::hypot(displacement.x, displacement.y);
            if (!std::isfinite(length)) {
                throw std::invalid_argument("Benchmark path distance is out of range.");
            }
            return length;
        }

        double angle_delta(double from, double to) {
            return std::remainder(
                std::remainder(to, full_turn) - std::remainder(from, full_turn),
                full_turn
            );
        }

        bool matches(Pose actual, Pose requested) {
            return distance(actual.position, requested.position) <= position_tolerance_m &&
                std::abs(angle_delta(actual.heading, requested.heading)) <= heading_tolerance_rad;
        }

        struct Body {
            glm::dvec2 half_extent;
            double center_from_axle;
            double corner_radius;
        };

        Body vehicle_body(const VehicleGeometry& vehicle) {
            const double width = vehicle.size.x;
            const double length = vehicle.size.z;
            const double rear = vehicle.rear_axle_from_rear;
            if (!std::isfinite(width) || width <= 0.0 ||
                !std::isfinite(length) || length <= 0.0 ||
                !std::isfinite(rear) || rear < 0.0 || rear > length) {
                throw std::invalid_argument("Benchmark vehicle needs a valid footprint.");
            }
            return {
                .half_extent = {length * 0.5, width * 0.5},
                .center_from_axle = length * 0.5 - rear,
                .corner_radius = std::hypot(std::max(rear, length - rear), width * 0.5)
            };
        }

        struct OrientedBody {
            glm::dvec2 center_from_axle;
            glm::dvec2 along;
            glm::dvec2 across;
            glm::dvec2 half_extent;

            glm::dvec2 to_local(glm::dvec2 offset) const {
                return {glm::dot(offset, along), glm::dot(offset, across)};
            }

            glm::dvec2 world_half_extent() const {
                return glm::abs(along) * half_extent.x + glm::abs(across) * half_extent.y;
            }

            std::array<glm::dvec2, 4> corner_offsets() const {
                const auto longitudinal = along * half_extent.x;
                const auto lateral = across * half_extent.y;
                return {
                    longitudinal + lateral,
                    longitudinal - lateral,
                    -longitudinal + lateral,
                    -longitudinal - lateral
                };
            }
        };

        OrientedBody orient_body(Pose pose, const Body& body) {
            const double heading = std::remainder(pose.heading, full_turn);
            const glm::dvec2 along(std::cos(heading), std::sin(heading));
            const glm::dvec2 across(-along.y, along.x);
            return {
                .center_from_axle = along * body.center_from_axle,
                .along = along,
                .across = across,
                .half_extent = body.half_extent
            };
        }

        double aabb_distance(glm::dvec2 center_offset, glm::dvec2 half_extent) {
            const auto gap = glm::max(glm::abs(center_offset) - half_extent, glm::dvec2(0.0));
            return std::hypot(gap.x, gap.y);
        }

        struct Motion {
            Pose start;
            Pose end;
            double yaw_change;
            double maximum_body_motion;

            Pose at(double fraction) const {
                return {
                    .position = {
                        std::lerp(start.position.x, end.position.x, fraction),
                        std::lerp(start.position.y, end.position.y, fraction)
                    },
                    .heading = start.heading + fraction * yaw_change
                };
            }
        };

        Motion interpolate(Pose from, Pose to, double distance_m, const Body& body) {
            from.heading = std::remainder(from.heading, full_turn);
            const auto turn = angle_delta(from.heading, to.heading);
            const auto maximum_body_motion = distance_m + body.corner_radius * std::abs(turn);
            if (!std::isfinite(maximum_body_motion)) {
                throw std::invalid_argument("Benchmark body displacement is out of range.");
            }
            return {from, to, turn, maximum_body_motion};
        }

        struct ClearanceSample {
            double fraction;
            double distance;
        };

        class Clearance {
        public:
            Clearance(
                Body body,
                std::span<const terrain::Pillar> obstacles,
                double voxel_size)
                :   m_body(body),
                    m_pillar_half(voxel_size * 0.5)
            {
                if (!std::isfinite(voxel_size) || m_pillar_half <= 0.0) {
                    throw std::invalid_argument("Benchmark needs a finite positive voxel size.");
                }
                m_obstacles.reserve(obstacles.size());
                for (const auto& pillar : obstacles) {
                    add_pillar(pillar, voxel_size);
                }
            }

            std::optional<double> minimum() const {
                if (m_obstacles.empty()) {
                    return std::nullopt;
                }
                return m_minimum;
            }

            double sample(Pose pose) {
                if (m_obstacles.empty()) {
                    return std::numeric_limits<double>::infinity();
                }

                const auto body = orient_body(pose, m_body);
                const auto body_corners = body.corner_offsets();
                const auto combined_half = body.world_half_extent() + m_pillar_half;
                const auto projection = m_pillar_half *
                    (std::abs(body.along.x) + std::abs(body.along.y));
                const auto body_frame_half = body.half_extent + projection;

                double best = std::numeric_limits<double>::infinity();
                for (const auto& pillar : m_obstacles) {
                    const auto offset = (pillar - pose.position) - body.center_from_axle;
                    const double aabb_gap = aabb_distance(offset, combined_half);
                    if (aabb_gap >= best) {
                        continue;
                    }

                    // The two world axes were checked by aabb_distance.
                    const auto projected = glm::abs(body.to_local(offset));
                    if (aabb_gap == 0.0 &&
                        projected.x <= body_frame_half.x && projected.y <= body_frame_half.y) {
                        best = 0.0;
                        break;
                    }
                    best = std::min(best, separated_distance(body, body_corners, offset));
                }

                if (!std::isfinite(best)) {
                    throw std::invalid_argument("Benchmark obstacle distance is out of range.");
                }
                m_minimum = std::min(m_minimum, best);
                return best;
            }

            bool sweep_is_clear(const Motion& motion, ClearanceSample from, ClearanceSample to) {
                if (m_obstacles.empty()) {
                    return true;
                }
                if (from.distance == 0.0 || to.distance == 0.0) {
                    return false;
                }

                const double motion_bound = motion.maximum_body_motion *
                    (to.fraction - from.fraction);
                // Distance can decrease by at most the body displacement from either end.
                const double lower_bound = 0.5 * from.distance +
                    0.5 * to.distance - 0.5 * motion_bound;
                if (lower_bound > 0.0 && lower_bound >= m_minimum - clearance_precision_m) {
                    return true;
                }

                const double midpoint = std::midpoint(from.fraction, to.fraction);
                if (motion_bound <= contact_resolution_m ||
                    midpoint == from.fraction || midpoint == to.fraction) {
                    m_minimum = 0.0;
                    return false;
                }

                const ClearanceSample middle{midpoint, sample(motion.at(midpoint))};
                return sweep_is_clear(motion, from, middle) &&
                    sweep_is_clear(motion, middle, to);
            }

        private:
            void add_pillar(const terrain::Pillar& pillar, double voxel_size) {
                if (pillar.height < 0) {
                    throw std::invalid_argument("Benchmark pillar height cannot be negative.");
                }
                if (pillar.height == 0) {
                    return;
                }

                const glm::dvec2 center(
                    (static_cast<double>(pillar.x) + 0.5) * voxel_size,
                    (static_cast<double>(pillar.z) + 0.5) * voxel_size
                );
                if (!finite(center - m_pillar_half) || !finite(center + m_pillar_half) ||
                    center.x + m_pillar_half == center.x || center.y + m_pillar_half == center.y) {
                    throw std::invalid_argument("Benchmark pillar cell is out of range.");
                }
                m_obstacles.push_back(center);
            }

            double separated_distance(
                const OrientedBody& body,
                const std::array<glm::dvec2, 4>& body_corners,
                glm::dvec2 pillar_offset) const
            {
                // For disjoint rectangles a closest pair can be chosen with a corner.
                double best = std::numeric_limits<double>::infinity();
                for (const auto& corner : body_corners) {
                    const auto distance = aabb_distance(
                        corner - pillar_offset,
                        glm::dvec2(m_pillar_half)
                    );
                    best = std::min(best, distance);
                }
                for (const double x : {-m_pillar_half, m_pillar_half}) {
                    for (const double z : {-m_pillar_half, m_pillar_half}) {
                        const auto offset = pillar_offset + glm::dvec2(x, z);
                        best = std::min(
                            best,
                            aabb_distance(body.to_local(offset), body.half_extent)
                        );
                    }
                }
                return best;
            }

            Body m_body;
            double m_pillar_half;
            std::vector<glm::dvec2> m_obstacles;
            double m_minimum = std::numeric_limits<double>::infinity();
        };
    }

    PathMetrics measure_path(
        std::span<const PathPoint> path,
        Pose start,
        Pose goal,
        const VehicleGeometry& vehicle,
        std::span<const terrain::Pillar> obstacles,
        double voxel_size)
    {
        if (path.empty()) {
            throw std::invalid_argument("Benchmark needs a nonempty path to measure.");
        }
        check_pose(start);
        check_pose(goal);
        for (const auto& point : path) {
            check_path_point(point);
        }

        const auto body = vehicle_body(vehicle);
        Clearance clearance(body, obstacles, voxel_size);
        double previous_clearance = clearance.sample(path.front().pose);
        int previous_direction = 0;
        PathMetrics metrics;
        metrics.collision_free = previous_clearance > 0.0;
        for (std::size_t i = 1; i < path.size(); ++i) {
            const auto& from = path[i - 1].pose;
            const auto& point = path[i];
            const double segment = distance(from.position, point.pose.position);
            if (segment > 0.0) {
                metrics.length_m += segment;
                if (point.direction < 0) {
                    metrics.reverse_length_m += segment;
                }
                if (previous_direction != 0 && previous_direction != point.direction) {
                    ++metrics.gear_changes;
                }
                previous_direction = point.direction;
            }
            if (metrics.collision_free) {
                const double end_clearance = clearance.sample(point.pose);
                metrics.collision_free = clearance.sweep_is_clear(
                    interpolate(from, point.pose, segment, body),
                    {0.0, previous_clearance},
                    {1.0, end_clearance}
                );
                previous_clearance = end_clearance;
            }
        }
        if (!std::isfinite(metrics.length_m)) {
            throw std::invalid_argument("Benchmark path length is out of range.");
        }

        metrics.min_clearance_m = clearance.minimum();
        metrics.goal_position_error_m = distance(path.back().pose.position, goal.position);
        const auto heading_error = angle_delta(path.back().pose.heading, goal.heading);
        metrics.goal_heading_error_rad = std::abs(heading_error);
        metrics.starts_at_requested_pose = matches(path.front().pose, start);
        metrics.reaches_requested_pose = metrics.goal_position_error_m <= position_tolerance_m &&
            metrics.goal_heading_error_rad <= heading_tolerance_rad;
        return metrics;
    }
}
