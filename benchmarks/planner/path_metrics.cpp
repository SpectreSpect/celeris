#include "volume_path_metrics.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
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
            double start_height;
            double end_height;

            Pose at(double fraction) const {
                return {
                    .position = {
                        std::lerp(start.position.x, end.position.x, fraction),
                        std::lerp(start.position.y, end.position.y, fraction)
                    },
                    .heading = start.heading + fraction * yaw_change
                };
            }

            double height_at(double fraction) const {
                return std::lerp(start_height, end_height, fraction);
            }
        };

        Motion interpolate(
            Pose from,
            Pose to,
            double distance_m,
            const Body& body,
            double start_height = 0.0,
            double end_height = 0.0)
        {
            from.heading = std::remainder(from.heading, full_turn);
            const auto turn = angle_delta(from.heading, to.heading);
            const auto maximum_body_motion = std::hypot(distance_m, end_height - start_height) +
                body.corner_radius * std::abs(turn);
            if (!std::isfinite(maximum_body_motion)) {
                throw std::invalid_argument("Benchmark body displacement is out of range.");
            }
            return {from, to, turn, maximum_body_motion, start_height, end_height};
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
                double voxel_size,
                std::optional<double> body_height = std::nullopt)
                :   m_body(body),
                    m_pillar_half(voxel_size * 0.5),
                    m_body_height(body_height)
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

            double sample(Pose pose, double height = 0.0) {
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
                    const auto offset = (pillar.center - pose.position) - body.center_from_axle;
                    const double aabb_gap = aabb_distance(offset, combined_half);
                    const double vertical_gap = vertical_distance(pillar, height);
                    if (body_distance(aabb_gap, vertical_gap) >= best) {
                        continue;
                    }

                    // The two world axes were checked by aabb_distance.
                    const auto projected = glm::abs(body.to_local(offset));
                    if (aabb_gap == 0.0 &&
                        projected.x <= body_frame_half.x && projected.y <= body_frame_half.y) {
                        if (vertical_gap == 0.0) {
                            best = 0.0;
                            break;
                        }
                        best = vertical_gap;
                        continue;
                    }
                    const double horizontal_gap = separated_distance(body, body_corners, offset);
                    best = std::min(best, body_distance(horizontal_gap, vertical_gap));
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

                const ClearanceSample middle{
                    midpoint,
                    sample(motion.at(midpoint), motion.height_at(midpoint))
                };
                return sweep_is_clear(motion, from, middle) &&
                    sweep_is_clear(motion, middle, to);
            }

        private:
            struct Obstacle {
                glm::dvec2 center;
                double bottom;
                double top;
            };

            static double body_distance(double horizontal, double vertical) {
                return vertical == 0.0 ? horizontal : std::hypot(horizontal, vertical);
            }

            double vertical_distance(const Obstacle& obstacle, double height) const {
                if (!m_body_height) {
                    return 0.0;
                }
                return std::max({
                    0.0,
                    obstacle.bottom - (height + *m_body_height),
                    height - obstacle.top
                });
            }

            void add_pillar(const terrain::Pillar& pillar, double voxel_size) {
                if (pillar.height < 0) {
                    throw std::invalid_argument("Benchmark pillar height cannot be negative.");
                }
                if (pillar.height == 0 || (m_body_height && pillar.is_support)) {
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
                const double bottom = static_cast<double>(pillar.base) * voxel_size;
                const double top = static_cast<double>(pillar.top()) * voxel_size;
                if (m_body_height &&
                    (!std::isfinite(bottom) || !std::isfinite(top) || bottom >= top)) {
                    throw std::invalid_argument("Benchmark obstacle height is out of range.");
                }
                m_obstacles.push_back({center, bottom, top});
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
            std::optional<double> m_body_height;
            std::vector<Obstacle> m_obstacles;
            double m_minimum = std::numeric_limits<double>::infinity();
        };

        class GroundProfile {
        public:
            GroundProfile(std::span<const terrain::Pillar> columns, double voxel_size)
                : m_voxel_size(voxel_size)
            {
                if (!std::isfinite(voxel_size) || voxel_size <= 0.0) {
                    throw std::invalid_argument("Benchmark needs a finite positive voxel size.");
                }
                for (const auto& column : columns) {
                    if (column.base < 0 || column.height < 0) {
                        throw std::invalid_argument("Benchmark voxel spans must be above the floor.");
                    }
                    if (!column.is_support || column.height == 0) {
                        continue;
                    }
                    if (column.base != 0) {
                        throw std::invalid_argument("A support column must rise from the floor.");
                    }

                    const double height = static_cast<double>(column.top()) * voxel_size;
                    if (!std::isfinite(height)) {
                        throw std::invalid_argument("Benchmark support height is out of range.");
                    }
                    auto& stored_height = m_support[{column.x, column.z}];
                    stored_height = std::max(stored_height, height);
                    add_edges(m_x_edges, column.x);
                    add_edges(m_z_edges, column.z);
                }
                for (const auto& column : columns) {
                    if (!column.is_support && column.height > 0 &&
                        column.base * voxel_size < height_at(column.x, column.z)) {
                        throw std::invalid_argument("An obstacle overlaps declared support.");
                    }
                }
                sort_edges(m_x_edges);
                sort_edges(m_z_edges);
            }

            double height_at(glm::dvec2 position) const {
                return height_at(index_at(position.x), index_at(position.y));
            }

            std::vector<double> crossings(glm::dvec2 from, glm::dvec2 to) const {
                std::vector<double> fractions{0.0, 1.0};
                add_crossings(fractions, m_x_edges, from.x, to.x);
                add_crossings(fractions, m_z_edges, from.y, to.y);
                sort_edges(fractions);
                return fractions;
            }

            bool supports(glm::dvec2 position, double height) const {
                constexpr double tolerance_m = 0.01;
                if (!std::isfinite(height)) {
                    return false;
                }
                if (std::abs(height - height_at(position)) <= tolerance_m) {
                    return true;
                }

                // At a step, allow the reported pose to transition within one voxel.
                double lower = std::numeric_limits<double>::infinity();
                double upper = 0.0;
                const auto min_x = index_at(position.x - m_voxel_size);
                const auto max_x = index_at(position.x + m_voxel_size);
                const auto min_z = index_at(position.y - m_voxel_size);
                const auto max_z = index_at(position.y + m_voxel_size);
                for (auto z = min_z; ; ++z) {
                    for (auto x = min_x; ; ++x) {
                        const auto support = height_at(x, z);
                        lower = std::min(lower, support);
                        upper = std::max(upper, support);
                        if (x == max_x) {
                            break;
                        }
                    }
                    if (z == max_z) {
                        break;
                    }
                }
                return height >= lower - tolerance_m && height <= upper + tolerance_m;
            }

        private:
            std::int64_t index_at(double coordinate) const {
                const auto index = std::floor(coordinate / m_voxel_size);
                constexpr double limit = 0x1p63;
                if (!std::isfinite(index) || index < -limit || index >= limit) {
                    throw std::invalid_argument("Benchmark support coordinate is out of range.");
                }
                return static_cast<std::int64_t>(index);
            }

            double height_at(std::int64_t x, std::int64_t z) const {
                const auto entry = m_support.find({x, z});
                return entry == m_support.end() ? 0.0 : entry->second;
            }

            void add_edges(std::vector<double>& edges, std::int64_t index) const {
                const auto first = static_cast<double>(index) * m_voxel_size;
                const auto last = (static_cast<double>(index) + 1.0) * m_voxel_size;
                if (!std::isfinite(first) || !std::isfinite(last) || first == last) {
                    throw std::invalid_argument("Benchmark support cell is out of range.");
                }
                edges.push_back(first);
                edges.push_back(last);
            }

            static void sort_edges(std::vector<double>& edges) {
                std::ranges::sort(edges);
                const auto duplicates = std::ranges::unique(edges);
                edges.erase(duplicates.begin(), duplicates.end());
            }

            static void add_crossings(
                std::vector<double>& fractions,
                const std::vector<double>& edges,
                double from,
                double to)
            {
                const auto [low, high] = std::minmax(from, to);
                for (auto edge = std::upper_bound(edges.begin(), edges.end(), low);
                    edge != edges.end() && *edge < high; ++edge) {
                    const double fraction = (*edge - from) / (to - from);
                    if (fraction > 0.0 && fraction < 1.0) {
                        fractions.push_back(fraction);
                    }
                }
            }

            double m_voxel_size;
            std::map<std::pair<std::int64_t, std::int64_t>, double> m_support;
            std::vector<double> m_x_edges;
            std::vector<double> m_z_edges;
        };

        Pose interpolate_planar(Pose from, Pose to, double fraction) {
            return {
                .position = {
                    std::lerp(from.position.x, to.position.x, fraction),
                    std::lerp(from.position.y, to.position.y, fraction)
                },
                .heading = std::remainder(from.heading, full_turn) +
                    fraction * angle_delta(from.heading, to.heading)
            };
        }

        std::vector<VolumePathPoint> lift_path(
            std::span<const PathPoint> path,
            const GroundProfile& ground)
        {
            if (path.empty()) {
                throw std::invalid_argument("Benchmark needs a nonempty path to lift.");
            }
            check_path_point(path.front());
            std::vector<VolumePathPoint> lifted;
            lifted.reserve(path.size());
            lifted.push_back({path.front(), ground.height_at(path.front().pose.position)});
            for (std::size_t i = 1; i < path.size(); ++i) {
                const auto& from = path[i - 1].pose;
                const auto& to = path[i];
                check_path_point(to);

                const auto fractions = ground.crossings(from.position, to.pose.position);
                for (std::size_t j = 1; j < fractions.size(); ++j) {
                    const auto first = fractions[j - 1];
                    const auto last = fractions[j];
                    const auto middle = interpolate_planar(
                        from, to.pose, std::midpoint(first, last)
                    );
                    const double height = ground.height_at(middle.position);
                    if (height != lifted.back().height_m) {
                        const auto before_step = interpolate_planar(from, to.pose, first);
                        lifted.push_back({{before_step, to.direction}, height});
                    }
                    lifted.push_back({{interpolate_planar(from, to.pose, last), to.direction},
                        height});
                }
            }
            return lifted;
        }

        void verify_support(
            std::span<const VolumePathPoint> path,
            const GroundProfile& ground,
            double step_limit)
        {
            constexpr double tolerance_m = 0.01;
            for (std::size_t i = 0; i < path.size(); ++i) {
                const auto& current = path[i];
                if (!ground.supports(current.planar.pose.position, current.height_m)) {
                    throw std::invalid_argument("The route reports a height without nearby support.");
                }
                if (i == 0) {
                    continue;
                }
                const auto& previous = path[i - 1];
                if (std::abs(current.height_m - previous.height_m) > step_limit + tolerance_m) {
                    throw std::invalid_argument("The route jumps more than one voxel in height.");
                }
                const auto fractions = ground.crossings(
                    previous.planar.pose.position,
                    current.planar.pose.position
                );
                for (std::size_t j = 1; j < fractions.size(); ++j) {
                    const auto middle = std::midpoint(fractions[j - 1], fractions[j]);
                    const auto pose = interpolate_planar(
                        previous.planar.pose, current.planar.pose, middle
                    );
                    const double height = std::lerp(previous.height_m, current.height_m, middle);
                    if (!ground.supports(pose.position, height)) {
                        throw std::invalid_argument("The route crosses incorrectly reported support.");
                    }
                }
            }
        }

        bool volume_sweep_is_clear(
            std::span<const VolumePathPoint> path,
            const Body& body,
            Clearance& clearance)
        {
            double previous_clearance = clearance.sample(
                path.front().planar.pose, path.front().height_m
            );
            if (previous_clearance == 0.0) {
                return false;
            }
            for (std::size_t i = 1; i < path.size(); ++i) {
                const auto& from = path[i - 1];
                const auto& to = path[i];
                const double segment = distance(from.planar.pose.position, to.planar.pose.position);
                const double end_clearance = clearance.sample(to.planar.pose, to.height_m);
                const auto motion = interpolate(
                    from.planar.pose, to.planar.pose, segment, body, from.height_m, to.height_m
                );
                const bool clear = clearance.sweep_is_clear(
                    motion,
                    {0.0, previous_clearance},
                    {1.0, end_clearance}
                );
                if (!clear) {
                    return false;
                }
                previous_clearance = end_clearance;
            }
            return true;
        }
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

    std::vector<VolumePathPoint> lift_path_to_support(
        std::span<const PathPoint> path,
        std::span<const terrain::Pillar> columns,
        double voxel_size)
    {
        return lift_path(path, GroundProfile(columns, voxel_size));
    }

    PathMetrics measure_volume_path(
        std::span<const VolumePathPoint> path,
        Pose start,
        Pose goal,
        const VehicleGeometry& vehicle,
        std::span<const terrain::Pillar> columns,
        double voxel_size)
    {
        if (!std::isfinite(vehicle.size.y) || vehicle.size.y <= 0.0f) {
            throw std::invalid_argument("Benchmark vehicle needs a finite positive height.");
        }

        std::vector<PathPoint> planar;
        planar.reserve(path.size());
        for (const auto& point : path) {
            planar.push_back(point.planar);
        }
        auto metrics = measure_path(planar, start, goal, vehicle, {}, voxel_size);
        const GroundProfile ground(columns, voxel_size);
        const auto lifted = lift_path(planar, ground);
        verify_support(path, ground, voxel_size);
        verify_support(lifted, ground, voxel_size);

        const auto body = vehicle_body(vehicle);
        Clearance clearance(body, columns, voxel_size, vehicle.size.y);
        metrics.collision_free = volume_sweep_is_clear(path, body, clearance) &&
            volume_sweep_is_clear(lifted, body, clearance);
        metrics.min_clearance_m = clearance.minimum();
        return metrics;
    }
}
