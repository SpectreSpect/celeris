#include "voxnav_2d.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <span>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

#include <glm/common.hpp>
#include <glm/geometric.hpp>

#include "../autopilot/planar_occupancy_grid.h"
#include "../autopilot/vehicle_geometry.h"
#include "reeds_shepp.h"

namespace planning {
    namespace {
        using Clock = std::chrono::steady_clock;
        using CellId = std::uint32_t;
        using NodeId = std::uint32_t;
        constexpr auto no_parent = std::numeric_limits<NodeId>::max();
        constexpr auto full_turn = 2.0f * std::numbers::pi_v<float>;
        constexpr auto position_bin = 0.5f;
        constexpr auto grid_heuristic_weight = 1.01f;
        constexpr auto diagonal_distance = std::numbers::sqrt2_v<float>;
        constexpr auto waypoint_reach = 2.0f;
        constexpr auto goal_approach = 5.0f;
        constexpr auto max_forward_expansions = 256;

        double elapsed_ms(Clock::time_point started) {
            return std::chrono::duration<double, std::milli>(Clock::now() - started).count();
        }

        int sign(float value) {
            return (value > 0.0f) - (value < 0.0f);
        }

        struct Heading {
            float angle = 0.0f;
            glm::vec2 forward{1.0f, 0.0f};

            static Heading from(float angle) {
                return {angle, {std::cos(angle), std::sin(angle)}};
            }

            glm::vec2 rotate(glm::vec2 offset) const {
                return forward * offset.x + glm::vec2(-forward.y, forward.x) * offset.y;
            }
        };

        struct PlanarPose {
            glm::vec2 position;
            Heading heading;
        };

        NonholonomicPos analytic_pose(const PlanarPose& pose, int direction = 1) {
            return {
                .pos = {pose.position.x, 0.0f, pose.position.y},
                .theta = pose.heading.angle,
                .dir = static_cast<float>(direction)
            };
        }

        PlanarPose sampled_pose(const NonholonomicPos& sample) {
            return {{sample.pos.x, sample.pos.z}, Heading::from(sample.theta)};
        }

        bool near_pose(
            const PlanarPose& pose,
            const PlanarPose& target,
            double position_tolerance,
            double heading_tolerance)
        {
            const auto displacement = pose.position - target.position;
            const auto turn = std::remainder(pose.heading.angle - target.heading.angle, full_turn);
            const auto distance_squared = glm::dot(displacement, displacement);
            return distance_squared <= position_tolerance * position_tolerance &&
                std::abs(turn) <= heading_tolerance;
        }

        class DenseMap {
        public:
            DenseMap() = default;

            DenseMap(const PlanarOccupancyGrid& map, double half_width)
                :   m_origin(glm::dvec2(map.lower) * map.cell_size),
                    m_resolution(static_cast<float>(map.cell_size))
            {
                const auto max_extent = static_cast<unsigned>(std::numeric_limits<int>::max() - 2);
                if (map.size.x == 0 || map.size.x > max_extent ||
                    map.size.y == 0 || map.size.y > max_extent ||
                    !std::isfinite(m_resolution) || m_resolution <= 0.0f ||
                    !std::isfinite(1.0f / m_resolution)) {
                    throw std::invalid_argument("VoxNav2D needs finite bounds and resolution.");
                }
                m_size = glm::ivec2(map.size);
                const auto cell_count = static_cast<std::uint64_t>(m_size.x) * m_size.y;
                if (cell_count != map.cells.size() || cell_count >= no_parent ||
                    static_cast<double>(std::max(m_size.x, m_size.y)) * m_resolution /
                        position_bin >= max_extent) {
                    throw std::invalid_argument("VoxNav2D map size and cell array do not agree.");
                }
                const auto inflation = std::ceil(half_width / m_resolution);
                if (inflation >= max_extent) {
                    throw std::invalid_argument("VoxNav2D footprint exceeds the grid scale.");
                }
                m_inverse_resolution = 1.0f / m_resolution;
                m_inflation = static_cast<int>(inflation);
                m_raw.resize(cell_count);
                m_inflated.resize(cell_count);
                build_masks(map.cells);
            }

            [[nodiscard]]
            float resolution() const {
                return m_resolution;
            }

            [[nodiscard]]
            float inflation_metres() const {
                return m_resolution * m_inflation;
            }

            [[nodiscard]]
            std::size_t count() const {
                return m_raw.size();
            }

            [[nodiscard]]
            bool contains(glm::ivec2 cell) const {
                return static_cast<unsigned>(cell.x) < static_cast<unsigned>(m_size.x) &&
                    static_cast<unsigned>(cell.y) < static_cast<unsigned>(m_size.y);
            }

            [[nodiscard]]
            CellId id(glm::ivec2 cell) const {
                return static_cast<CellId>(cell.y) * static_cast<CellId>(m_size.x) + cell.x;
            }

            [[nodiscard]]
            glm::ivec2 cell(CellId id) const {
                const auto width = static_cast<CellId>(m_size.x);
                return {id % width, id / width};
            }

            [[nodiscard]]
            glm::vec2 to_cells(glm::vec2 local_metres) const {
                return local_metres * m_inverse_resolution;
            }

            [[nodiscard]]
            glm::vec2 centre(CellId id) const {
                return (glm::vec2(cell(id)) + 0.5f) * m_resolution;
            }

            [[nodiscard]]
            glm::dvec2 world(glm::vec2 local_metres) const {
                return glm::dvec2(local_metres) + m_origin;
            }

            [[nodiscard]]
            bool local_pose(const Pose& pose, PlanarPose& out) const {
                const auto position = pose.position - m_origin;
                const auto limit = glm::dvec2(m_size) * static_cast<double>(m_resolution);
                if (!std::isfinite(pose.heading) ||
                    !(position.x >= 0.0 && position.x < limit.x &&
                      position.y >= 0.0 && position.y < limit.y)) {
                    return false;
                }
                out = {
                    glm::vec2(position),
                    Heading::from(static_cast<float>(
                        std::remainder(pose.heading, 2.0 * std::numbers::pi_v<double>)
                    ))
                };
                return true;
            }

            [[nodiscard]]
            bool clear(glm::ivec2 cell, bool inflated) const {
                const auto& mask = inflated ? m_inflated : m_raw;
                return contains(cell) && mask[id(cell)] == 0;
            }

            [[nodiscard]]
            bool rectangle_is_empty(glm::ivec2 first, glm::ivec2 last) const {
                if (!contains(first) || !contains(last)) {
                    return false;
                }
                const auto right = last.x + 1;
                const auto bottom = last.y + 1;
                return prefix(right, bottom) - prefix(first.x, bottom) ==
                    prefix(right, first.y) - prefix(first.x, first.y);
            }

            [[nodiscard]]
            bool line_is_clear(glm::vec2 from, glm::vec2 to, bool inflated) const {
                auto cell = glm::ivec2(glm::floor(from));
                const auto target = glm::ivec2(glm::floor(to));
                if (!clear(cell, inflated)) {
                    return false;
                }
                if (cell == target) {
                    return true;
                }

                const auto delta = to - from;
                const glm::ivec2 step{sign(delta.x), sign(delta.y)};
                const auto inf = std::numeric_limits<float>::infinity();
                const glm::vec2 stride_t{
                    step.x == 0 ? inf : 1.0f / std::abs(delta.x),
                    step.y == 0 ? inf : 1.0f / std::abs(delta.y)
                };
                glm::vec2 next_t{
                    step.x == 0 ? inf : (cell.x + (step.x > 0) - from.x) / delta.x,
                    step.y == 0 ? inf : (cell.y + (step.y > 0) - from.y) / delta.y
                };
                while (cell != target) {
                    if (cell.y == target.y || (cell.x != target.x && next_t.x < next_t.y)) {
                        cell.x += step.x;
                        next_t.x += stride_t.x;
                    } else if (cell.x == target.x || next_t.y < next_t.x) {
                        cell.y += step.y;
                        next_t.y += stride_t.y;
                    } else {
                        if (!clear({cell.x + step.x, cell.y}, inflated) ||
                            !clear({cell.x, cell.y + step.y}, inflated)) {
                            return false;
                        }
                        cell += step;
                        next_t += stride_t;
                    }
                    if (!clear(cell, inflated)) {
                        return false;
                    }
                }
                return true;
            }

            [[nodiscard]]
            bool shortcut_is_clear(
                CellId from,
                CellId to,
                bool inflated,
                bool diagonal_moves) const
            {
                auto current = cell(from);
                const auto target = cell(to);
                const auto delta = target - current;
                const auto width = std::abs(delta.x);
                const auto height = std::abs(delta.y);
                const glm::ivec2 step{
                    sign(static_cast<float>(delta.x)), sign(static_cast<float>(delta.y))
                };
                int x = 0;
                int y = 0;
                if (!clear(current, inflated)) {
                    return false;
                }
                while (x < width || y < height) {
                    const auto cross_x = (2 * static_cast<std::int64_t>(x) + 1) * height;
                    const auto cross_y = (2 * static_cast<std::int64_t>(y) + 1) * width;
                    if (y == height || (x < width && cross_x < cross_y)) {
                        current.x += step.x;
                        ++x;
                    } else if (x == width || cross_y < cross_x) {
                        current.y += step.y;
                        ++y;
                    } else {
                        const bool x_clear = clear({current.x + step.x, current.y}, inflated);
                        const bool y_clear = clear({current.x, current.y + step.y}, inflated);
                        if (!(x_clear || y_clear) || (diagonal_moves && !(x_clear && y_clear))) {
                            return false;
                        }
                        current += step;
                        ++x;
                        ++y;
                    }
                    if (!clear(current, inflated)) {
                        return false;
                    }
                }
                return true;
            }

        private:
            [[nodiscard]]
            std::uint32_t prefix(int x, int y) const {
                return m_prefix[static_cast<std::size_t>(y) * (m_size.x + 1) + x];
            }

            void build_masks(std::span<const PlanarCell> cells) {
                const auto stride = static_cast<std::size_t>(m_size.x) + 1;
                m_prefix.resize(stride * (static_cast<std::size_t>(m_size.y) + 1));
                for (int y = 0; y < m_size.y; ++y) {
                    std::uint32_t row_sum = 0;
                    for (int x = 0; x < m_size.x; ++x) {
                        const auto i = id({x, y});
                        m_raw[i] = cells[i] != PlanarCell::free;
                        row_sum += m_raw[i];
                        m_prefix[(y + 1) * stride + x + 1] = prefix(x + 1, y) + row_sum;
                    }
                }
                const glm::ivec2 inset(std::min(m_inflation, std::max(m_size.x, m_size.y)));
                for (int y = 0; y < m_size.y; ++y) {
                    for (int x = 0; x < m_size.x; ++x) {
                        const glm::ivec2 center(x, y);
                        const auto available = m_size - 1 - center;
                        m_inflated[id(center)] =
                            glm::any(glm::greaterThan(inset, center)) ||
                            glm::any(glm::greaterThan(inset, available)) ||
                            !rectangle_is_empty(center - inset, center + inset);
                    }
                }
            }

            glm::ivec2 m_size{0, 0};
            glm::dvec2 m_origin{0.0, 0.0};
            float m_resolution = 0.0f;
            float m_inverse_resolution = 0.0f;
            int m_inflation = 0;
            std::vector<std::uint8_t> m_raw;
            std::vector<std::uint8_t> m_inflated;
            std::vector<std::uint32_t> m_prefix;
        };

        struct GridNode {
            float cost = std::numeric_limits<float>::infinity();
            CellId parent = no_parent;
            bool closed = false;
        };

        struct GridCandidate {
            CellId cell;
            float cost;
            float rank;

            bool operator<(const GridCandidate& other) const {
                if (rank != other.rank) {
                    return rank > other.rank;
                }
                return cost < other.cost;
            }
        };

        struct PrimitiveSample {
            glm::vec2 offset;
            Heading rotation;
        };

        struct Primitive {
            int direction;
            std::vector<PrimitiveSample> samples;
            float cost;
        };

        Primitive primitive(
            int steer,
            int direction,
            float radius,
            float length,
            int sample_count)
        {
            Primitive result{direction, {}, 0.0f};
            result.samples.reserve(sample_count);
            const auto step = length / sample_count * direction;
            const auto signed_radius = -steer * radius;
            for (int i = 1; i <= sample_count; ++i) {
                const auto distance = step * i;
                if (steer == 0) {
                    result.samples.push_back({{distance, 0.0f}, {}});
                } else {
                    const auto angle = distance / signed_radius;
                    const auto rotation = Heading::from(angle);
                    const auto offset = signed_radius *
                        glm::vec2(rotation.forward.y, 1.0f - rotation.forward.x);
                    result.samples.push_back({offset, rotation});
                }
                if (i > 1) {
                    result.cost += glm::distance(
                        result.samples[i - 1].offset,
                        result.samples[i - 2].offset
                    );
                }
            }
            return result;
        }

        PlanarPose integrate(const PlanarPose& origin, const PrimitiveSample& sample) {
            return {
                origin.position + origin.heading.rotate(sample.offset),
                {
                    origin.heading.angle + sample.rotation.angle,
                    origin.heading.rotate(sample.rotation.forward)
                }
            };
        }

        struct Guide {
            std::vector<PlanarPose> points;
            std::vector<float> remaining;
        };

        struct PoseKey {
            glm::ivec2 position;
            unsigned heading;
            std::uint64_t history;

            bool operator==(const PoseKey&) const = default;
        };

        struct PoseKeyHash {
            std::size_t operator()(const PoseKey& value) const noexcept {
                const auto x = static_cast<std::uint64_t>(value.position.x);
                const auto y = static_cast<std::uint64_t>(value.position.y);
                return x * 0x9e3779b185ebca87ULL ^ y * 0xc2b2ae3d27d4eb4fULL ^
                    value.heading * 0x165667b19e3779f9ULL ^ value.history * 0x85ebca77c2b2ae63ULL;
            }
        };

        struct MotionNode {
            PlanarPose pose;
            PoseKey key;
            NodeId parent;
            float cost;
            int primitive_id;
            std::size_t guide;
            bool closed = false;
        };

        struct MotionCandidate {
            NodeId node;
            float rank;

            bool operator<(const MotionCandidate& other) const {
                return rank > other.rank;
            }
        };

        struct RankedShot {
            std::size_t index;
            float cost;

            bool operator<(const RankedShot& other) const {
                return cost < other.cost;
            }
        };
    }

    class VoxNav2DPlanner::Impl {
    public:
        Impl(const VehicleGeometry& vehicle, VoxNav2DConfig config)
            :   m_config(config),
                m_half_width(vehicle.size.x * 0.5f),
                m_half_length(vehicle.size.z * 0.5f),
                m_rear_axle(vehicle.rear_axle_from_rear)
        {
            const auto wheelbase = vehicle.front_axle_from_rear - m_rear_axle;
            if (!(m_half_width > 0.0f && std::isfinite(m_half_width)) ||
                !(m_half_length > 0.0f && std::isfinite(m_half_length)) ||
                !(m_rear_axle >= 0.0f && m_rear_axle < 2.0f * m_half_length) ||
                !(wheelbase > 0.0f && std::isfinite(wheelbase)) ||
                !(config.max_steer > 0.0 && config.max_steer < std::numbers::pi_v<float> / 2.0f) ||
                config.expansion_limit <= 0 || config.heading_bins <= 0 ||
                config.integration_steps < 2 || config.footprint_samples < 2 ||
                config.guide_window < 2 || !(config.primitive_length > 0.0) ||
                !std::isfinite(static_cast<float>(config.primitive_length)) ||
                !(config.goal_position_tolerance >= 0.0 &&
                  std::isfinite(config.goal_position_tolerance)) ||
                !(config.goal_heading_tolerance >= 0.0 &&
                  std::isfinite(config.goal_heading_tolerance))) {
                throw std::invalid_argument("VoxNav2D needs valid vehicle and search parameters.");
            }
            m_turning_radius = wheelbase / std::tan(static_cast<float>(config.max_steer));
            if (!std::isfinite(m_turning_radius) || m_turning_radius <= 0.0f) {
                throw std::invalid_argument("VoxNav2D turning radius is out of range.");
            }
            m_body_radius = std::hypot(
                std::max(m_rear_axle, 2.0f * m_half_length - m_rear_axle),
                m_half_width
            );
            m_primitives.reserve(6);
            for (int direction : {-1, 1}) {
                for (int steer : {-1, 0, 1}) {
                    m_primitives.push_back(primitive(
                        steer, direction, m_turning_radius,
                        static_cast<float>(config.primitive_length), config.integration_steps
                    ));
                }
            }
        }

        void load(const PlanarOccupancyGrid& map) {
            auto prepared = DenseMap(map, m_half_width);
            auto first = std::min(prepared.inflation_metres(), m_half_length);
            float step = 2.0f * (m_half_length - first) / (m_config.footprint_samples - 1);
            std::vector<float> offsets(m_config.footprint_samples);
            for (std::size_t i = 0; i < offsets.size(); ++i) {
                offsets[i] = first + step * i - m_rear_axle;
            }
            m_sample_offsets = std::move(offsets);
            m_map = std::move(prepared);
        }

        VoxNav2DResult plan(const Pose& start, const Pose& goal, const VoxNav2DOptions& options) {
            if (m_map.count() == 0) {
                throw std::logic_error("Load a map before requesting a VoxNav2D route.");
            }

            auto started = Clock::now();
            VoxNav2DResult result;
            PlanarPose source;
            PlanarPose target;
            if (!m_map.local_pose(start, source) || !m_map.local_pose(goal, target) ||
                !pose_is_clear(source) || (options.require_exact_goal && !pose_is_clear(target))) {
                result.termination = SearchTermination::invalid_endpoints;
                result.initialize_ms = elapsed_ms(started);
                result.plan_ms = result.initialize_ms;
                return result;
            }

            auto phase = Clock::now();
            const auto start_cell = glm::ivec2(glm::floor(m_map.to_cells(source.position)));
            const auto goal_cell = glm::ivec2(glm::floor(m_map.to_cells(target.position)));
            const bool inflated = m_config.collision_mode == VoxNav2DCollisionMode::inflated_map;
            bool inflated_guide = inflated || options.use_reference_clearance;
            auto plain = grid_search(
                start_cell, goal_cell, inflated_guide, result.grid_expanded_states
            );
            if (plain.empty() && !inflated && inflated_guide) {
                inflated_guide = false;
                plain = grid_search(start_cell, goal_cell, false, result.grid_expanded_states);
            }
            result.plain_astar_ms = elapsed_ms(phase);
            result.plain_astar_points = plain.size();
            if (plain.empty() && !options.require_exact_goal) {
                result.termination = SearchTermination::no_reference;
                result.initialize_ms = elapsed_ms(started);
                result.plan_ms = result.initialize_ms;
                return result;
            }

            if (options.reference_mode == ReferencePathMode::unimpended) {
                phase = Clock::now();
                plain = compress(plain, inflated_guide);
                result.unimpended_path_ms = elapsed_ms(phase);
            } else if (options.reference_mode == ReferencePathMode::none) {
                plain.clear();
            }
            const auto guide = prepare_guide(plain, source.heading, target.heading);
            result.initialize_ms = elapsed_ms(started);

            phase = Clock::now();
            bool forward_only = options.direction_policy == MotionDirectionPolicy::prefer_forward &&
                m_config.expansion_limit > 1;
            const auto limit = forward_only
                ? std::min(max_forward_expansions, m_config.expansion_limit - 1)
                : m_config.expansion_limit;
            run_search(source, target, guide, options, forward_only, limit, result);
            if (forward_only && result.termination != SearchTermination::found) {
                const auto remaining = m_config.expansion_limit -
                    static_cast<int>(result.expanded_states);
                run_search(source, target, guide, options, false, remaining, result);
            }
            result.nonholonomic_astar_ms = elapsed_ms(phase);
            result.plan_ms = elapsed_ms(started);
            result.guide.reserve(guide.points.size());
            for (const auto& point : guide.points) {
                result.guide.push_back(m_map.world(point.position));
            }
            return result;
        }

    private:
        bool footprint_is_clear(const PlanarPose& pose) const {
            auto previous = m_map.to_cells(
                pose.position + pose.heading.forward * m_sample_offsets.front()
            );
            for (std::size_t i = 1; i < m_sample_offsets.size(); ++i) {
                const auto current = m_map.to_cells(
                    pose.position + pose.heading.forward * m_sample_offsets[i]
                );
                if (!m_map.line_is_clear(previous, current, true)) {
                    return false;
                }
                previous = current;
            }
            return true;
        }

        bool rectangle_is_clear(const PlanarPose& pose, float padding = 0.0f) const {
            const auto forward = pose.heading.forward;
            const glm::vec2 lateral(-forward.y, forward.x);
            const auto absolute_forward = glm::abs(forward);
            const auto absolute_lateral = glm::abs(lateral);
            const auto center = m_map.to_cells(
                pose.position + forward * (m_half_length - m_rear_axle)
            );
            const auto half = m_map.to_cells({
                m_half_length + padding, m_half_width + padding
            });
            const auto extent = absolute_forward * half.x + absolute_lateral * half.y;
            const auto first = glm::ivec2(glm::ceil(center - extent)) - 1;
            const auto last = glm::ivec2(glm::floor(center + extent));
            if (!m_map.contains(first) || !m_map.contains(last)) {
                return false;
            }
            if (m_map.rectangle_is_empty(first, last)) {
                return true;
            }
            const glm::vec2 half_cell(0.5f);
            const auto forward_limit = half.x + glm::dot(half_cell, absolute_forward);
            const auto lateral_limit = half.y + glm::dot(half_cell, absolute_lateral);
            for (int y = first.y; y <= last.y; ++y) {
                for (int x = first.x; x <= last.x; ++x) {
                    if (m_map.clear({x, y}, false)) {
                        continue;
                    }
                    const auto offset = glm::vec2(x, y) + half_cell - center;
                    if (std::abs(glm::dot(offset, forward)) <= forward_limit &&
                        std::abs(glm::dot(offset, lateral)) <= lateral_limit) {
                        return false;
                    }
                }
            }
            return true;
        }

        bool rectangle_sweep_is_clear(const PlanarPose& start, const PlanarPose& end) const {
            const auto delta = end.position - start.position;
            const auto turn = std::remainder(end.heading.angle - start.heading.angle, full_turn);
            const auto middle_heading = start.heading.angle + turn * 0.5f;
            const PlanarPose middle{start.position + delta * 0.5f, Heading::from(middle_heading)};

            // Bound displacement of any point of the body from the middle pose.
            const auto padding = 0.5f * (glm::length(delta) + m_body_radius * std::abs(turn));
            if (rectangle_is_clear(middle, padding)) {
                return true;
            }
            if (padding <= m_map.resolution() / 64.0f) {
                return false;
            }
            return rectangle_is_clear(middle) &&
                rectangle_sweep_is_clear(start, middle) &&
                rectangle_sweep_is_clear(middle, end);
        }

        bool pose_is_clear(const PlanarPose& pose) const {
            if (m_config.collision_mode == VoxNav2DCollisionMode::rectangular_body) {
                return rectangle_is_clear(pose);
            }
            return m_map.clear(glm::ivec2(glm::floor(m_map.to_cells(pose.position))), false) &&
                footprint_is_clear(pose);
        }

        bool segment_is_clear(const PlanarPose& start, const PlanarPose& end) const {
            if (m_config.collision_mode == VoxNav2DCollisionMode::rectangular_body) {
                return rectangle_is_clear(end) && rectangle_sweep_is_clear(start, end);
            }
            return m_map.line_is_clear(
                m_map.to_cells(start.position), m_map.to_cells(end.position), false
            ) && footprint_is_clear(end);
        }

        float grid_heuristic(glm::ivec2 current, glm::ivec2 goal) const {
            const auto diff = glm::abs(current - goal);
            if (!m_config.allow_diagonal_moves) {
                return diff.x + diff.y;
            }
            const auto diagonal = std::min(diff.x, diff.y);
            return diagonal * diagonal_distance + std::max(diff.x, diff.y) - diagonal;
        }

        std::vector<CellId> recover_grid_path(CellId last) const {
            std::vector<CellId> path;
            auto current = last;
            while (current != no_parent) {
                path.push_back(current);
                current = m_grid_nodes[current].parent;
            }
            std::reverse(path.begin(), path.end());
            return path;
        }

        std::vector<CellId> grid_search(
            glm::ivec2 start,
            glm::ivec2 goal,
            bool inflated,
            std::size_t& total_expanded)
        {
            if (!m_map.clear(start, inflated) || !m_map.clear(goal, inflated)) {
                return {};
            }

            m_grid_nodes.assign(m_map.count(), GridNode{});
            m_grid_frontier.clear();
            const std::size_t limit = m_config.expansion_limit;
            const auto root = m_map.id(start);
            m_grid_nodes[root].cost = 0.0f;
            m_grid_frontier.push_back({root, 0.0f, grid_heuristic(start, goal)});

            std::size_t expanded = 0;
            while (!m_grid_frontier.empty() && expanded < limit) {
                std::pop_heap(m_grid_frontier.begin(), m_grid_frontier.end());
                const auto current = m_grid_frontier.back();
                m_grid_frontier.pop_back();
                auto& node = m_grid_nodes[current.cell];
                if (node.closed || current.cost != node.cost) {
                    continue;
                }
                node.closed = true;
                ++expanded;
                ++total_expanded;
                const auto cell = m_map.cell(current.cell);
                if (cell == goal) {
                    return recover_grid_path(current.cell);
                }
                append_neighbours(cell, goal, current, inflated);
            }
            return {};
        }

        void append_neighbours(
            glm::ivec2 cell,
            glm::ivec2 goal,
            const GridCandidate& current,
            bool inflated)
        {
            for (int x = -1; x <= 1; ++x) {
                for (int y = -1; y <= 1; ++y) {
                    const bool diagonal = x != 0 && y != 0;
                    const auto next = cell + glm::ivec2(x, y);
                    if ((x == 0 && y == 0) ||
                        (diagonal && !m_config.allow_diagonal_moves) ||
                        !m_map.clear(next, inflated)) {
                        continue;
                    }
                    if (diagonal &&
                        (!m_map.clear({cell.x, next.y}, inflated) ||
                         !m_map.clear({next.x, cell.y}, inflated))) {
                        continue;
                    }
                    const auto id = m_map.id(next);
                    const auto cost = current.cost + (diagonal ? diagonal_distance : 1.0f);
                    auto& node = m_grid_nodes[id];
                    if (node.closed || node.cost <= cost) {
                        continue;
                    }
                    node = {cost, current.cell, false};
                    m_grid_frontier.push_back({
                        id, cost, cost + grid_heuristic_weight * grid_heuristic(next, goal)
                    });
                    std::push_heap(m_grid_frontier.begin(), m_grid_frontier.end());
                }
            }
        }

        std::vector<CellId> compress(std::span<const CellId> path, bool inflated) const {
            if (path.size() < 2) {
                return {path.begin(), path.end()};
            }
            const auto diagonal = m_config.allow_diagonal_moves;
            if (m_map.shortcut_is_clear(path.front(), path.back(), inflated, diagonal)) {
                return {path.front(), path.back()};
            }
            std::vector<CellId> result{path.front()};
            for (std::size_t first = 0; first + 1 < path.size();) {
                auto last = first + std::min(
                    static_cast<std::size_t>(m_config.guide_window - 1), path.size() - first - 1
                );
                while (last > first + 1 &&
                    !m_map.shortcut_is_clear(path[first], path[last], inflated, diagonal)) {
                    --last;
                }
                result.push_back(path[last]);
                first = last;
            }
            return result;
        }

        Guide prepare_guide(
            std::span<const CellId> path,
            Heading start_heading,
            Heading goal_heading) const
        {
            Guide guide;
            if (path.empty()) {
                return guide;
            }
            guide.points.reserve(path.size() + 1);
            for (const auto cell : path) {
                guide.points.push_back({m_map.centre(cell), start_heading});
            }
            guide.points.back().heading = goal_heading;
            if (guide.points.size() > 1) {
                const auto& last = guide.points.back();
                const auto delta = last.position - guide.points[guide.points.size() - 2].position;
                const auto length = glm::length(delta);
                if (length > goal_approach) {
                    const auto offset = length - goal_approach < waypoint_reach
                        ? delta * 0.5f : delta * (goal_approach / length);
                    const PlanarPose approach{last.position - offset, goal_heading};
                    guide.points.insert(guide.points.end() - 1, approach);
                }
            }

            // Match VoxNav's guide-length estimates before assigning incoming yaw to waypoints.
            guide.remaining.resize(guide.points.size(), 0.0f);
            for (std::size_t i = guide.points.size() - 1; i > 0; --i) {
                const auto& previous = guide.points[i - 1];
                const auto& current = guide.points[i];
                auto distance = glm::distance(previous.position, current.position);
                if (distance > waypoint_reach) {
                    auto path = ReedsShepp::get_optimal_dubins_path(
                        analytic_pose(previous), analytic_pose(current), m_turning_radius
                    );
                    distance = ReedsShepp::get_length(path) * m_turning_radius;
                }
                guide.remaining[i - 1] = guide.remaining[i] + distance;
            }
            for (std::size_t i = 1; i + 1 < guide.points.size(); ++i) {
                auto& point = guide.points[i];
                const auto incoming = point.position - guide.points[i - 1].position;
                point.heading = Heading::from(std::atan2(incoming.y, incoming.x));
            }
            return guide;
        }

        PoseKey state_key(
            const PlanarPose& pose,
            StateKeyMode mode,
            std::size_t guide_index,
            int direction) const
        {
            const auto position = glm::ivec2(glm::floor(pose.position / position_bin));
            auto angle = std::fmod(pose.heading.angle, full_turn);
            if (angle < 0.0f) {
                angle += full_turn;
            }
            const auto heading = static_cast<unsigned>(
                std::floor(angle / full_turn * m_config.heading_bins + 0.5f)
            ) % static_cast<unsigned>(m_config.heading_bins);
            auto history = state_key_includes_guide_index(mode)
                ? static_cast<std::uint64_t>(guide_index) << 1 : 0u;
            if (state_key_includes_direction(mode) && direction < 0) {
                history |= 1u;
            }
            return {position, heading, history};
        }

        float guide_heuristic(
            const PlanarPose& current,
            const PlanarPose& goal,
            const Guide& guide,
            std::size_t guide_index,
            float distance_to_waypoint) const
        {
            if (guide.points.empty()) {
                return glm::distance(current.position, goal.position);
            }
            const auto last = guide.points.size() - 1;
            const auto tail = guide.remaining[guide_index];
            if (guide_index != last &&
                (distance_to_waypoint <= waypoint_reach ||
                 (guide_index > 0 && guide.remaining[guide_index - 1] <= waypoint_reach))) {
                return tail + distance_to_waypoint;
            }
            const auto shortest = ReedsShepp::get_optimal_length(
                analytic_pose(current), analytic_pose(guide.points[guide_index]), m_turning_radius
            );
            return tail + shortest * m_turning_radius;
        }

        std::vector<PathPoint> restore_path(NodeId last) const {
            std::vector<NodeId> ancestry;
            for (auto id = last; id != no_parent; id = m_motion_nodes[id].parent) {
                ancestry.push_back(id);
            }
            std::vector<PathPoint> path;
            path.reserve(1 + (ancestry.size() - 1) * m_config.integration_steps);
            const auto root = m_motion_nodes[ancestry.back()].pose;
            path.push_back({{m_map.world(root.position), root.heading.angle}, 1});
            for (auto it = ancestry.rbegin() + 1; it != ancestry.rend(); ++it) {
                const auto& node = m_motion_nodes[*it];
                const auto& origin = m_motion_nodes[node.parent].pose;
                const auto& motion = m_primitives[node.primitive_id];
                for (const auto& sample : motion.samples) {
                    const auto next = integrate(origin, sample);
                    path.push_back({
                        {m_map.world(next.position), next.heading.angle}, motion.direction
                    });
                }
            }
            return path;
        }

        bool shot_directions_allowed(
            std::span<const NonholonomicPathElement> path,
            bool forward_only,
            bool from_start) const
        {
            if (!forward_only || path.empty()) {
                return true;
            }
            const auto allowed = from_start ? path.front().gear : Gear::FORWARD;
            for (const auto& segment : path) {
                if (segment.gear != allowed) {
                    return false;
                }
            }
            return true;
        }

        float shot_cost(
            const MotionNode& node,
            std::span<const NonholonomicPathElement> path,
            int incoming_direction) const
        {
            auto previous = incoming_direction > 0 ? Gear::FORWARD : Gear::BACKWARD;
            float cost = 0.0f;
            for (const auto& segment : path) {
                const auto length = segment.dist * m_turning_radius;
                cost += length;
                if (segment.gear == Gear::BACKWARD) {
                    cost += length * 2.0f;
                }
                if (segment.gear != previous) {
                    cost += 5.0f;
                }
                previous = segment.gear;
            }
            if (node.parent != no_parent && !path.empty()) {
                const auto& parent = m_motion_nodes[node.parent];
                const auto incoming = node.pose.position - parent.pose.position;
                const auto norm = glm::length(incoming);
                const auto direction = path.front().gear == Gear::FORWARD ? 1.0f : -1.0f;
                if (norm > 1.0e-5f &&
                    glm::dot(incoming / norm, node.pose.heading.forward * direction) < -0.5f) {
                    cost += 10.0f;
                }
            }
            return cost;
        }

        bool try_goal(
            NodeId id,
            const MotionNode& node,
            const PlanarPose& goal,
            bool require_exact,
            bool forward_only,
            std::vector<PathPoint>& route) const
        {
            if (require_exact && near_pose(node.pose, goal, 0.005, 0.001) &&
                segment_is_clear(node.pose, goal)) {
                route = restore_path(id);
                route.back().pose = {m_map.world(goal.position), goal.heading.angle};
                return true;
            }

            const auto incoming_direction = node.parent == no_parent
                ? 1 : m_primitives[node.primitive_id].direction;
            const auto start = analytic_pose(node.pose, incoming_direction);
            auto paths = ReedsShepp::get_all_paths(
                start, analytic_pose(goal), m_turning_radius
            );
            std::array<RankedShot, 12 * 4> ranks;
            std::size_t count = 0;
            for (std::size_t i = 0; i < paths.size(); ++i) {
                if (shot_directions_allowed(paths[i], forward_only, node.parent == no_parent)) {
                    ranks[count++] = {i, shot_cost(node, paths[i], incoming_direction)};
                }
            }
            std::sort(ranks.begin(), ranks.begin() + count);
            for (std::size_t i = 0; i < count; ++i) {
                auto samples = ReedsShepp::discretize_path(
                    start, std::move(paths[ranks[i].index]), m_config.integration_steps,
                    m_turning_radius, std::nullopt, m_map.resolution()
                );
                if (samples.size() < 2) {
                    continue;
                }
                if (require_exact && !near_pose(sampled_pose(samples.back()), goal, 0.005, 0.001)) {
                    continue;
                }
                if (require_exact) {
                    samples.back().pos = {goal.position.x, 0.0f, goal.position.y};
                    samples.back().theta = goal.heading.angle;
                }
                auto previous = node.pose;
                bool clear = true;
                for (std::size_t j = 1; j < samples.size(); ++j) {
                    const auto next = sampled_pose(samples[j]);
                    if (!segment_is_clear(previous, next)) {
                        clear = false;
                        break;
                    }
                    previous = next;
                }
                if (!clear) {
                    continue;
                }
                route = restore_path(id);
                for (std::size_t j = 1; j < samples.size(); ++j) {
                    auto pose = sampled_pose(samples[j]);
                    route.push_back({
                        {m_map.world(pose.position), pose.heading.angle},
                        samples[j].dir < 0.0f ? -1 : 1
                    });
                }
                return true;
            }
            return false;
        }

        void append_motions(
            NodeId id,
            const MotionNode& node,
            const PlanarPose& goal,
            const Guide& guide,
            const VoxNav2DOptions& options,
            bool forward_only,
            bool& request_shot)
        {
            const int first = forward_only ? 3 : 0;
            for (int i = first; i < static_cast<int>(m_primitives.size()); ++i) {
                const auto& motion = m_primitives[i];
                const auto next = integrate(node.pose, motion.samples.back());
                if (!m_map.clear(glm::ivec2(glm::floor(m_map.to_cells(next.position))), false)) {
                    continue;
                }

                auto guide_index = node.guide;
                float distance = 0.0f;
                if (!guide.points.empty()) {
                    distance = glm::distance(next.position, guide.points[guide_index].position);
                    if (guide_index + 1 < guide.points.size() && distance <= waypoint_reach) {
                        ++guide_index;
                    }
                }
                const auto key = state_key(
                    next, options.state_key_mode, guide_index, motion.direction
                );
                const auto existing = m_motion_index.find(key);
                const auto cost = node.cost + motion.cost;
                if (existing != m_motion_index.end()) {
                    const auto& entry = m_motion_nodes[existing->second];
                    if (entry.closed || entry.cost <= cost) {
                        continue;
                    }
                }

                bool clear = true;
                auto previous = node.pose;
                for (const auto& sample : motion.samples) {
                    const auto pose = integrate(node.pose, sample);
                    if (!segment_is_clear(previous, pose)) {
                        clear = false;
                        break;
                    }
                    previous = pose;
                }
                if (!clear) {
                    continue;
                }

                const auto rank = cost + guide_heuristic(next, goal, guide, guide_index, distance);
                const auto new_id = static_cast<NodeId>(m_motion_nodes.size());
                m_motion_nodes.push_back({next, key, id, cost, i, guide_index});
                m_motion_index.insert_or_assign(key, new_id);
                m_motion_frontier.push_back({new_id, rank});
                std::push_heap(m_motion_frontier.begin(), m_motion_frontier.end());
                request_shot |= !guide.points.empty() && guide_index + 1 == guide.points.size();
            }
        }

        void run_search(
            const PlanarPose& start,
            const PlanarPose& goal,
            const Guide& guide,
            const VoxNav2DOptions& options,
            bool forward_only,
            int limit,
            VoxNav2DResult& result)
        {
            m_motion_index.clear();
            m_motion_nodes.clear();
            m_motion_frontier.clear();
            const std::size_t first_target = guide.points.size() > 1 ? 1 : 0;
            const auto key = state_key(start, options.state_key_mode, first_target, 1);
            m_motion_nodes.push_back({start, key, no_parent, 0.0f, 0, first_target});
            m_motion_index.emplace(key, 0);
            m_motion_frontier.push_back({0, 0.0f});
            bool request_shot = false;
            int expanded = 0;
            while (!m_motion_frontier.empty()) {
                std::pop_heap(m_motion_frontier.begin(), m_motion_frontier.end());
                const auto id = m_motion_frontier.back().node;
                m_motion_frontier.pop_back();
                const auto node = m_motion_nodes[id];
                if (m_motion_index.at(node.key) != id || node.closed) {
                    continue;
                }
                if (expanded >= limit) {
                    result.termination = SearchTermination::expansion_limit;
                    return;
                }
                m_motion_nodes[id].closed = true;

                const auto interval = m_config.periodic_connection_interval;
                const bool near_goal = near_pose(
                    node.pose, goal,
                    m_config.goal_position_tolerance, m_config.goal_heading_tolerance
                );
                const bool periodic = interval > 0 && expanded % interval == 0 &&
                    (!options.require_exact_goal || expanded != 0);
                const bool early_shot = options.goal_connection == GoalConnectionMode::normal &&
                    (request_shot || periodic);
                if (near_goal || early_shot) {
                    request_shot = false;
                    if (try_goal(
                            id, node, goal, options.require_exact_goal, forward_only, result.path)) {
                        result.termination = SearchTermination::found;
                        return;
                    }
                    if (near_goal && !options.require_exact_goal) {
                        result.path = restore_path(id);
                        result.termination = SearchTermination::found;
                        return;
                    }
                }

                append_motions(id, node, goal, guide, options, forward_only, request_shot);
                ++expanded;
                ++result.expanded_states;
            }
            result.termination = SearchTermination::frontier_exhausted;
        }

        VoxNav2DConfig m_config;
        float m_half_width;
        float m_half_length;
        float m_rear_axle;
        float m_body_radius;
        float m_turning_radius;
        DenseMap m_map;
        std::vector<float> m_sample_offsets;
        std::vector<Primitive> m_primitives;
        std::vector<GridNode> m_grid_nodes;
        std::vector<GridCandidate> m_grid_frontier;
        std::vector<MotionNode> m_motion_nodes;
        std::vector<MotionCandidate> m_motion_frontier;
        std::unordered_map<PoseKey, NodeId, PoseKeyHash> m_motion_index;
    };

    VoxNav2DPlanner::VoxNav2DPlanner(const VehicleGeometry& vehicle, VoxNav2DConfig config)
        :   m_impl(std::make_unique<Impl>(vehicle, config))
    {}

    VoxNav2DPlanner::~VoxNav2DPlanner() = default;
    VoxNav2DPlanner::VoxNav2DPlanner(VoxNav2DPlanner&&) noexcept = default;
    VoxNav2DPlanner& VoxNav2DPlanner::operator=(VoxNav2DPlanner&&) noexcept = default;

    void VoxNav2DPlanner::load(const PlanarOccupancyGrid& map) {
        m_impl->load(map);
    }

    VoxNav2DResult VoxNav2DPlanner::plan(
        const Pose& start,
        const Pose& goal,
        const VoxNav2DOptions& options)
    {
        return m_impl->plan(start, goal, options);
    }
}
