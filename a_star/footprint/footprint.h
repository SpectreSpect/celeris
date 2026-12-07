#pragma once

#include "../../autopilot/vehicle_geometry.h"
#include "../a_star_structures.h"

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include <glm/vec3.hpp>

class OccupancyGrid3D;

class Footprint {
public:
    enum class CollisionMode {
        centerline,
        vehicle_bounds
    };

    struct SampleResult {
        std::vector<glm::vec3> positions;
        bool is_passible = false;
    };

    struct PathResult {
        std::vector<NonholonomicPos> path;
        std::vector<glm::ivec3> ground_positions;
        bool is_passible = false;
        std::size_t checked_sample_count = 0;

        [[nodiscard]]
        std::span<const NonholonomicPos> checked_prefix() const {
            return std::span<const NonholonomicPos>(path).first(checked_sample_count);
        }
    };

    Footprint(
        OccupancyGrid3D& occupancy_grid,
        const VehicleGeometry& vehicle_geometry,
        uint32_t sample_count = 5,
        uint32_t horizontal_inflation_size = 1,
        uint32_t vertical_inflation_size = 1,
        CollisionMode collision_mode = CollisionMode::centerline
    );

    bool is_passible(
        const NonholonomicPos& rear_axle_pos,
        int max_step_up = 1,
        int max_drop = 1,
        int max_y_diff = 2,
        bool allow_flying_over_precepices = true
    );
    SampleResult sample(
        const NonholonomicPos& rear_axle_pos,
        int max_step_up = 1,
        int max_drop = 1,
        int max_y_diff = 2,
        bool allow_flying_over_precepices = true
    );
    /*
        On success the checked prefix contains the entire adjusted path. On failure it is
        empty unless trace_rejection is set. In that case it ends before the first failed
        sample or connecting segment, using the same terrain and footprint checks.
        The prefix is valid until the result's path is moved or mutated.
    */
    PathResult evaluate_path(
        const std::vector<NonholonomicPos>& path,
        int max_step_up = 1,
        int max_drop = 1,
        int max_y_diff = 2,
        bool allow_flying_over_precepices = true,
        bool trace_rejection = false,
        const NonholonomicPos* departure = nullptr
    );
    std::vector<glm::vec3> sample_raw_positions(const NonholonomicPos& rear_axle_pos) const;

    uint32_t sample_count() const;
    uint32_t horizontal_inflation_size() const;
    uint32_t vertical_inflation_size() const;

    [[nodiscard]]
    bool checks_vehicle_bounds() const noexcept;

private:
    std::size_t checked_prefix_length(
        std::span<const NonholonomicPos> path,
        int max_step_up,
        int max_drop,
        int max_y_diff,
        bool allow_flying_over_precepices,
        const NonholonomicPos* departure);

    bool body_is_clear(const NonholonomicPos& pose, float padding, float height);

    bool body_segment_is_clear(const NonholonomicPos& from, const NonholonomicPos& to);

    VehicleGeometry m_vehicle_geometry;
    uint32_t m_sample_count = 5;
    uint32_t m_horizontal_inflation_size = 0;
    uint32_t m_vertical_inflation_size = 0;
    CollisionMode m_collision_mode;
    OccupancyGrid3D* m_grid = nullptr;
};
