#include "footprint.h"

#include "../occupancy_grid_3d.h"

#include <cmath>
#include <utility>

#include <glm/ext/vector_int3.hpp>

Footprint::Footprint(
    OccupancyGrid3D& occupancy_grid,
    const VehicleGeometry& vehicle_geometry,
    uint32_t sample_count,
    uint32_t horizontal_inflation_size,
    uint32_t vertical_inflation_size)
    :   m_vehicle_geometry(vehicle_geometry),
        m_sample_count(sample_count),
        m_horizontal_inflation_size(horizontal_inflation_size),
        m_vertical_inflation_size(vertical_inflation_size),
        m_grid(&occupancy_grid) {}

bool Footprint::is_passible(
    const NonholonomicPos& rear_axle_pos,
    int max_step_up,
    int max_drop,
    int max_y_diff,
    bool allow_flying_over_precepices)
{
    return sample(
        rear_axle_pos,
        max_step_up,
        max_drop,
        max_y_diff,
        allow_flying_over_precepices
    ).is_passible;
}

Footprint::SampleResult Footprint::sample(
    const NonholonomicPos& rear_axle_pos,
    int max_step_up,
    int max_drop,
    int max_y_diff,
    bool allow_flying_over_precepices)
{
    std::vector<glm::vec3> positions = sample_raw_positions(rear_axle_pos);

    std::vector<glm::ivec3> ground_positions;
    const bool is_passible =
        m_grid->adjust_to_ground(
            positions,
            max_step_up,
            max_drop,
            max_y_diff,
            allow_flying_over_precepices
        ) &&
        m_grid->get_ground_positions(
            positions,
            ground_positions,
            max_step_up,
            max_drop,
            max_y_diff,
            allow_flying_over_precepices
        );

    return SampleResult{
        .positions = std::move(positions),
        .is_passible = is_passible
    };
}

Footprint::PathResult Footprint::evaluate_path(
    const std::vector<NonholonomicPos>& path,
    int max_step_up,
    int max_drop,
    int max_y_diff,
    bool allow_flying_over_precepices,
    bool trace_rejection)
{
    PathResult result;
    result.path = path;

    result.is_passible =
        m_grid->adjust_to_ground(
            result.path,
            max_step_up,
            max_drop,
            max_y_diff,
            allow_flying_over_precepices) &&
        m_grid->get_ground_positions(
            result.path,
            result.ground_positions,
            max_step_up,
            max_drop,
            max_y_diff,
            allow_flying_over_precepices);

    if (!result.is_passible) {
        if (trace_rejection) {
            result.checked_sample_count = checked_prefix_length(
                path,
                max_step_up,
                max_drop,
                max_y_diff,
                allow_flying_over_precepices
            );
        }
        return result;
    }

    for (std::size_t i = 0; i < result.path.size(); ++i) {
        if (!is_passible(
                result.path[i],
                max_step_up,
                max_drop,
                max_y_diff,
                allow_flying_over_precepices))
        {
            result.is_passible = false;
            if (trace_rejection) {
                result.checked_sample_count = i;
            }
            return result;
        }
    }

    result.checked_sample_count = result.path.size();
    return result;
}

std::size_t Footprint::checked_prefix_length(
    std::span<const NonholonomicPos> path,
    int max_step_up,
    int max_drop,
    int max_y_diff,
    bool allow_flying_over_precepices)
{
    if (path.size() < 2) {
        return 0;
    }

    // A terrain failure can mask an earlier failing footprint along the path.
    // Replay the existing checks in order only when the rejected motion will be drawn.
    std::vector<glm::ivec3> ground_positions;
    glm::vec3 previous = path.front().pos;
    for (std::size_t i = 0; i < path.size(); ++i) {
        NonholonomicPos pose = path[i];
        pose.pos.y = previous.y;
        const bool grounded = m_grid->adjust_to_ground(
            pose.pos,
            max_step_up,
            max_drop,
            max_y_diff,
            allow_flying_over_precepices
        );
        if (!grounded) {
            return i;
        }

        if (i > 0) {
            ground_positions.clear();
            const bool connected = m_grid->get_ground_positions(
                previous,
                pose.pos,
                ground_positions,
                max_step_up,
                max_drop,
                max_y_diff,
                allow_flying_over_precepices
            );
            if (!connected) {
                return i;
            }
        }
        if (!is_passible(pose, max_step_up, max_drop, max_y_diff, allow_flying_over_precepices)) {
            return i;
        }
        previous = pose.pos;
    }
    return path.size();
}

std::vector<glm::vec3> Footprint::sample_raw_positions(const NonholonomicPos& rear_axle_pos) const {
    glm::vec3 voxel_size = m_grid->voxel_size();

    glm::vec3 dir(std::cos(rear_axle_pos.theta), 0.0f, std::sin(rear_axle_pos.theta));
    glm::vec3 origin = rear_axle_pos.pos + dir * -m_vehicle_geometry.rear_axle_from_rear;
    float first_pos_offset = static_cast<float>(m_horizontal_inflation_size) * voxel_size.x;
    float place_length = m_vehicle_geometry.size.z - first_pos_offset * 2.0f;
    float step_size = place_length / static_cast<float>(m_sample_count - 1);

    std::vector<glm::vec3> positions;
    positions.reserve(m_sample_count);
    for (uint32_t i = 0; i < m_sample_count; i++) {
        positions.push_back(origin + dir * (first_pos_offset + step_size * i));
    }

    return positions;
}

uint32_t Footprint::sample_count() const {
    return m_sample_count;
}

uint32_t Footprint::horizontal_inflation_size() const {
    return m_horizontal_inflation_size;
}

uint32_t Footprint::vertical_inflation_size() const {
    return m_vertical_inflation_size;
}
