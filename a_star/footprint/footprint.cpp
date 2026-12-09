#include "footprint.h"

#include <algorithm>
#include <cmath>
#include <numbers>

#include <glm/ext/vector_int3.hpp>

#include "../occupancy_grid_3d.h"

Footprint::InflationSize Footprint::inflation_for(
    const VehicleGeometry& vehicle,
    glm::vec3 voxel_size)
{
    return {
        .horizontal = static_cast<uint32_t>(std::ceil(vehicle.size.x / (2.0f * voxel_size.x))),
        .vertical = static_cast<uint32_t>(std::ceil(vehicle.size.y / voxel_size.y))
    };
}

Footprint::Footprint(
    OccupancyGrid3D& occupancy_grid,
    const VehicleGeometry& vehicle_geometry,
    uint32_t sample_count,
    uint32_t horizontal_inflation_size,
    uint32_t vertical_inflation_size,
    CollisionMode collision_mode)
    :   m_vehicle_geometry(vehicle_geometry),
        m_sample_count(sample_count),
        m_horizontal_inflation_size(horizontal_inflation_size),
        m_vertical_inflation_size(vertical_inflation_size),
        m_collision_mode(collision_mode),
        m_grid(&occupancy_grid) {}

bool Footprint::is_passible(
    const NonholonomicPos& rear_axle_pos,
    int max_step_up,
    int max_drop,
    int max_y_diff,
    bool allow_flying_over_precepices,
    SearchProfile* profile)
{
    return sample(
        rear_axle_pos,
        max_step_up,
        max_drop,
        max_y_diff,
        allow_flying_over_precepices,
        profile
    ).is_passible;
}

Footprint::SampleResult Footprint::sample(
    const NonholonomicPos& rear_axle_pos,
    int max_step_up,
    int max_drop,
    int max_y_diff,
    bool allow_flying_over_precepices,
    SearchProfile* profile)
{
    SampleResult result;
    {
        const ScopedAvgTimer timer(profile ? &profile->support : nullptr);
        result.positions = sample_raw_positions(rear_axle_pos);
        std::vector<glm::ivec3> ground_positions;
        result.is_passible =
            m_grid->adjust_to_ground(
                result.positions,
                max_step_up,
                max_drop,
                max_y_diff,
                allow_flying_over_precepices
            ) &&
            m_grid->get_ground_positions(
                result.positions,
                ground_positions,
                max_step_up,
                max_drop,
                max_y_diff,
                allow_flying_over_precepices
            );
    }

    if (result.is_passible && checks_vehicle_bounds()) {
        const ScopedAvgTimer timer(profile ? &profile->body_pose : nullptr);
        result.is_passible = body_is_clear(
            rear_axle_pos,
            0.0f,
            m_vehicle_geometry.size.y,
            max_step_up
        );
    }
    return result;
}

Footprint::PathResult Footprint::evaluate_path(
    const std::vector<NonholonomicPos>& path,
    int max_step_up,
    int max_drop,
    int max_y_diff,
    bool allow_flying_over_precepices,
    bool trace_rejection,
    const NonholonomicPos* departure,
    SearchProfile* profile)
{
    PathResult result;
    result.path = path;

    {
        const ScopedAvgTimer timer(profile ? &profile->ground : nullptr);
        result.is_passible =
            m_grid->adjust_to_ground(
                result.path,
                max_step_up,
                max_drop,
                max_y_diff,
                allow_flying_over_precepices
            ) &&
            m_grid->get_ground_positions(
                result.path,
                result.ground_positions,
                max_step_up,
                max_drop,
                max_y_diff,
                allow_flying_over_precepices
            );
    }

    if (!result.is_passible) {
        if (trace_rejection) {
            result.checked_sample_count = checked_prefix_length(
                path,
                max_step_up,
                max_drop,
                max_y_diff,
                allow_flying_over_precepices,
                departure
            );
        }
        return result;
    }

    const NonholonomicPos* previous = departure;
    for (std::size_t i = 0; i < result.path.size(); ++i) {
        const auto& pose = result.path[i];
        result.is_passible = is_passible(
            pose,
            max_step_up,
            max_drop,
            max_y_diff,
            allow_flying_over_precepices,
            profile
        );
        if (result.is_passible && previous && checks_vehicle_bounds()) {
            const ScopedAvgTimer timer(profile ? &profile->body_sweep : nullptr);
            result.is_passible = body_segment_is_clear(*previous, pose, max_step_up);
        }
        if (!result.is_passible) {
            if (trace_rejection) {
                result.checked_sample_count = i;
            }
            return result;
        }
        previous = &pose;
    }

    result.checked_sample_count = result.path.size();
    return result;
}

std::size_t Footprint::checked_prefix_length(
    std::span<const NonholonomicPos> path,
    int max_step_up,
    int max_drop,
    int max_y_diff,
    bool allow_flying_over_precepices,
    const NonholonomicPos* departure)
{
    if (path.size() < 2) {
        return 0;
    }

    // A terrain failure can mask an earlier failing footprint along the path.
    // Replay the existing checks in order only when the rejected motion will be drawn.
    std::vector<glm::ivec3> ground_positions;
    NonholonomicPos previous = departure ? *departure : path.front();
    for (std::size_t i = 0; i < path.size(); ++i) {
        NonholonomicPos pose = path[i];
        if (i > 0) {
            pose.pos.y = previous.pos.y;
        }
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
                previous.pos,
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
        if (!is_passible(pose, max_step_up, max_drop, max_y_diff, allow_flying_over_precepices) ||
            ((i > 0 || departure) && !body_segment_is_clear(previous, pose, max_step_up))) {
            return i;
        }
        previous = pose;
    }
    return path.size();
}

bool Footprint::body_column_is_clear(glm::ivec3 base, int top, int height, int max_step_up) {
    if (!m_grid->is_body_column_blocked(base, static_cast<uint32_t>(top - base.y))) {
        return true;
    }
    if (m_collision_mode != CollisionMode::terrain_vehicle_bounds || max_step_up <= 0) {
        return false;
    }

    // Let a connected rise count as ground. Keep the original swept roof and also check
    // the space raised with the local support. A floating voxel cannot become support.
    const int rise = m_grid->standable_rise(base, max_step_up);
    if (rise == 0) {
        return false;
    }
    base.y += rise;
    const int roof = std::max(top, base.y + height);
    return !m_grid->is_body_column_blocked(base, static_cast<uint32_t>(roof - base.y));
}

bool Footprint::body_is_clear(
    const NonholonomicPos& pose,
    float padding,
    float height,
    int max_step_up)
{
    const glm::vec2 forward(std::cos(pose.theta), std::sin(pose.theta));
    const glm::vec2 lateral(-forward.y, forward.x);
    const float half_length = m_vehicle_geometry.size.z * 0.5f;
    const float half_width = m_vehicle_geometry.size.x * 0.5f;
    const glm::vec2 center = glm::vec2(pose.pos.x, pose.pos.z) +
        forward * (half_length - m_vehicle_geometry.rear_axle_from_rear);
    const glm::vec2 extent = glm::abs(forward) * (half_length + padding) +
        glm::abs(lateral) * (half_width + padding);

    const glm::vec3 voxel = m_grid->voxel_size();
    const glm::vec2 cell_size(voxel.x, voxel.z);
    const glm::vec2 half_cell = cell_size * 0.5f;
    // Include both cells at an exact horizontal boundary. The support voxel
    // below the base, and voxels beginning at the roof height, are outside the body.
    const glm::ivec2 first = glm::ivec2(glm::ceil((center - extent) / cell_size)) - 1;
    const glm::ivec2 last = glm::ivec2(glm::floor((center + extent) / cell_size));
    const int base = static_cast<int>(std::floor(pose.pos.y / voxel.y));
    const int top = static_cast<int>(std::ceil((pose.pos.y + height) / voxel.y));
    const int body_height = static_cast<int>(std::ceil(m_vehicle_geometry.size.y / voxel.y));
    const float forward_limit = half_length + padding + glm::dot(half_cell, glm::abs(forward));
    const float lateral_limit = half_width + padding + glm::dot(half_cell, glm::abs(lateral));

    for (int z = first.y; z <= last.y; ++z) {
        for (int x = first.x; x <= last.x; ++x) {
            const glm::vec2 offset = glm::vec2(x, z) * cell_size + half_cell - center;
            if (std::abs(glm::dot(offset, forward)) > forward_limit ||
                std::abs(glm::dot(offset, lateral)) > lateral_limit) {
                continue;
            }
            if (!body_column_is_clear({x, base, z}, top, body_height, max_step_up)) {
                return false;
            }
        }
    }
    return true;
}

bool Footprint::body_segment_is_clear(
    const NonholonomicPos& from,
    const NonholonomicPos& to,
    int max_step_up)
{
    if (!checks_vehicle_bounds()) {
        return true;
    }

    const glm::vec3 delta = to.pos - from.pos;
    const float turn = std::remainder(to.theta - from.theta, 2.0f * std::numbers::pi_v<float>);
    const float rear = m_vehicle_geometry.rear_axle_from_rear;
    const float radius = std::hypot(
        std::max(rear, m_vehicle_geometry.size.z - rear), m_vehicle_geometry.size.x * 0.5f
    );
    // Bound the deviation of any point of the body from the middle pose
    // under linear position and shortest-angle interpolation.
    const float padding = 0.5f * (std::hypot(delta.x, delta.z) + radius * std::abs(turn));
    NonholonomicPos middle = from;
    middle.pos += delta * 0.5f;
    middle.theta += turn * 0.5f;
    NonholonomicPos envelope = middle;
    envelope.pos.y = std::min(from.pos.y, to.pos.y);
    if (body_is_clear(
            envelope,
            padding,
            m_vehicle_geometry.size.y + std::abs(delta.y),
            max_step_up)) {
        return true;
    }

    const auto voxel = m_grid->voxel_size();
    const float precision = std::min({voxel.x, voxel.y, voxel.z}) / 64.0f;
    if (padding <= precision && std::abs(delta.y) <= precision) {
        return false;
    }
    return body_segment_is_clear(from, middle, max_step_up) &&
        body_segment_is_clear(middle, to, max_step_up);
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

bool Footprint::checks_vehicle_bounds() const noexcept {
    return m_collision_mode == CollisionMode::vehicle_bounds ||
        m_collision_mode == CollisionMode::terrain_vehicle_bounds;
}
