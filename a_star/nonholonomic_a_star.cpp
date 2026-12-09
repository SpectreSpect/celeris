#include "nonholonomic_a_star.h"

#include "../vulkan_self/vulkan_submit_context.h"
#include "unimpended_path_finder.h"
#include "reeds_shepp.h"

namespace {
    bool allows_shot_directions(
        std::span<const NonholonomicPathElement> path,
        NonholonomicAStar::ShotDirectionPolicy policy)
    {
        using Policy = NonholonomicAStar::ShotDirectionPolicy;
        if (policy == Policy::unrestricted || path.empty()) {
            return true;
        }

        const Gear direction = policy == Policy::forward_only ? Gear::FORWARD : path.front().gear;
        for (const auto& segment : path) {
            if (segment.gear != direction) {
                return false;
            }
        }
        return true;
    }

    bool matches_goal_pose(const NonholonomicPos& pose, const NonholonomicPos& goal) {
        constexpr float position_tolerance = 0.005f;
        constexpr float angle_tolerance = 0.001f;
        return math_utils::horizontal_distance(pose.pos, goal.pos) <= position_tolerance &&
            std::abs(NonholonomicAStar::angle_diff(pose.theta, goal.theta)) <= angle_tolerance;
    }
}

void NonholonomicAStar::insert_y_transition_points(std::vector<NonholonomicPos>& path) {
    constexpr float eps = 1e-6f;

    if (path.size() < 2) {
        return;
    }

    std::vector<NonholonomicPos> corrected_path;
    corrected_path.reserve(path.size() * 2);
    corrected_path.push_back(path.front());

    for (size_t i = 1; i < path.size(); i++) {
        const NonholonomicPos& previous = path[i - 1];
        const NonholonomicPos& current = path[i];

        float y_delta = current.pos.y - previous.pos.y;
        if (std::abs(y_delta) > eps) {
            NonholonomicPos intermediate_point;

            if (y_delta > 0.0f) {
                intermediate_point = previous;
                intermediate_point.pos.y = current.pos.y;
            } else {
                intermediate_point = current;
                intermediate_point.pos.y = previous.pos.y;
            }

            corrected_path.push_back(intermediate_point);
        }

        corrected_path.push_back(current);
    }

    path = std::move(corrected_path);
}

bool NonholonomicAStar::segment_intersects_voxel_xz(
    const NonholonomicPos& from,
    const NonholonomicPos& to,
    const glm::ivec3& voxel_pos,
    float& t_enter,
    float& t_exit)
{
    LOG_METHOD();

    constexpr float eps = 1e-6f;

    const glm::vec3 voxel_min = m_grid->voxel_to_world_pos(voxel_pos);
    const glm::vec3 voxel_max = voxel_min + m_grid->voxel_size();
    const glm::vec3 delta = to.pos - from.pos;

    t_enter = 0.0f;
    t_exit = 1.0f;

    auto clip_axis = [&](float start, float dir, float min_value, float max_value) {
        if (std::abs(dir) <= eps) {
            return start >= min_value && start <= max_value;
        }

        float t0 = (min_value - start) / dir;
        float t1 = (max_value - start) / dir;
        if (t0 > t1) {
            std::swap(t0, t1);
        }

        t_enter = std::max(t_enter, t0);
        t_exit = std::min(t_exit, t1);

        return t_enter <= t_exit;
    };

    return clip_axis(from.pos.x, delta.x, voxel_min.x, voxel_max.x) &&
           clip_axis(from.pos.z, delta.z, voxel_min.z, voxel_max.z) &&
           t_exit > eps &&
           t_enter < 1.0f - eps;
}

std::vector<NonholonomicAStar::SegmentWallIntersection>
NonholonomicAStar::find_segment_wall_intersections(
    const NonholonomicPos& from,
    const NonholonomicPos& to)
{
    LOG_METHOD();

    constexpr float eps = 1e-5f;

    std::vector<SegmentWallIntersection> intersections;
    const std::vector<glm::ivec3> xz_voxels = m_grid->line_intersects_xz(from.pos, to.pos);
    const glm::vec3 segment = to.pos - from.pos;
    const glm::vec2 segment_xz(segment.x, segment.z);
    const float segment_xz_length = glm::length(segment_xz);
    const glm::vec3 voxel_size = m_grid->voxel_size();
    const float clearance = std::min({voxel_size.x, voxel_size.y, voxel_size.z}) * 0.03f;
    const float vertical_tolerance = clearance;
    const float t_padding = segment_xz_length > eps
        ? std::min(clearance / segment_xz_length, 0.25f)
        : 0.0f;
    const float min_segment_y = std::min(from.pos.y, to.pos.y);
    const float max_segment_y = std::max(from.pos.y, to.pos.y);

    auto segment_is_vertically_near_voxel = [&](const glm::ivec3& voxel_pos) {
        const float voxel_min_y = m_grid->voxel_to_world_pos(voxel_pos).y;
        const float voxel_max_y = voxel_min_y + voxel_size.y;

        return max_segment_y >= voxel_min_y - vertical_tolerance &&
               min_segment_y <= voxel_max_y + vertical_tolerance;
    };

    auto add_intersection = [&](float t, float top_y) {
        if (t <= eps || t >= 1.0f - eps) {
            return;
        }

        intersections.push_back(SegmentWallIntersection{
            .t = t,
            .top_y = top_y
        });
    };

    for (const glm::ivec3& base_voxel_pos : xz_voxels) {
        const glm::ivec3 candidate_voxels[] = {
            base_voxel_pos,
            base_voxel_pos + glm::ivec3(0, 1, 0)
        };

        for (const glm::ivec3& voxel_pos : candidate_voxels) {
            if (!segment_is_vertically_near_voxel(voxel_pos)) {
                continue;
            }

            if (!m_grid->is_solid(voxel_pos)) {
                continue;
            }

            float t_enter = 0.0f;
            float t_exit = 0.0f;
            if (!segment_intersects_voxel_xz(from, to, voxel_pos, t_enter, t_exit)) {
                continue;
            }

            const float top_y =
                m_grid->voxel_to_world_pos(voxel_pos + glm::ivec3(0, 1, 0)).y +
                clearance;
            add_intersection(t_enter - t_padding, top_y);
            add_intersection(t_exit + t_padding, top_y);
        }
    }

    std::sort(
        intersections.begin(),
        intersections.end(),
        [](const SegmentWallIntersection& a, const SegmentWallIntersection& b) {
            return a.t < b.t;
        }
    );

    std::vector<SegmentWallIntersection> merged_intersections;
    merged_intersections.reserve(intersections.size());
    for (const SegmentWallIntersection& intersection : intersections) {
        if (!merged_intersections.empty() &&
            std::abs(merged_intersections.back().t - intersection.t) <= eps)
        {
            merged_intersections.back().top_y =
                std::max(merged_intersections.back().top_y, intersection.top_y);
            continue;
        }

        merged_intersections.push_back(intersection);
    }

    return merged_intersections;
}

void NonholonomicAStar::insert_wall_avoidance_points(std::vector<NonholonomicPos>& path) {
    LOG_METHOD();

    constexpr float eps = 1e-5f;

    if (path.size() < 2) {
        return;
    }

    std::vector<NonholonomicPos> corrected_path;
    corrected_path.reserve(path.size() * 2);
    corrected_path.push_back(path.front());

    for (size_t i = 1; i < path.size(); i++) {
        const NonholonomicPos previous = corrected_path.back();
        const NonholonomicPos& current = path[i];

        const glm::vec2 previous_xz(previous.pos.x, previous.pos.z);
        const glm::vec2 current_xz(current.pos.x, current.pos.z);
        const bool vertical_segment =
            glm::distance(previous_xz, current_xz) <= eps;

        if (!vertical_segment) {
            const std::vector<SegmentWallIntersection> intersections =
                find_segment_wall_intersections(previous, current);

            for (const SegmentWallIntersection& intersection : intersections) {
                NonholonomicPos waypoint = current;
                waypoint.pos = glm::mix(previous.pos, current.pos, intersection.t);
                waypoint.pos.y = intersection.top_y;
                waypoint.theta =
                    previous.theta + angle_diff(previous.theta, current.theta) * intersection.t;

                if (glm::distance(corrected_path.back().pos, waypoint.pos) > eps &&
                    glm::distance(current.pos, waypoint.pos) > eps)
                {
                    corrected_path.push_back(waypoint);
                }
            }
        }

        corrected_path.push_back(current);
    }

    path = std::move(corrected_path);
}

NonholonomicAStar::NonholonomicAStar(
    OccupancyGrid3D& occupancy_grid, 
    const NonholonomicAStarDesc& desc,
    UnimpendedPathFinder& unimpened_path_finder,
    Footprint& footprint)
    :   m_params(desc),
        m_grid(&occupancy_grid),
        m_unimpened_path_finder(&unimpened_path_finder),
        m_footprint(&footprint),
        m_plain_astar(occupancy_grid, AStar::AStarDesc{
            .max_step_up = desc.max_step_up,
            .max_drop = desc.max_drop,
            .max_y_diff = desc.max_y_diff,
            .iteration_limit = desc.iteration_limit,
            .allow_diagonal_moves = desc.allow_diagonal_moves,
            .allow_flying_over_precepices = desc.allow_flying_over_precipices
        }) {}

std::vector<NonholonomicPos> NonholonomicAStar::simulate_motion(NonholonomicPos start, int steer, int direction)
{
    LOG_METHOD();

    steer = std::clamp(steer, -1, 1);
    direction = (direction < 0) ? -1 : 1; // only -1 or +1

    float delta = 0.0f;
    if (steer != 0) delta = -steer * m_params.max_steer;

    std::vector<NonholonomicPos> out;
    out.reserve(m_params.integration_steps);

    glm::vec3 p = start.pos;
    float yaw   = start.theta;

    const float ds = m_params.motion_simulation_dist / float(m_params.integration_steps);
    const float ds_signed = ds * float(direction);
    const float eps = 1e-6f;

    for (int i = 0; i < m_params.integration_steps; ++i) {
        if (std::abs(delta) < eps) {
            // straight (forward or reverse)
            p.x += ds_signed * std::cos(yaw);
            p.z += ds_signed * std::sin(yaw);
        } else {
            // exact circular arc integration (forward or reverse)
            float tanD = std::tan(delta);
            // (tanD won't be ~0 here because of the eps check above)
            float R = m_params.wheel_base / tanD;   // signed radius
            float yaw0 = yaw;
            float dYaw = ds_signed / R;    // signed
            yaw += dYaw;

            p.x += R * (std::sin(yaw) - std::sin(yaw0));
            p.z += R * (-std::cos(yaw) + std::cos(yaw0));
        }

        NonholonomicPos s = start;
        s.pos = p;
        s.theta = yaw;
        s.steer = steer;
        s.dir = direction;
        out.push_back(s);
    }

    return out;
}

bool NonholonomicAStar::almost_equal(
        NonholonomicPos a, 
        NonholonomicPos b, 
        float max_goal_position_error, 
        float max_goal_heading_error_radians, 
        bool allow_flying_over_precipices) {        
    LOG_NAMED("NonholonomicAStar");

    if (allow_flying_over_precipices) {
        a.pos.y = 0;
        b.pos.y = 0;
    }    
    
    float dist = glm::distance(a.pos, b.pos);
    float theta_diff = std::abs(angle_diff(a.theta, b.theta));
    
    bool almost_equal_pos = dist <= max_goal_position_error;
    bool almost_equal_angle = theta_diff <= max_goal_heading_error_radians;

    return almost_equal_pos && almost_equal_angle;
}

void NonholonomicAStar::record_motion(
    const NonholonomicPos& start,
    std::span<const NonholonomicPos> samples,
    MotionTraceKind kind)
{
    const auto limit = m_params.max_motion_trace_segments;
    if (limit == 0) {
        return;
    }

    auto& trace = m_state.motion_trace;
    glm::vec3 previous = start.pos;
    for (const NonholonomicPos& sample : samples) {
        if (previous != sample.pos) {
            if (trace.segments.size() == limit) {
                trace.truncated = true;
                break;
            }
            trace.segments.push_back({previous, sample.pos, kind});
        }
        previous = sample.pos;
    }
}

void NonholonomicAStar::remove_selected_trace() {
    if (m_selected_trace.empty()) {
        return;
    }

    std::ranges::sort(m_selected_trace, {}, &TraceRange::begin);
    auto& segments = m_state.motion_trace.segments;
    auto kept = segments.begin();
    auto remaining = segments.begin();
    for (const TraceRange& range : m_selected_trace) {
        const auto first_to_remove = segments.begin() + range.begin;
        kept = kept == remaining
            ? first_to_remove
            : std::move(remaining, first_to_remove, kept);
        remaining = segments.begin() + range.end;
    }
    kept = std::move(remaining, segments.end(), kept);
    segments.erase(kept, segments.end());
    m_selected_trace.clear();
}

std::vector<NonholonomicPos> NonholonomicAStar::reconstruct_path(
    const ClosedStates& closed_heap,
    NonholonomicPos pos)
{
    LOG_METHOD();

    std::vector<std::vector<NonholonomicPos>> segments;
    std::vector<TraceRange> selected_trace;
    NonholonomicPos cur_pos = pos;
    NonholonomicPos start_pos;

    while (true) {
        const auto cur_key = state_key(cur_pos);

        auto it = closed_heap.find(cur_key);

        if (it == closed_heap.end())
            return {};
            
        const NonholonomicAStarCell& cur_cell = it->second;

        if (cur_cell.no_parent) {
            start_pos = cur_pos;
            break;
        }

        if (!cur_cell.simulated_motion.empty())
            segments.push_back(cur_cell.simulated_motion);
        else
            segments.push_back({cur_cell.pos});

        if (cur_cell.trace_begin != cur_cell.trace_end) {
            selected_trace.push_back({cur_cell.trace_begin, cur_cell.trace_end});
        }
        
        cur_pos = cur_cell.came_from;
    }

    std::vector<NonholonomicPos> path;
    path.push_back(start_pos);

    for (auto segment_it = segments.rbegin(); segment_it != segments.rend(); ++segment_it) {
        path.insert(path.end(), segment_it->begin(), segment_it->end());
    }

    std::vector<NonholonomicPos> grounded_path = path;
    if (m_grid->adjust_to_ground(
            grounded_path,
            m_params.max_step_up,
            m_params.max_drop,
            m_params.max_y_diff,
            m_params.allow_flying_over_precipices))
    {
        path = std::move(grounded_path);
    }

    insert_y_transition_points(path);
    insert_wall_avoidance_points(path);
    insert_y_transition_points(path);

    m_selected_trace = std::move(selected_trace);
    return path;
}

NonholonomicAStar::StateKey NonholonomicAStar::state_key(const NonholonomicPos& s) const {
    LOG_METHOD();

    constexpr float POS_RES = 0.5f;

    const auto ix = static_cast<int32_t>(std::floor(s.pos.x / POS_RES));
    const auto iz = static_cast<int32_t>(std::floor(s.pos.z / POS_RES));
    const auto it = discretize_angle(s.theta, m_params.num_theta_bins);
    const auto mode = m_state.state_key_mode;
    StateKey key{.pose = math_utils::pack_key(ix, iz, it)};
    if (state_key_includes_guide_index(mode) && !m_state.unimpended_astar_positions.empty()) {
        const auto guide_index = static_cast<uint32_t>(s.dubins_segment_id);
        key.history = static_cast<uint64_t>(guide_index) << 1;
    }
    if (state_key_includes_direction(mode) && s.dir < 0) {
        key.history |= 1;
    }
    return key;
}

float NonholonomicAStar::angle_diff(float a, float b) {
    // LOG_NAMED("NonholonomicAStar");

    constexpr float pi = std::numbers::pi_v<float>;
    float d = std::fmod(b - a, 2.0f * pi);
    if (d <= -pi) d += 2.0f * pi;
    if (d >   pi) d -= 2.0f * pi;
    return d;
}

// DistToPathData NonholonomicAStar::max_unimpended_dist_to_path(glm::vec3 pos, std::vector<glm::ivec3>& path, int start_id, glm::vec3 last_pos, bool replace_last_pos) {
//     LOG_METHOD();

//     int id = -1;
//     float max_dist = 0;

//     glm::vec3 cur_pos = (glm::vec3)pos;
//     for (int i = start_id; i < path.size(); i++) {
//         glm::vec3 path_pos = m_grid->voxel_center_world_pos(path[i]);

// //         if (replace_last_pos && i == path.size() - 1)
// //             path_pos = last_pos;
            

// //         path_pos.y = cur_pos.y;

//         std::vector<glm::vec3> line = {cur_pos, path_pos};

//         std::vector<glm::ivec3> ground_positions;
//         if (!m_grid->get_ground_positions(
//                 line, 
//                 ground_positions, 
//                 m_params.max_step_up, 
//                 m_params.max_drop, 
//                 m_params.max_y_diff,
//                 m_params.allow_flying_over_precipices)) {
//             continue;
//         }
        
//         id = i;
//         max_dist = glm::distance(cur_pos, path_pos); 
//     }

//     return DistToPathData{
//         .dist = max_dist,
//         .id = id
//     };
// }

int NonholonomicAStar::discretize_angle(float value, int num_bins) {
    LOG_NAMED("NonholonomicAStar");

    if (num_bins <= 0) return 0;

    const float TWO_PI = 6.2831853071795864769f;

    float a = std::fmod(value, TWO_PI);
    if (a < 0.0f) a += TWO_PI;

    float t = a / TWO_PI;
    int bin = (int)std::floor(t * num_bins + 0.5f);
    bin %= num_bins;                     
    return bin;
}

float NonholonomicAStar::advance_guide_index(
    NonholonomicPos& new_pos,
    int parent_guide_index) const
{
    const int last_target_id = static_cast<int>(m_state.unimpended_astar_positions.size()) - 1;
    new_pos.dubins_segment_id = std::clamp(parent_guide_index, 0, last_target_id);
    const float distance = math_utils::horizontal_distance(
        new_pos.pos,
        m_state.unimpended_astar_positions[new_pos.dubins_segment_id].pos
    );
    if (new_pos.dubins_segment_id < last_target_id &&
        distance <= m_params.unimpended_waypoint_reached_radius) {
        ++new_pos.dubins_segment_id;
    }
    return distance;
}

float NonholonomicAStar::get_nonholonomic_f(
    NonholonomicPos& new_pos,
    NonholonomicPos end_pos,
    int parent_guide_index,
    std::optional<float> distance_to_waypoint)
{
    LOG_METHOD();
    const ScopedAvgTimer timer(m_search_profile ? &m_search_profile->heuristic : nullptr);

    if (m_state.unimpended_astar_positions.empty()) {
        return math_utils::horizontal_distance(new_pos.pos, end_pos.pos);
    }
    if (!distance_to_waypoint) {
        distance_to_waypoint = advance_guide_index(new_pos, parent_guide_index);
    }
    const float dist_to_unimpended_pos = *distance_to_waypoint;
    const int last_target_id = static_cast<int>(m_state.unimpended_astar_positions.size()) - 1;

    float f = 0.0f;
    if (new_pos.dubins_segment_id < static_cast<int>(m_state.dubins_distance_to_end.size()))
        f = m_state.dubins_distance_to_end[new_pos.dubins_segment_id];

    if (new_pos.dubins_segment_id >= last_target_id) {
        std::vector<NonholonomicPathElement> dubins_path;

        if (m_params.allow_flying_over_precipices)  {
            NonholonomicPos pos1 = new_pos;
            NonholonomicPos pos2 = m_state.unimpended_astar_positions[new_pos.dubins_segment_id];

            pos1.pos.y = 0;
            pos2.pos.y = 0;

            dubins_path = ReedsShepp::get_optimal_path(pos1, pos2, m_params.min_radius);
        }
        else {
            dubins_path = ReedsShepp::get_optimal_path(new_pos, 
                m_state.unimpended_astar_positions[new_pos.dubins_segment_id], m_params.min_radius);
        }
        
        f += ReedsShepp::get_length(dubins_path) * m_params.min_radius;
        m_state.reeds_shepp_shot_requested = true;

    } else if ((new_pos.dubins_segment_id > 0 && m_state.dubins_distance_to_end[new_pos.dubins_segment_id - 1] <= 2.0f) ||
               dist_to_unimpended_pos <= 2.0f) {
        f += dist_to_unimpended_pos;
    }
    else{
        std::vector<NonholonomicPathElement> dubins_path;

        if (m_params.allow_flying_over_precipices)  {
            NonholonomicPos pos1 = new_pos;
            NonholonomicPos pos2 = m_state.unimpended_astar_positions[new_pos.dubins_segment_id];

            pos1.pos.y = 0;
            pos2.pos.y = 0;

            dubins_path = ReedsShepp::get_optimal_path(pos1, pos2, m_params.min_radius);
        }
        else {
            dubins_path = ReedsShepp::get_optimal_path(new_pos, 
                m_state.unimpended_astar_positions[new_pos.dubins_segment_id], m_params.min_radius);
        }

        f += ReedsShepp::get_length(dubins_path) * m_params.min_radius;
    }

    return f;
}

std::vector<glm::ivec3> NonholonomicAStar::find_unimpended_points(
    VulkanSubmitContext& submit_context,
    const PlainAstarData& astar_path_data,
    int clearance_voxels)
{
    LOG_METHOD();

    std::vector<glm::ivec4> astar_path;
    astar_path.reserve(astar_path_data.path.size());

    for (const glm::ivec3& point : astar_path_data.path) {
        astar_path.emplace_back(
            point.x,
            point.y,
            point.z,
            0
        );
    }

    return m_unimpened_path_finder->find_unimpended_path(
        submit_context,
        astar_path,
        m_params.max_step_up,
        m_params.max_drop,
        m_params.allow_flying_over_precipices,
        m_params.allow_diagonal_moves,
        0u,
        clearance_voxels
    );
}

std::vector<NonholonomicPos> NonholonomicAStar::prepare_unimpended_points(
    std::span<const glm::ivec3> reference_points,
    NonholonomicPos start_pos,
    NonholonomicPos end_pos)
{
    LOG_METHOD();

    std::vector<NonholonomicPos> unimpended_path;
    unimpended_path.reserve(reference_points.size());

    for (const glm::ivec3& point : reference_points) {
        NonholonomicPos unimpended_pos;
        unimpended_pos.pos = m_grid->voxel_center_world_pos(point);
        unimpended_pos.theta = start_pos.theta;
        unimpended_path.push_back(unimpended_pos);
    }

    if (!unimpended_path.empty()) {
        unimpended_path.front().theta = start_pos.theta;
        unimpended_path.back().theta = end_pos.theta;
    }

    return unimpended_path;
}

bool NonholonomicAStar::ground_endpoint(NonholonomicPos& pose) {
    return m_grid->adjust_to_ground(
        pose.pos,
        m_params.max_step_up,
        m_params.max_drop,
        m_params.max_y_diff,
        m_params.allow_flying_over_precipices
    );
}

Footprint::PathResult NonholonomicAStar::evaluate_motion_passability(
    const std::vector<NonholonomicPos>& motion,
    const NonholonomicPos& departure,
    AvgTimer SearchProfile::* phase)
{
    const ScopedAvgTimer timer(m_search_profile ? &((*m_search_profile).*phase) : nullptr);
    return m_footprint->evaluate_path(
        motion,
        m_params.max_step_up,
        m_params.max_drop,
        m_params.max_y_diff,
        m_params.allow_flying_over_precipices,
        m_params.max_motion_trace_segments > 0,
        &departure,
        m_search_profile ? &m_search_profile->footprint : nullptr
    );
}

void NonholonomicAStar::initialize(
    VulkanSubmitContext& submit_context,
    NonholonomicPos start_pos,
    NonholonomicPos end_pos,
    SearchObserver* observer,
    ReferencePathMode reference_path_mode,
    GoalConnectionMode goal_connection_mode,
    StateKeyMode state_key_mode)
{
    LOG_METHOD();
    m_initialize_time = AvgTimer();
    m_unimpended_path_time = AvgTimer();
    m_nonholonomic_astar_time = AvgTimer();
    m_plain_astar_time = AvgTimer();
    if (m_params.profile_search) {
        m_search_profile.emplace();
    }
    m_initialize_time.start();

    m_state = NonholonomicAStarState();
    m_grid->begin_search();
    m_selected_trace.clear();
    m_state.goal_connection_mode = goal_connection_mode;
    m_state.state_key_mode = state_key_mode;

    const bool check_body = m_footprint->checks_vehicle_bounds();
    const bool valid_start_ground = !(check_body || m_params.require_exact_goal) ||
        ground_endpoint(start_pos);
    if (!valid_start_ground ||
        (m_params.require_exact_goal && !ground_endpoint(end_pos)) ||
        (check_body && !m_footprint->is_passible(
            start_pos,
            m_params.max_step_up,
            m_params.max_drop,
            m_params.max_y_diff,
            m_params.allow_flying_over_precipices))) {
        m_state.termination = SearchTermination::invalid_endpoints;
        if (observer && !observer->reference_path_ready({})) {
            m_state.termination = SearchTermination::cancelled;
        }
        m_initialize_time.end();
        return;
    }
    
    m_state.start_pos = start_pos;
    m_state.end_pos = end_pos;
    m_params.min_radius = m_params.wheel_base / std::tan(m_params.max_steer);

    m_plain_astar_time.start();
    const auto start_cell_pos = m_grid->world_to_voxel_pos(start_pos.pos);
    const auto goal_cell_pos = m_grid->world_to_voxel_pos(end_pos.pos);
    const auto voxel = m_grid->voxel_size();
    int clearance = static_cast<int>(std::ceil(
        std::max(0.0f, m_params.reference_clearance_m) / std::min(voxel.x, voxel.z)
    ));
    m_state.plain_astar_path = m_plain_astar.find_path(start_cell_pos, goal_cell_pos, clearance);
    if (clearance > 0 && m_state.plain_astar_path.path.empty()) {
        // A narrow passage or a marker beside a wall may need the unpadded reference.
        clearance = 0;
        m_state.plain_astar_path = m_plain_astar.find_path(start_cell_pos, goal_cell_pos);
    }
    m_plain_astar_time.end();

    if (observer && !observer->reference_path_ready(m_state.plain_astar_path.path)) {
        m_state.termination = SearchTermination::cancelled;
        m_initialize_time.end();
        return;
    }

    // logger().log() << std::to_string(m_state.plain_astar_path.path.size()) << "\n";

    if (m_state.plain_astar_path.path.empty() && !m_params.require_exact_goal) {
        m_state.termination = SearchTermination::no_reference;
        m_initialize_time.end();
        return;
    }
    
    if (m_state.plain_astar_path.reached_precipice) {
        glm::vec3 pos = m_grid->voxel_center_world_pos(m_state.plain_astar_path.path.back());
        glm::vec3 dir_to_end = glm::normalize(end_pos.pos - pos);
        float theta = std::atan2(dir_to_end.z, dir_to_end.x);
        
        end_pos.pos = pos;
        end_pos.theta = theta;
    }

    std::vector<glm::ivec3> shortcut_points;
    std::span<const glm::ivec3> reference_points = m_state.plain_astar_path.path;
    if (reference_path_mode == ReferencePathMode::unimpended) {
        m_unimpended_path_time.start();
        shortcut_points = find_unimpended_points(
            submit_context, m_state.plain_astar_path, clearance
        );
        m_unimpended_path_time.end();
        reference_points = shortcut_points;
    }

    if (reference_path_mode != ReferencePathMode::none) {
        m_state.unimpended_astar_positions = prepare_unimpended_points(
            reference_points,
            start_pos,
            end_pos
        );
    }

    const float desired_distance_from_last = 5.0f;
    const float min_segment_length = 2.0f;

    if (m_state.unimpended_astar_positions.size() >= 2) {
        NonholonomicPos& previous_pos =
            m_state.unimpended_astar_positions[m_state.unimpended_astar_positions.size() - 2];
        NonholonomicPos& last_pos =
            m_state.unimpended_astar_positions[m_state.unimpended_astar_positions.size() - 1];

        const glm::vec3 segment = last_pos.pos - previous_pos.pos;
        const float segment_length = glm::length(segment);

        if (segment_length > desired_distance_from_last) {
            NonholonomicPos intermediate_pos = last_pos;

            const float previous_to_intermediate_length =
                segment_length - desired_distance_from_last;

            if (previous_to_intermediate_length < min_segment_length ||
                desired_distance_from_last < min_segment_length)
            {
                intermediate_pos.pos = (previous_pos.pos + last_pos.pos) * 0.5f;
            } else {
                intermediate_pos.pos =
                    last_pos.pos - glm::normalize(segment) * desired_distance_from_last;
            }

            m_state.unimpended_astar_positions.insert(
                m_state.unimpended_astar_positions.end() - 1,
                intermediate_pos
            );
        }
    }

    const auto waypoint_count = m_state.unimpended_astar_positions.size();
    if (waypoint_count > 1) {
        m_state.dubins_segment_lengths.reserve(waypoint_count - 1);
    }

    for (std::size_t i = 0; i + 1 < waypoint_count; ++i) {
        NonholonomicPos cur_pos = m_state.unimpended_astar_positions[i];
        NonholonomicPos next_pos = m_state.unimpended_astar_positions[i+1];

        float dist = glm::distance(cur_pos.pos, next_pos.pos);
        if (dist > 2.0f) {
            std::vector<NonholonomicPathElement> dubins_path = ReedsShepp::get_optimal_dubins_path(
                cur_pos, next_pos, m_params.min_radius);
            dist = ReedsShepp::get_length(dubins_path) * m_params.min_radius;
        }

        m_state.dubins_segment_lengths.push_back(dist);
    }

    for (std::size_t i = 1; i + 1 < waypoint_count; ++i) {
        
        glm::vec3 dir = glm::normalize(
            m_state.unimpended_astar_positions[i].pos - 
            m_state.unimpended_astar_positions[i-1].pos
        );
        m_state.unimpended_astar_positions[i].theta = std::atan2(dir.z, dir.x);
    }

    m_state.dubins_distance_to_end = std::vector<float>(m_state.dubins_segment_lengths.size(), 0.0f);
    float cur = 0.0f;
    for (int i = (int)m_state.dubins_segment_lengths.size() - 1; i >= 0; --i) {
        cur += m_state.dubins_segment_lengths[i];
        m_state.dubins_distance_to_end[i] = cur; 
    }

    if (observer && !observer->reference_waypoints_ready(m_state.unimpended_astar_positions)) {
        m_state.termination = SearchTermination::cancelled;
        m_initialize_time.end();
        return;
    }

    start_search_frontier();
    m_initialize_time.end();
}

void NonholonomicAStar::start_search_frontier() {
    m_state.pq = {};
    m_state.closed_heap.clear();
    m_state.g_score.clear();
    m_state.counter = 0;
    m_state.reeds_shepp_shot_requested = m_params.force_reeds_shepp_shot;
    m_state.termination = SearchTermination::not_finished;

    NonholonomicAStarCell start_cell;
    start_cell.pos = m_state.start_pos;
    start_cell.g = 0;
    start_cell.f = 99999999;
    m_state.pq.push(std::move(start_cell));
}

bool NonholonomicAStar::try_reeds_shepp_shot(
    NonholonomicPos& start,
    NonholonomicPos& end,
    std::vector<NonholonomicPos>& out_path,
    std::optional<NonholonomicPos> previous_pos,
    ShotDirectionPolicy directions)
{
    LOG_METHOD();
    const ScopedAvgTimer timer(m_search_profile ? &m_search_profile->shot : nullptr);

    if (m_params.require_exact_goal && matches_goal_pose(start, end)) {
        const ScopedAvgTimer passability_timer(
            m_search_profile ? &m_search_profile->shot_passability : nullptr
        );
        NonholonomicPos stationary = end;
        if (m_footprint->is_passible(
                stationary,
                m_params.max_step_up,
                m_params.max_drop,
                m_params.max_y_diff,
                m_params.allow_flying_over_precipices,
                m_search_profile ? &m_search_profile->footprint : nullptr)) {
            out_path = {stationary};
            return true;
        }
    }

    const glm::vec3 voxel_size = m_grid->voxel_size();
    float line_step_world = std::min(voxel_size.x, voxel_size.z);
    if (line_step_world <= 0.0f) {
        line_step_world = m_params.reeds_shepp_step_world;
    }

    std::vector<std::vector<NonholonomicPathElement>> reeds_shepp_paths = ReedsShepp::get_all_paths(
        start,
        end,
        m_params.min_radius
    );

    if (reeds_shepp_paths.empty()) {
        return false;
    }

    auto gear_to_dir = [](Gear gear) {
        return gear == Gear::FORWARD ? 1.0f : -1.0f;
    };

    auto score_path = [&](const std::vector<NonholonomicPathElement>& path) {
        float cost = 0.0f;
        Gear previous_gear = start.dir < 0.0f ? Gear::BACKWARD : Gear::FORWARD;

        for (const NonholonomicPathElement& element : path) {
            const float segment_length = element.dist * m_params.min_radius;
            cost += segment_length;

            if (element.gear == Gear::BACKWARD) {
                cost += segment_length * (m_params.reeds_shepp_reverse_cost_multiplier - 1.0f);
            }

            if (element.gear != previous_gear) {
                cost += m_params.reeds_shepp_gear_switch_penalty;
            }
            previous_gear = element.gear;
        }

        if (previous_pos.has_value() && !path.empty()) {
            const glm::vec3 incoming = start.pos - previous_pos->pos;
            const glm::vec3 first_motion =
                glm::vec3(std::cos(start.theta), 0.0f, std::sin(start.theta)) *
                gear_to_dir(path.front().gear);

            const float incoming_len = glm::length(glm::vec2(incoming.x, incoming.z));
            const float first_motion_len = glm::length(glm::vec2(first_motion.x, first_motion.z));
            if (incoming_len > 1e-5f && first_motion_len > 1e-5f) {
                const glm::vec2 incoming_xz(incoming.x, incoming.z);
                const glm::vec2 first_motion_xz(first_motion.x, first_motion.z);
                const float alignment =
                    glm::dot(incoming_xz / incoming_len, first_motion_xz / first_motion_len);

                if (alignment < -0.5f) {
                    cost += m_params.reeds_shepp_backtrack_penalty;
                }
            }
        }

        return cost;
    };

    std::sort(
        reeds_shepp_paths.begin(),
        reeds_shepp_paths.end(),
        [&](const auto& lhs, const auto& rhs) {
            return score_path(lhs) < score_path(rhs);
        });

    for (const std::vector<NonholonomicPathElement>& reeds_shepp_path : reeds_shepp_paths) {
        if (!allows_shot_directions(reeds_shepp_path, directions)) {
            continue;
        }
        std::vector<NonholonomicPos> candidate_path = ReedsShepp::discretize_path(
            start,
            reeds_shepp_path,
            8,
            m_params.min_radius,
            std::nullopt,
            line_step_world
        );

        if (candidate_path.empty()) {
            continue;
        }

        if (m_params.require_exact_goal) {
            if (!matches_goal_pose(candidate_path.back(), end)) {
                continue;
            }
            auto& target = candidate_path.back();
            target.pos.x = end.pos.x;
            target.pos.z = end.pos.z;
            target.theta = end.theta;
        }

        Footprint::PathResult footprint_path = evaluate_motion_passability(
            candidate_path,
            start,
            &SearchProfile::shot_passability
        );

        if (!footprint_path.is_passible) {
            record_motion(start, footprint_path.checked_prefix(), MotionTraceKind::blocked);
            continue;
        }

        out_path = std::move(footprint_path.path);
        insert_y_transition_points(out_path);
        return true;
    }

    return false;
}

bool NonholonomicAStar::try_finish_with_reeds_shepp(
    NonholonomicPos& from,
    NonholonomicPos& to,
    std::optional<NonholonomicPos> previous_pos,
    ShotDirectionPolicy directions)
{
    LOG_METHOD();

    std::vector<NonholonomicPos> reeds_shepp_path;
    if (try_reeds_shepp_shot(from, to, reeds_shepp_path, previous_pos, directions)) {
        m_state.path = reconstruct_path(m_state.closed_heap, from);
        if (m_state.path.empty()) {
            return false;
        }
        if (reeds_shepp_path.size() == 1) {
            m_state.path.back().pos = reeds_shepp_path.back().pos;
            m_state.path.back().theta = reeds_shepp_path.back().theta;
        } else {
            m_state.path.insert(
                m_state.path.end(),
                reeds_shepp_path.begin() + 1,
                reeds_shepp_path.end()
            );
        }
        return true;
    }
    return false;
}

bool NonholonomicAStar::find_nonholomic_path_step() {
    return search_step(false, m_params.iteration_limit);
}

bool NonholonomicAStar::search_step(bool forward_only, int expansion_limit) {
    LOG_METHOD();

    if (m_state.pq.empty()) {
        if (m_state.termination == SearchTermination::not_finished) {
            m_state.termination = SearchTermination::frontier_exhausted;
        }
        return true;
    }

    NonholonomicAStarCell candidate = m_state.pq.top();
    m_state.pq.pop();

    const auto cur_key = state_key(candidate.pos);
    const auto best_score = m_state.g_score.find(cur_key);
    if (best_score != m_state.g_score.end() && candidate.g > best_score->second) {
        return false;
    }

    if (m_state.counter >= expansion_limit) {
        m_state.termination = SearchTermination::expansion_limit;
        return true;
    }

    auto [closed, inserted] = m_state.closed_heap.try_emplace(cur_key, std::move(candidate));
    if (!inserted) {
        return false;
    }

    auto& cur_cell = closed->second;
    if (!cur_cell.no_parent) {
        cur_cell.trace_begin = m_state.motion_trace.segments.size();
        record_motion(cur_cell.came_from, cur_cell.simulated_motion, MotionTraceKind::explored);
        cur_cell.trace_end = m_state.motion_trace.segments.size();

        if (m_params.track_explored_paths) {
            const glm::vec3 lift(0.0f, 0.2f, 0.0f);
            m_state.explored_paths.push_back({
                .p0 = cur_cell.pos.pos + lift,
                .p1 = cur_cell.came_from.pos + lift
            });
        }
    }

    const bool near_goal = almost_equal(
        cur_cell.pos,
        m_state.end_pos,
        m_params.max_goal_position_error,
        m_params.max_goal_heading_error_radians,
        m_params.allow_flying_over_precipices
    );
    const bool accept_near_goal = near_goal && !m_params.require_exact_goal;
    if (accept_near_goal) {
        m_state.path = reconstruct_path(m_state.closed_heap, cur_cell.pos);
        m_state.termination = m_state.path.empty()
            ? SearchTermination::error
            : SearchTermination::found;
        if (!m_params.use_reed_shepps_fallback) {
            return true;
        }
    }

    const int shot_interval = m_params.try_reeds_shepp_interval;
    const bool periodic_shot = m_params.use_reed_shepps_fallback &&
        (!m_params.require_exact_goal || m_state.counter != 0) &&
        shot_interval > 0 && m_state.counter % shot_interval == 0;
    const bool early_shot = m_state.goal_connection_mode == GoalConnectionMode::normal &&
        (periodic_shot || m_state.reeds_shepp_shot_requested);
    if (near_goal || early_shot) {
        m_state.reeds_shepp_shot_requested = false;
        std::optional<NonholonomicPos> previous;
        if (!cur_cell.no_parent) {
            previous = cur_cell.came_from;
        }
        auto directions = ShotDirectionPolicy::unrestricted;
        if (forward_only) {
            directions = cur_cell.no_parent
                ? ShotDirectionPolicy::single_direction
                : ShotDirectionPolicy::forward_only;
        }
        if (try_finish_with_reeds_shepp(cur_cell.pos, m_state.end_pos, previous, directions)) {
            m_state.termination = SearchTermination::found;
            return true;
        }
        if (accept_near_goal) {
            return true;
        }
    }

    const auto parent_guide_index = cur_cell.pos.dubins_segment_id;
    const bool key_uses_guide = state_key_includes_guide_index(m_state.state_key_mode) &&
        !m_state.unimpended_astar_positions.empty();
    for (int dir : {-1, 1}) {
        if (forward_only && dir < 0) {
            continue;
        }
        for (int steer = -1; steer <= 1; ++steer) {
            const auto motion = simulate_motion(cur_cell.pos, steer, dir);
            if (motion.empty()) {
                continue;
            }

            auto footprint_path = evaluate_motion_passability(
                motion,
                cur_cell.pos,
                &SearchProfile::primitive_passability
            );
            if (!footprint_path.is_passible) {
                record_motion(
                    cur_cell.pos, footprint_path.checked_prefix(), MotionTraceKind::blocked
                );
                continue;
            }

            auto new_pos = footprint_path.path.back();
            new_pos.steer = steer;
            new_pos.dir = dir;
            std::optional<float> distance_to_waypoint;
            if (key_uses_guide) {
                distance_to_waypoint = advance_guide_index(new_pos, parent_guide_index);
            }
            const auto new_key = state_key(new_pos);
            if (m_state.closed_heap.contains(new_key)) {
                continue;
            }

            float motion_dist = 0.0f;
            for (std::size_t i = 1; i < footprint_path.path.size(); ++i) {
                motion_dist += math_utils::horizontal_distance(
                    footprint_path.path[i - 1].pos,
                    footprint_path.path[i].pos
                );
            }
            const float new_g = cur_cell.g + motion_dist;
            const auto previous_cost = m_state.g_score.find(new_key);
            if (previous_cost != m_state.g_score.end() && previous_cost->second <= new_g) {
                continue;
            }
            m_state.g_score[new_key] = new_g;

            NonholonomicAStarCell new_cell;
            new_cell.pos = new_pos;
            new_cell.came_from = cur_cell.pos;
            new_cell.simulated_motion = std::move(footprint_path.path);
            new_cell.no_parent = false;
            new_cell.g = new_g;
            new_cell.f = new_g + get_nonholonomic_f(
                new_cell.pos,
                m_state.end_pos,
                parent_guide_index,
                distance_to_waypoint
            );
            m_state.pq.push(std::move(new_cell));
        }
    }
    ++m_state.counter;
    return false;
}

bool NonholonomicAStar::find_nonholomic_path(
    SearchObserver* observer,
    MotionDirectionPolicy direction_policy)
{
    LOG_METHOD();

    m_nonholonomic_astar_time.start();
    if (observer && !observer->continue_search(0, m_state.motion_trace, false)) {
        m_state.termination = SearchTermination::cancelled;
        m_nonholonomic_astar_time.end();
        return false;
    }
    constexpr int forward_expansion_limit = 256;
    bool forward_only = direction_policy == MotionDirectionPolicy::prefer_forward &&
        m_state.termination == SearchTermination::not_finished && m_params.iteration_limit > 1;
    int expansion_limit = forward_only
        ? std::min(forward_expansion_limit, m_params.iteration_limit - 1)
        : m_params.iteration_limit;
    uint64_t previous_pass_expansions = 0;
    while (true) {
        const auto previous_count = m_state.counter;
        const bool finished = search_step(forward_only, expansion_limit);
        const bool should_retry = forward_only && finished &&
            (m_state.termination == SearchTermination::frontier_exhausted ||
             m_state.termination == SearchTermination::expansion_limit);
        const auto total_expansions = previous_pass_expansions + m_state.counter;
        if ((finished || m_state.counter != previous_count) && observer &&
            !observer->continue_search(
                total_expansions,
                m_state.motion_trace,
                finished && !should_retry)) {
            m_state.counter = total_expansions;
            m_state.termination = SearchTermination::cancelled;
            m_nonholonomic_astar_time.end();
            return false;
        }
        if (should_retry) {
            // Both attempts share the same reference, voxel cache and total expansion budget.
            previous_pass_expansions = total_expansions;
            expansion_limit = m_params.iteration_limit - static_cast<int>(total_expansions);
            start_search_frontier();
            forward_only = false;
            continue;
        }
        if (finished) {
            m_state.counter = total_expansions;
            break;
        }
    }
    remove_selected_trace();
    m_nonholonomic_astar_time.end();
    return true;
}

OccupancyGrid3D& NonholonomicAStar::occupancy_grid() noexcept {
    return *m_grid;
}

NonholonomicAStar::NonholonomicAStarState& NonholonomicAStar::state() noexcept {
    return m_state;
}

const std::optional<NonholonomicAStar::SearchProfile>&
NonholonomicAStar::search_profile() const noexcept {
    return m_search_profile;
}

float NonholonomicAStar::total_time_ms() {
    return initialize_time_ms() + nonholonomic_astar_time_ms();
}

float NonholonomicAStar::initialize_time_ms() {
    return static_cast<float>(m_initialize_time.total_ms());
}

float NonholonomicAStar::nonholonomic_astar_time_ms() {
    return static_cast<float>(m_nonholonomic_astar_time.total_ms());
}

float NonholonomicAStar::plain_astar_time_ms() {
    return static_cast<float>(m_plain_astar_time.total_ms());
}

float NonholonomicAStar::unimpended_path_time_ms() {
    return static_cast<float>(m_unimpended_path_time.total_ms());
}

float NonholonomicAStar::is_solid_time_ms() {
    return m_grid ? m_grid->is_solid_time_ms() : 0.0f;
}

uint32_t NonholonomicAStar::is_solid_count() {
    return m_grid ? m_grid->solid_check_count() : 0;
}
