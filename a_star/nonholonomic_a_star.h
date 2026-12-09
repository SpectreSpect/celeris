#pragma once
#include <glm/glm.hpp>
#include <glm/gtc/epsilon.hpp>
#include <cmath>
#include <queue>
#include <algorithm>
#include <chrono>
#include <numbers>
#include <chrono>
#include <cstddef>
#include <functional>
#include <vector>
#include <cstdint>
#include <optional>
#include <span>
#include <unordered_map>

#include "../renderer/lines/line_instance.h"
#include "footprint/footprint.h"
#include "../utils/avg_timer.h"
#include "a_star_structures.h"
#include "goal_connection_mode.h"
#include "motion_direction_policy.h"
#include "motion_trace.h"
#include "reference_path_mode.h"
#include "state_key_mode.h"
#include "../math_utils.h"
#include "a_star.h"


#include "../vulkan_self/logger/logger_header.h"

class VoxelGrid;
class VulkanSubmitContext;
class UnimpendedPathFinder;

enum class SearchTermination {
    not_finished,
    found,
    frontier_exhausted,
    expansion_limit,
    invalid_endpoints, // Could not ground the requested start or goal in exact-goal mode.
    no_reference, // Plain A* returned no guide and the selected mode requires one.
    error,
    cancelled
};

class NonholonomicAStar {
public:
    _XCLASS_NAME(NonholonomicAStar);
    
    struct NonholonomicAStarParams {
        float wheel_base = 4.29f;
        float max_steer = 0.6;
        float min_radius = 0.0f;
        float integration_steps = 8;
        float motion_simulation_dist = 1.5f;
        float reeds_shepp_step_world = 0.10f;
        int try_reeds_shepp_interval = 100;
        int num_theta_bins = 128;
        bool use_reed_shepps_fallback = false;
        bool force_reeds_shepp_shot = false;
        bool allow_flying_over_precipices = true;
        bool allow_diagonal_moves = true;
        // int iteration_limit = 20000;
        int iteration_limit = 5000;
        bool track_explored_paths = true;
        std::size_t max_motion_trace_segments = 0; // Zero disables the sampled motion trace.
        bool require_exact_goal = false; // Require a feasible connector to the given X/Z and yaw.
        int max_step_up = 1;
        int max_drop = 1;
        int max_y_diff = 2;
        float max_goal_position_error = 0.7f;
        float max_goal_heading_error_radians = 0.3f;
        float reeds_shepp_reverse_cost_multiplier = 3.0f;
        float reeds_shepp_gear_switch_penalty = 5.0f;
        float reeds_shepp_backtrack_penalty = 10.0f;
        float unimpended_waypoint_reached_radius = 2.0f;
        float reference_clearance_m = 0.0f;
        bool profile_search = false;
    };

    struct SearchProfile {
        AvgTimer shot;
        AvgTimer shot_passability; // Included in shot.
        AvgTimer primitive_passability;
        AvgTimer heuristic;
        Footprint::SearchProfile footprint;
    };

    struct StateKey {
        uint64_t pose;
        // The active guide index occupies the upper bits, and reverse motion uses bit zero.
        uint64_t history = 0;

        bool operator==(const StateKey&) const = default;
    };

    struct StateKeyHash {
        std::size_t operator()(const StateKey& key) const noexcept {
            constexpr uint64_t history_multiplier = 0x9e3779b97f4a7c15ULL;
            return std::hash<uint64_t>{}(key.pose ^ (key.history * history_multiplier));
        }
    };

    using ClosedStates = std::unordered_map<StateKey, NonholonomicAStarCell, StateKeyHash>;

    struct NonholonomicAStarState {
        std::priority_queue<
            NonholonomicAStarCell, 
            std::vector<NonholonomicAStarCell>, 
            NonholonomicByPriority
        > pq;
        ClosedStates closed_heap;
        std::unordered_map<StateKey, float, StateKeyHash> g_score;
        NonholonomicPos start_pos;
        NonholonomicPos end_pos;
        std::vector<NonholonomicPos> path;
        std::vector<LineInstance> explored_paths;
        MotionTrace motion_trace;
        PlainAstarData plain_astar_path;
        std::vector<NonholonomicPos> unimpended_astar_positions;
        std::vector<float> dubins_segment_lengths;
        std::vector<float> dubins_distance_to_end;
        uint64_t counter = 0;
        GoalConnectionMode goal_connection_mode = GoalConnectionMode::normal;
        StateKeyMode state_key_mode = StateKeyMode::pose;
        bool reeds_shepp_shot_requested = false;
        SearchTermination termination = SearchTermination::not_finished;
    };

    typedef NonholonomicAStarParams NonholonomicAStarDesc;

    class SearchObserver {
    public:
        virtual ~SearchObserver() = default;

        // Called once after plain A*. An empty reference is valid.
        virtual bool reference_path_ready(std::span<const glm::ivec3> path) = 0;

        // Called after preparing the guide, before the first expansion. False requests cancellation.
        virtual bool reference_waypoints_ready(std::span<const NonholonomicPos>) {
            return true;
        }

        /*
            Called before the first expansion, after each subsequent expansion, and
            at completion. The borrowed motion trace grows until the final call.
            Return false to stop before another expansion or publishing the result.
        */
        virtual bool continue_search(
            uint64_t expanded_states,
            const MotionTrace& trace,
            bool search_finished) = 0;
    };

    NonholonomicAStar(
        OccupancyGrid3D& occupancy_grid,
        const NonholonomicAStarDesc& desc,
        UnimpendedPathFinder& unimpened_path_finder,
        Footprint& footprint
    );

    StateKey state_key(const NonholonomicPos& s) const;
    static float angle_diff(float a, float b);
    // DistToPathData max_unimpended_dist_to_path(glm::vec3 pos, std::vector<glm::ivec3>& path, int start_id = 0, glm::vec3 last_pos = glm::vec3(0, 0, 0), bool replace_last_pos = false);
    static int discretize_angle(float value, int num_bins);
    static bool almost_equal(
        NonholonomicPos a, 
        NonholonomicPos b, 
        float max_goal_position_error, 
        float max_goal_heading_error_radians,
        bool allow_flying_over_precipices);
    std::vector<NonholonomicPos> reconstruct_path(
        const ClosedStates& closed_heap,
        NonholonomicPos pos);
    std::vector<NonholonomicPos> simulate_motion(NonholonomicPos start_pos, int steer, int direction);

    enum class ShotDirectionPolicy {
        unrestricted,
        single_direction,
        forward_only
    };

    bool try_reeds_shepp_shot(
        NonholonomicPos& start,
        NonholonomicPos& end,
        std::vector<NonholonomicPos>& out_path,
        std::optional<NonholonomicPos> previous_pos = std::nullopt,
        ShotDirectionPolicy directions = ShotDirectionPolicy::unrestricted);

    bool try_finish_with_reeds_shepp(
        NonholonomicPos& from,
        NonholonomicPos& to,
        std::optional<NonholonomicPos> previous_pos = std::nullopt,
        ShotDirectionPolicy directions = ShotDirectionPolicy::unrestricted);

    std::vector<glm::ivec3> find_unimpended_points(
        VulkanSubmitContext& submit_context,
        const PlainAstarData& astar_path_data,
        int clearance_voxels);
    std::vector<NonholonomicPos> prepare_unimpended_points(
        std::span<const glm::ivec3> reference_points,
        NonholonomicPos start_pos,
        NonholonomicPos end_pos);
    
    void initialize(
        VulkanSubmitContext& submit_context,
        NonholonomicPos start_pos,
        NonholonomicPos end_pos,
        SearchObserver* observer = nullptr,
        ReferencePathMode reference_path_mode = ReferencePathMode::unimpended,
        GoalConnectionMode goal_connection_mode = GoalConnectionMode::normal,
        StateKeyMode state_key_mode = StateKeyMode::pose);
    bool find_nonholomic_path_step();

    bool find_nonholomic_path(
        SearchObserver* observer = nullptr,
        MotionDirectionPolicy direction_policy = MotionDirectionPolicy::allow_reverse);

    OccupancyGrid3D& occupancy_grid() noexcept;
    NonholonomicAStarState& state() noexcept;

    [[nodiscard]]
    const std::optional<SearchProfile>& search_profile() const noexcept;

    // DistToPathData max_unimpended_dist_to_path(glm::vec3 pos, std::vector<glm::ivec3>& path, int start_id, glm::vec3 last_pos, bool replace_last_pos);

    float total_time_ms();
    float initialize_time_ms();
    float nonholonomic_astar_time_ms();
    float plain_astar_time_ms();
    float unimpended_path_time_ms();
    float is_solid_time_ms();
    uint32_t is_solid_count();

private:
    struct TraceRange {
        std::size_t begin;
        std::size_t end;
    };

    void record_motion(
        const NonholonomicPos& start,
        std::span<const NonholonomicPos> samples,
        MotionTraceKind kind);

    void remove_selected_trace();

    void start_search_frontier();

    bool search_step(bool forward_only, int expansion_limit);

    // Returns the distance to the parent's active waypoint, before any advancement.
    float advance_guide_index(NonholonomicPos& new_pos, int parent_guide_index) const;

    float get_nonholonomic_f(
        NonholonomicPos& new_pos,
        NonholonomicPos end_pos,
        int parent_guide_index,
        std::optional<float> distance_to_waypoint);

    bool ground_endpoint(NonholonomicPos& pose);

    Footprint::PathResult evaluate_motion_passability(
        const std::vector<NonholonomicPos>& motion,
        const NonholonomicPos& departure,
        AvgTimer SearchProfile::* phase);

    struct SegmentWallIntersection {
        float t = 0.0f;
        float top_y = 0.0f;
    };

    static void insert_y_transition_points(std::vector<NonholonomicPos>& path);
    bool segment_intersects_voxel_xz(
        const NonholonomicPos& from,
        const NonholonomicPos& to,
        const glm::ivec3& voxel_pos,
        float& t_enter,
        float& t_exit
    );
    std::vector<SegmentWallIntersection> find_segment_wall_intersections(
        const NonholonomicPos& from,
        const NonholonomicPos& to
    );
    void insert_wall_avoidance_points(std::vector<NonholonomicPos>& path);

    NonholonomicAStarParams m_params;
    NonholonomicAStarState m_state;
    std::vector<TraceRange> m_selected_trace;
    OccupancyGrid3D* m_grid = nullptr;
    UnimpendedPathFinder* m_unimpened_path_finder = nullptr;
    Footprint* m_footprint = nullptr;
    AStar m_plain_astar;
    
    AvgTimer m_initialize_time;
    AvgTimer m_unimpended_path_time;
    AvgTimer m_nonholonomic_astar_time;
    AvgTimer m_plain_astar_time;
    std::optional<SearchProfile> m_search_profile;
};
