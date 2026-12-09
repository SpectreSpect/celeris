#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <thread>
#include <vector>

#include "../a_star/nonholonomic_a_star.h"
#include "../a_star/occupancy_grid_3d.h"
#include "../a_star/footprint/footprint.h"
#include "../a_star/path_intersection_detector.h"
#include "../a_star/unimpended_path_finder.h"
#include "vehicle_geometry.h"
#include "../utils/avg_timer.h"
#include "../vulkan_self/logger/logger_header.h"

class ComputePassManager;
class ManagerBundle;
class VulkanEngine;
class VulkanSubmitContext;
class VoxelGrid;

class PathPlanner {
public:
    _XCLASS_NAME(PathPlanner);

    struct Desc {
        uint32_t unimpended_window_size = 64;
        uint32_t max_unimpended_astar_points = 4096;
        uint32_t footprint_samples = 5; //5
        uint32_t footprint_horizontal_inflation = 1;
        uint32_t footprint_vertical_inflation = 1;
        Footprint::CollisionMode footprint_collision = Footprint::CollisionMode::centerline;
        NonholonomicAStar::NonholonomicAStarDesc nonholonomic_astar;
        bool publish_search_progress = false;
        bool batch_chunk_reads = false;
    };

    struct PathPlannerResult {
        PlainAstarData plain_astar_path;
        std::vector<NonholonomicPos> nonholonomic_astar_path;
        std::vector<LineInstance> explored_paths;
        MotionTrace motion_trace;
        // Prepared reference waypoints in planner-local metres, in either reference path mode.
        std::vector<NonholonomicPos> unimpended_path;
        AvgTimer total_path_finding_time;
        float total_time_ms = 0.0f;
        float initialize_time_ms = 0.0f;
        float plain_astar_time_ms = 0.0f;
        float unimpended_path_time_ms = 0.0f;
        float nonholonomic_astar_time_ms = 0.0f;
        float is_solid_time_ms = 0.0f;
        uint32_t is_solid_count = 0;
        uint64_t generation = 0;
        uint64_t request_id = 0;
        std::string error;
        SearchTermination termination = SearchTermination::not_finished;
        // States whose motion primitives were expanded. A direct shot from the start counts zero.
        uint64_t expanded_states = 0;
        OccupancyGrid3D::ChunkReadbacks chunk_readbacks;
        std::optional<NonholonomicAStar::SearchProfile> nonholonomic_profile;
    };

    struct SearchProgress {
        uint64_t request_id = 0;
        uint64_t expanded_states = 0;
        std::optional<std::vector<glm::ivec3>> reference_path;
        std::vector<TracedMotionSegment> segments;
        bool trace_truncated = false;
        bool finished = false;
        std::optional<std::vector<NonholonomicPos>> reference_waypoints;
    };

    PathPlanner(
        VulkanEngine& engine,
        VulkanSubmitContext& submit_context,
        ManagerBundle& manager_bundle,
        VoxelGrid& voxel_grid,
        PathIntersectionDetector& path_intersection_detector,
        const VehicleGeometry& vehicle_geometry,
        const Desc& desc
    );

    PathPlanner(
        VulkanEngine& engine,
        VulkanSubmitContext& submit_context,
        ComputePassManager& compute_pass_manager,
        VoxelGrid& voxel_grid,
        PathIntersectionDetector& path_intersection_detector,
        const VehicleGeometry& vehicle_geometry,
        const Desc& desc);
    ~PathPlanner() noexcept;

    PathPlanner(const PathPlanner&) = delete;
    PathPlanner& operator=(const PathPlanner&) = delete;
    PathPlanner(PathPlanner&&) = delete;
    PathPlanner& operator=(PathPlanner&&) = delete;

    void start(VulkanSubmitContext&& submit_context);
    void stop() noexcept;

    /*
        Prepare a frozen map while the planner is idle. Subsequent requests use
        only the supplied raw chunks, including listed empty chunks. Keep the
        underlying map fixed until replacing the snapshot or clearing the cache.
        After a failed preload, prepare another snapshot or clear the cache before
        submitting a request.
    */
    void preload_occupancy_chunks(std::span<const glm::ivec3> positions);

    // Discard the snapshot and restore live readback for future requests.
    void clear_occupancy_cache();

    uint64_t request_path_replan(
        NonholonomicPos start_pos,
        NonholonomicPos goal_pos,
        ReferencePathMode reference_path_mode = ReferencePathMode::unimpended,
        GoalConnectionMode goal_connection_mode = GoalConnectionMode::normal,
        MotionDirectionPolicy direction_policy = MotionDirectionPolicy::allow_reverse,
        StateKeyMode state_key_mode = StateKeyMode::pose);

    // Applies to planners with live progress enabled. Zero lets an active search run full speed.
    void set_search_speed(uint32_t expansions_per_second);

    /*
        Drain pending path samples and the reference for this request. The plain A* voxel path
        and prepared reference waypoints in planner-local metres are published separately.
        Counters describe the most recent publication. A stale ID returns an empty result.
        The final result contains the trimmed trace and supersedes these display deltas.
        Stopping also marks progress finished and may leave the request without a result.
    */
    SearchProgress take_search_progress(uint64_t request_id);

    bool request_is_path_impended(VulkanSubmitContext& submit_context);

    bool request_adjust_to_ground(
        glm::vec3& output,
        int max_step_up = 500,
        int max_drop = 500,
        int max_y_diff = -1,
        bool allow_flying_over_precepices = true,
        uint32_t* status = nullptr
    );
    bool request_adjust_to_ground(
        std::vector<glm::vec3>& output,
        int max_step_up = 500,
        int max_drop = 500,
        int max_y_diff = -1,
        bool allow_flying_over_precepices = true
    );
    bool request_get_ground_positions(
        const std::vector<glm::vec3>& polyline,
        std::vector<glm::ivec3>& output,
        int max_step_up = 500,
        int max_drop = 500,
        int max_y_diff = -1,
        bool allow_flying_over_precepices = false
    );
    bool request_is_solid(glm::ivec3 voxel_pos);
    bool request_is_solid_world(glm::vec3 point);
    glm::vec3 request_voxel_size();
    glm::ivec3 request_world_to_voxel_pos(const glm::vec3& point);
    glm::vec3 request_voxel_to_world_pos(const glm::ivec3& voxel_pos);
    glm::vec3 request_voxel_center_world_pos(const glm::ivec3& voxel_pos);
    Footprint& footprint() noexcept;

    PathPlannerResult request_result_snapshot() const;
    uint64_t request_result_generation() const noexcept;
    bool request_has_path() const;
    bool request_has_pending_replan() const;
    bool request_is_planning() const noexcept;
    uint64_t request_replan_request_count() const noexcept;
    uint64_t request_replan_start_count() const noexcept;

private:
    class LiveSearch;

    UnimpendedPathFinder m_unimpended_path_finder;
    PathIntersectionDetector* m_path_intersection_detector = nullptr;
    OccupancyGrid3D m_occupancy_grid;
    Footprint m_footprint;
    NonholonomicAStar m_planner;

    mutable std::mutex m_result_mutex;
    PathPlannerResult m_result;

    std::mutex m_planning_mutex;
    std::mutex m_occupancy_grid_mutex;
    mutable std::mutex m_request_mutex;
    std::condition_variable m_request_cv;
    std::thread m_thread;
    bool m_running = false;
    bool m_replan_requested = false;
    bool m_publish_search_progress;
    uint32_t m_search_speed = 0;
    SearchProgress m_search_progress;
    std::atomic_bool m_is_planning = false;
    std::atomic<uint64_t> m_replan_request_count = 0;
    std::atomic<uint64_t> m_replan_start_count = 0;
    NonholonomicPos m_requested_start;
    NonholonomicPos m_requested_goal;
    ReferencePathMode m_requested_reference_path_mode = ReferencePathMode::unimpended;
    GoalConnectionMode m_requested_goal_connection_mode = GoalConnectionMode::normal;
    MotionDirectionPolicy m_requested_direction_policy = MotionDirectionPolicy::allow_reverse;
    StateKeyMode m_requested_state_key_mode = StateKeyMode::pose;

    void planner_loop(VulkanSubmitContext submit_context);
    void plan_path(
        VulkanSubmitContext& submit_context,
        NonholonomicPos start_pos,
        NonholonomicPos goal_pos,
        ReferencePathMode reference_path_mode,
        GoalConnectionMode goal_connection_mode,
        MotionDirectionPolicy direction_policy,
        StateKeyMode state_key_mode,
        uint64_t request_id);

    // The caller holds m_request_mutex.
    bool is_latest_search(uint64_t request_id) const noexcept;

    void publish_result(PathPlannerResult result);

    void publish_error(uint64_t request_id, const char* message);

    std::vector<glm::vec3> current_path_points() const;
};
