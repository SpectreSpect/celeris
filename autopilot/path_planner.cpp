#include "path_planner.h"

#include <chrono>
#include <exception>
#include <utility>

#include "../managers/manager_bundle.h"
#include "../vulkan_self/vulkan_engine.h"
#include "../vulkan_self/vulkan_submit_context.h"
#include "../voxel_grid_vulkan/voxel_grid.h"

class PathPlanner::LiveSearch final : public NonholonomicAStar::SearchObserver {
public:
    LiveSearch(PathPlanner& planner, uint64_t request_id)
        :   m_planner(planner),
            m_request_id(request_id)
    {}

    bool reference_path_ready(std::span<const glm::ivec3> path) override {
        std::lock_guard lock(m_planner.m_request_mutex);
        if (!m_planner.is_latest_search(m_request_id)) {
            return false;
        }
        m_planner.m_search_progress.reference_path.emplace(path.begin(), path.end());
        return true;
    }

    bool reference_waypoints_ready(std::span<const NonholonomicPos> waypoints) override {
        std::lock_guard lock(m_planner.m_request_mutex);
        if (!m_planner.is_latest_search(m_request_id)) {
            return false;
        }
        m_planner.m_search_progress.reference_waypoints.emplace(waypoints.begin(), waypoints.end());
        return true;
    }

    bool continue_search(
        uint64_t expanded_states,
        const MotionTrace& trace,
        bool search_finished) override
    {
        std::unique_lock lock(m_planner.m_request_mutex);
        if (!m_planner.is_latest_search(m_request_id)) {
            return false;
        }

        const auto now = Clock::now();
        const auto pending = trace.segments.size() - m_reported_segments;
        const auto period = expansion_period();
        auto& progress = m_planner.m_search_progress;
        constexpr auto publication_interval = std::chrono::milliseconds(20);
        constexpr std::size_t publication_batch_size = 1024;
        const bool update_before_wait = expanded_states != progress.expanded_states &&
            period >= publication_interval;
        if (search_finished ||
            update_before_wait ||
            pending >= publication_batch_size ||
            now - m_last_publication >= publication_interval) {
            progress.expanded_states = expanded_states;
            progress.segments.insert(
                progress.segments.end(),
                trace.segments.begin() + m_reported_segments,
                trace.segments.end()
            );
            progress.trace_truncated = trace.truncated;
            m_reported_segments = trace.segments.size();
            m_last_publication = now;
        }

        if (search_finished) {
            return true;
        }

        while (m_planner.m_search_speed != 0 && m_last_expansion_start) {
            const auto deadline = *m_last_expansion_start + expansion_period();
            if (Clock::now() >= deadline) {
                break;
            }
            m_planner.m_request_cv.wait_until(lock, deadline);
            if (!m_planner.is_latest_search(m_request_id)) {
                return false;
            }
        }

        m_last_expansion_start = Clock::now();
        return true;
    }

private:
    using Clock = std::chrono::steady_clock;

    [[nodiscard]]
    Clock::duration expansion_period() const {
        const uint32_t speed = m_planner.m_search_speed;
        if (speed == 0) {
            return Clock::duration::zero();
        }
        const std::chrono::duration<double> period(1.0 / speed);
        return std::chrono::duration_cast<Clock::duration>(period);
    }

    PathPlanner& m_planner;
    uint64_t m_request_id;
    std::size_t m_reported_segments = 0;
    Clock::time_point m_last_publication = Clock::now();
    std::optional<Clock::time_point> m_last_expansion_start;
};

PathPlanner::PathPlanner(
    VulkanEngine& engine,
    VulkanSubmitContext& submit_context,
    ManagerBundle& manager_bundle,
    VoxelGrid& voxel_grid,
    PathIntersectionDetector& path_intersection_detector,
    const VehicleGeometry& vehicle_geometry,
    const Desc& desc)
    :   PathPlanner(
            engine,
            submit_context,
            manager_bundle.compute_pass_manager(),
            voxel_grid,
            path_intersection_detector,
            vehicle_geometry,
            desc
        )
{}

PathPlanner::PathPlanner(
    VulkanEngine& engine,
    VulkanSubmitContext& submit_context,
    ComputePassManager& compute_pass_manager,
    VoxelGrid& voxel_grid,
    PathIntersectionDetector& path_intersection_detector,
    const VehicleGeometry& vehicle_geometry,
    const Desc& desc)
    :   m_unimpended_path_finder(
            engine.physical_device(),
            engine.device(),
            submit_context,
            compute_pass_manager,
            voxel_grid,
            desc.unimpended_window_size,
            desc.max_unimpended_astar_points
        ),
        m_path_intersection_detector(&path_intersection_detector),
        m_occupancy_grid(
            engine.physical_device(),
            engine.device(),
            voxel_grid,
            compute_pass_manager,
            desc.batch_chunk_reads
        ),
        m_footprint(
            m_occupancy_grid,
            vehicle_geometry,
            desc.footprint_samples,
            desc.footprint_horizontal_inflation,
            desc.footprint_vertical_inflation,
            desc.footprint_collision
        ),
        m_planner(
            m_occupancy_grid,
            desc.nonholonomic_astar,
            m_unimpended_path_finder,
            m_footprint
        ),
        m_publish_search_progress(desc.publish_search_progress)
{
    LOG_METHOD();

    logger().check(desc.unimpended_window_size > 1, "Unimpended path window size must be greater than 1");
    logger().check(desc.max_unimpended_astar_points > 0, "Unimpended path max astar points must be greater than 0");
}

PathPlanner::~PathPlanner() noexcept {
    stop();
}

void PathPlanner::start(VulkanSubmitContext&& submit_context) {
    LOG_METHOD();

    {
        std::lock_guard lock(m_request_mutex);
        if (m_running)
            return;

        m_running = true;
    }

    m_thread = std::thread(&PathPlanner::planner_loop, this, std::move(submit_context));
}

void PathPlanner::stop() noexcept {
    {
        std::lock_guard lock(m_request_mutex);
        if (!m_running)
            return;

        m_running = false;
        if (m_publish_search_progress) {
            m_replan_requested = false;
            m_search_progress.finished = true;
        }
    }

    m_request_cv.notify_all();

    if (m_thread.joinable())
        m_thread.join();
}

void PathPlanner::preload_occupancy_chunks(std::span<const glm::ivec3> positions) {
    std::lock_guard lock(m_planning_mutex);
    m_occupancy_grid.preload_chunks(positions);
}

void PathPlanner::clear_occupancy_cache() {
    std::lock_guard lock(m_planning_mutex);
    m_occupancy_grid.clear_cache();
}

uint64_t PathPlanner::request_path_replan(
    NonholonomicPos start_pos,
    NonholonomicPos goal_pos,
    ReferencePathMode reference_path_mode,
    GoalConnectionMode goal_connection_mode,
    MotionDirectionPolicy direction_policy,
    StateKeyMode state_key_mode)
{
    LOG_METHOD();

    uint64_t request_id;
    {
        std::lock_guard lock(m_request_mutex);
        m_requested_start = start_pos;
        m_requested_goal = goal_pos;
        m_requested_reference_path_mode = reference_path_mode;
        m_requested_goal_connection_mode = goal_connection_mode;
        m_requested_direction_policy = direction_policy;
        m_requested_state_key_mode = state_key_mode;
        m_replan_requested = true;
        request_id = ++m_replan_request_count;
        if (m_publish_search_progress) {
            m_search_progress = {};
            m_search_progress.request_id = request_id;
        }
    }

    m_request_cv.notify_one();
    return request_id;
}

void PathPlanner::set_search_speed(uint32_t expansions_per_second) {
    {
        std::lock_guard lock(m_request_mutex);
        if (m_search_speed == expansions_per_second) {
            return;
        }
        m_search_speed = expansions_per_second;
    }
    m_request_cv.notify_one();
}

PathPlanner::SearchProgress PathPlanner::take_search_progress(uint64_t request_id) {
    std::lock_guard lock(m_request_mutex);
    if (request_id == 0 || request_id != m_search_progress.request_id) {
        return {};
    }
    return {
        .request_id = request_id,
        .expanded_states = m_search_progress.expanded_states,
        .reference_path = std::exchange(m_search_progress.reference_path, std::nullopt),
        .segments = std::exchange(m_search_progress.segments, {}),
        .trace_truncated = m_search_progress.trace_truncated,
        .finished = m_search_progress.finished,
        .reference_waypoints = std::exchange(m_search_progress.reference_waypoints, std::nullopt)
    };
}

bool PathPlanner::request_is_path_impended(VulkanSubmitContext& submit_context) {
    LOG_METHOD();

    std::vector<glm::vec3> path_points = current_path_points();
    return path_points.empty() ||
           m_path_intersection_detector->has_intersection(submit_context, path_points);
}

void PathPlanner::plan_path(
    VulkanSubmitContext& submit_context,
    NonholonomicPos start_pos,
    NonholonomicPos goal_pos,
    ReferencePathMode reference_path_mode,
    GoalConnectionMode goal_connection_mode,
    MotionDirectionPolicy direction_policy,
    StateKeyMode state_key_mode,
    uint64_t request_id)
{
    LOG_METHOD();

    std::lock_guard planning_lock(m_planning_mutex);

    AvgTimer total_path_finding_time;
    total_path_finding_time.start();

    LiveSearch search(*this, request_id);
    auto* observer = m_publish_search_progress ? &search : nullptr;
    m_planner.initialize(
        submit_context,
        start_pos,
        goal_pos,
        observer,
        reference_path_mode,
        goal_connection_mode,
        state_key_mode
    );
    if (!m_planner.find_nonholomic_path(observer, direction_policy)) {
        return;
    }

    total_path_finding_time.end();

    auto& state = m_planner.state();
    publish_result({
        .plain_astar_path = std::move(state.plain_astar_path),
        .nonholonomic_astar_path = std::move(state.path),
        .explored_paths = std::move(state.explored_paths),
        .motion_trace = std::move(state.motion_trace),
        .unimpended_path = std::move(state.unimpended_astar_positions),
        .total_path_finding_time = total_path_finding_time,
        .total_time_ms = static_cast<float>(total_path_finding_time.total_ms()),
        .initialize_time_ms = m_planner.initialize_time_ms(),
        .plain_astar_time_ms = m_planner.plain_astar_time_ms(),
        .unimpended_path_time_ms = m_planner.unimpended_path_time_ms(),
        .nonholonomic_astar_time_ms = m_planner.nonholonomic_astar_time_ms(),
        .is_solid_time_ms = m_planner.is_solid_time_ms(),
        .is_solid_count = m_planner.is_solid_count(),
        .request_id = request_id,
        .error = state.termination == SearchTermination::error ? "Failed to reconstruct path" : "",
        .termination = state.termination,
        .expanded_states = state.counter,
        .chunk_readbacks = m_occupancy_grid.chunk_readbacks(),
        .nonholonomic_profile = m_planner.search_profile()
    });
}

bool PathPlanner::is_latest_search(uint64_t request_id) const noexcept {
    return m_running && request_id == m_search_progress.request_id;
}

void PathPlanner::publish_result(PathPlannerResult result) {
    std::lock_guard request_lock(m_request_mutex);
    if (m_publish_search_progress && !is_latest_search(result.request_id)) {
        return;
    }
    std::lock_guard result_lock(m_result_mutex);
    result.generation = m_result.generation + 1;
    m_result = std::move(result);
    if (m_publish_search_progress) {
        m_search_progress.finished = true;
    }
}

void PathPlanner::publish_error(uint64_t request_id, const char* message) {
    publish_result({
        .request_id = request_id,
        .error = message,
        .termination = SearchTermination::error,
        .expanded_states = m_planner.state().counter
    });
}

PathPlanner::PathPlannerResult PathPlanner::request_result_snapshot() const {
    std::lock_guard lock(m_result_mutex);
    return m_result;
}

uint64_t PathPlanner::request_result_generation() const noexcept {
    std::lock_guard lock(m_result_mutex);
    return m_result.generation;
}

bool PathPlanner::request_has_path() const {
    std::lock_guard lock(m_result_mutex);
    return !m_result.nonholonomic_astar_path.empty();
}

bool PathPlanner::request_has_pending_replan() const {
    std::lock_guard lock(m_request_mutex);
    return m_replan_requested;
}

bool PathPlanner::request_is_planning() const noexcept {
    return m_is_planning.load();
}

uint64_t PathPlanner::request_replan_request_count() const noexcept {
    return m_replan_request_count.load();
}

uint64_t PathPlanner::request_replan_start_count() const noexcept {
    return m_replan_start_count.load();
}

bool PathPlanner::request_adjust_to_ground(
    glm::vec3& output,
    int max_step_up,
    int max_drop,
    int max_y_diff,
    bool allow_flying_over_precepices,
    uint32_t* status)
{
    std::lock_guard lock(m_occupancy_grid_mutex);
    return m_occupancy_grid.adjust_to_ground(
        output,
        max_step_up,
        max_drop,
        max_y_diff,
        allow_flying_over_precepices,
        status
    );
}

bool PathPlanner::request_adjust_to_ground(
    std::vector<glm::vec3>& output,
    int max_step_up,
    int max_drop,
    int max_y_diff,
    bool allow_flying_over_precepices)
{
    std::lock_guard lock(m_occupancy_grid_mutex);
    return m_occupancy_grid.adjust_to_ground(
        output,
        max_step_up,
        max_drop,
        max_y_diff,
        allow_flying_over_precepices
    );
}

bool PathPlanner::request_get_ground_positions(
    const std::vector<glm::vec3>& polyline,
    std::vector<glm::ivec3>& output,
    int max_step_up,
    int max_drop,
    int max_y_diff,
    bool allow_flying_over_precepices)
{
    std::lock_guard lock(m_occupancy_grid_mutex);
    return m_occupancy_grid.get_ground_positions(
        polyline,
        output,
        max_step_up,
        max_drop,
        max_y_diff,
        allow_flying_over_precepices
    );
}

bool PathPlanner::request_is_solid(glm::ivec3 voxel_pos) {
    std::lock_guard lock(m_occupancy_grid_mutex);
    return m_occupancy_grid.is_solid(voxel_pos);
}

bool PathPlanner::request_is_solid_world(glm::vec3 point) {
    std::lock_guard lock(m_occupancy_grid_mutex);
    return m_occupancy_grid.is_solid(m_occupancy_grid.world_to_voxel_pos(point));
}

glm::vec3 PathPlanner::request_voxel_size() {
    std::lock_guard lock(m_occupancy_grid_mutex);
    return m_occupancy_grid.voxel_size();
}

glm::ivec3 PathPlanner::request_world_to_voxel_pos(const glm::vec3& point) {
    std::lock_guard lock(m_occupancy_grid_mutex);
    return m_occupancy_grid.world_to_voxel_pos(point);
}

glm::vec3 PathPlanner::request_voxel_to_world_pos(const glm::ivec3& voxel_pos) {
    std::lock_guard lock(m_occupancy_grid_mutex);
    return m_occupancy_grid.voxel_to_world_pos(voxel_pos);
}

glm::vec3 PathPlanner::request_voxel_center_world_pos(const glm::ivec3& voxel_pos) {
    std::lock_guard lock(m_occupancy_grid_mutex);
    return m_occupancy_grid.voxel_center_world_pos(voxel_pos);
}

Footprint& PathPlanner::footprint() noexcept {
    return m_footprint;
}

void PathPlanner::planner_loop(VulkanSubmitContext submit_context) {
    LOG_METHOD();

    while (true) {
        NonholonomicPos start_pos;
        NonholonomicPos goal_pos;
        ReferencePathMode reference_path_mode;
        GoalConnectionMode goal_connection_mode;
        MotionDirectionPolicy direction_policy;
        StateKeyMode state_key_mode;
        uint64_t request_id;

        {
            std::unique_lock lock(m_request_mutex);
            m_request_cv.wait(lock, [&] {
                return !m_running || m_replan_requested;
            });

            if (!m_running)
                break;

            start_pos = m_requested_start;
            goal_pos = m_requested_goal;
            reference_path_mode = m_requested_reference_path_mode;
            goal_connection_mode = m_requested_goal_connection_mode;
            direction_policy = m_requested_direction_policy;
            state_key_mode = m_requested_state_key_mode;
            request_id = m_replan_request_count.load();
            m_replan_requested = false;
        }

        m_replan_start_count++;
        m_is_planning = true;
        try {
            plan_path(
                submit_context,
                start_pos,
                goal_pos,
                reference_path_mode,
                goal_connection_mode,
                direction_policy,
                state_key_mode,
                request_id
            );
        } catch (const std::exception& error) {
            publish_error(request_id, error.what());
        } catch (...) {
            publish_error(request_id, "Unknown path planning error");
        }
        m_is_planning = false;
    }
}

std::vector<glm::vec3> PathPlanner::current_path_points() const {
    std::lock_guard lock(m_result_mutex);

    std::vector<glm::vec3> path_points;
    path_points.reserve(m_result.nonholonomic_astar_path.size());

    for (const NonholonomicPos& point : m_result.nonholonomic_astar_path) {
        path_points.push_back(point.pos);
    }

    return path_points;
}
