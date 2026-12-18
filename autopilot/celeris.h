#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>

#include "celeris/blocks/point_map_block.h"
#include "celeris/blocks/sensor_receiver_block.h"
#include "dynamics/live_vehicle_trajectory.h"
#include "local_planner/navigation.h"
#include "path_planner.h"

class ManagerBundle;
class VulkanEngine;
class VulkanSubmitContext;
class VoxelGrid;

/*
    The UI thread owns the live map, vehicle estimate and displayed route.
    Only PathPlanner runs a background search. Its result belongs to one pair
    of markers on one map and cannot replace a newer request.
*/
class Celeris {
public:
    struct CelerisDesc {
        SensorReceiverBlock::Desc sensors;
        PointMapBlock::Desc point_map;
        PathPlanner::Desc planner;
        celeris::local::Settings local_planner{.response_time = 0.2};
        uint32_t max_intersection_points = 1024;
        double max_steering_angle = 0.7;
    };

    Celeris(
        VulkanEngine& engine,
        ManagerBundle& managers,
        VulkanSubmitContext& submit_context,
        VoxelGrid& grid,
        const VehicleGeometry& geometry,
        const CelerisDesc& desc);

    ~Celeris();

    void start(VulkanSubmitContext&& planner_context);

    void stop();

    void update();

    void update_local_planner();

    [[nodiscard]]
    celeris::local::Navigation& navigation() noexcept;

    OdometryEstimator& odometry_estimator();

    bool has_vehicle_pose() const noexcept;

    [[nodiscard]]
    const celeris::models::LiveVehicleTrajectory& vehicle_trajectory() const noexcept;

    const Transform& vehicle_transform() const noexcept;

    float vehicle_speed() const noexcept;

    float vehicle_steering_angle() const noexcept;

    const VehicleGeometry& vehicle_geometry() const noexcept;

    float wheel_radius() const noexcept;

    uint32_t received_scan_count() const noexcept;

    uint32_t processed_imu_count() const noexcept;

    uint64_t dynamics_steps() const noexcept;

    uint64_t pose_corrections() const noexcept;

    void set_start(const NonholonomicPos& position);

    void set_goal(const NonholonomicPos& position);

    bool has_start_position() const noexcept;

    bool has_goal_position() const noexcept;

    NonholonomicPos start_position() const;

    NonholonomicPos goal_position() const;

    bool adjust_to_ground(
        glm::vec3& position,
        int max_step_up,
        int max_drop,
        int max_y_diff,
        bool allow_flying_over_precipices);

    void request_path_replan();

    bool path_planning_busy() const;

    bool has_planned_path() const noexcept;

    const char* path_status() const noexcept;

    uint64_t path_generation() const noexcept;

    const PathPlanner::PathPlannerResult& path_result_snapshot() const noexcept;

    VulkanEngine* engine() noexcept;

    VoxelGrid* voxel_grid() noexcept;

    glm::vec3 voxel_size() const noexcept;

    VoxelPointMap& voxel_point_map() noexcept;

    // Rebuild all occupied cells from the point map. Extents are in voxels.
    void rebuild_inflation(glm::uvec3 negative, glm::uvec3 positive);

    static std::filesystem::path saved_maps_directory();

    void save_map(const std::filesystem::path& path);

    void load_map(const std::filesystem::path& path);

    void resume_live_map();

    bool using_saved_map() const noexcept;

private:
    VulkanEngine& m_engine;
    VoxelGrid& m_grid;
    VehicleGeometry m_geometry;
    SensorReceiverBlock m_sensors;
    PointMapBlock m_map;
    celeris::models::LiveVehicleTrajectory m_trajectory;
    PathIntersectionDetector m_intersections;
    PathPlanner m_planner;
    celeris::local::Navigation m_navigation;

    bool m_saved_map = false;
    bool m_started = false;
    std::optional<NonholonomicPos> m_start;
    std::optional<NonholonomicPos> m_goal;
    uint64_t m_request = 0;
    uint64_t m_result_generation = 0;
    uint64_t m_path_generation = 0;
    PathPlanner::PathPlannerResult m_result;

    void update_vehicle();

    void sync_path_planner_result();

    void invalidate_path();

    void reset_map_tracking();
};
