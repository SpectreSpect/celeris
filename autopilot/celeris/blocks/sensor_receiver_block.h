#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <vector>

#include "../../../renderer/point_cloud/point_cloud_preprocessor.h"
#include "../../sensors/steering_wheel/steering_angle_receiver.h"
#include "../../sensors/lidar/deskewing/lidar_scan_deskewer.h"
#include "../../../vulkan_self/logger/logger_header.h"
#include "../../sensors/lidar/lidar_scan_receiver.h"
#include "../../../vulkan_self/vulkan_buffer.h"
#include "../../odometry/odometry_estimator.h"
#include "../../sensors/imu/imu_receiver.h"

class ManagerBundle;
class PointMapBlock;
class VulkanEngine;
class VulkanQueue;
class Transform;
class VoxelGrid;

class SensorReceiverBlock {
public:
    _XCLASS_NAME(SensorReceiverBlock);

    struct Desc {
        uint16_t lidar_port = 5000;
        size_t lidar_queue_capacity = 3;

        uint16_t imu_port = 5003;
        size_t imu_queue_capacity = 256;

        uint16_t steering_port = 5006;
        size_t steering_queue_capacity = 3;

        uint32_t max_voxel_writes = 100000;
    };

    SensorReceiverBlock(
        VulkanEngine& engine,
        ManagerBundle& manager_bundle,
        VulkanQueue& compute_queue,
        const Desc& desc);

    ~SensorReceiverBlock();

    void start();

    void stop();

    void reset_tracking();

    struct Measurements {
        std::vector<Odometry> imu;
        std::optional<Odometry> fused_scan;
        std::optional<float> steering;
    };

    // Valid until the next update or reset. Sensor timestamps are nanoseconds.
    [[nodiscard]]
    const Measurements& measurements() const noexcept;

    void voxelize_map(PointMapBlock& map, VoxelGrid& grid);

    void start_imu_receiver();

    void start_lidar_scan_receiver();

    void start_steering_angle_receiver();

    void update(PointMapBlock& point_map_block, VoxelGrid* voxel_grid);

    OdometryEstimator& odometry_estimator();

    [[nodiscard]]
    uint32_t processed_imu_count() const noexcept;

    [[nodiscard]]
    uint32_t processed_scan_count() const noexcept;

    bool has_lidar_transform();

    Transform* lidar_tranform();

private:
    VulkanEngine* m_engine = nullptr;

    Desc m_desc;

    PointCloudPreprocessor m_point_cloud_preprocessor;
    LidarScanReceiver m_lidar_scan_receiver;
    ImuReceiver m_imu_receiver;
    SteeringAngleReceiver m_steering_angle_receiver;
    OdometryEstimator m_odometry_estimator;
    LidarScanDeskewer m_deskewer;
    Measurements m_measurements;
    std::deque<ImuMeasurement> m_pending_imu;

    std::unique_ptr<LidarScan> m_network_scan;
    std::deque<std::unique_ptr<LidarScan>> m_retired_network_scans;
    uint32_t m_processed_imu_count = 0;
    uint32_t m_received_scan_count = 0;

    VulkanBuffer m_voxel_write_list;

    void voxelize(VoxelGrid* voxel_grid, std::unique_ptr<LidarScan>& lidar_scan);

    void try_receive_and_process_imu();

    void try_receive_and_process_lidar_scan(PointMapBlock& point_map_block, VoxelGrid* voxel_grid);

    void fuse_scan_odometry(const Odometry& prediction);
};
