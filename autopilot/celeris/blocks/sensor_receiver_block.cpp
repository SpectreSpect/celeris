#include "sensor_receiver_block.h"

#include "../../../voxel_grid_vulkan/voxel_grid_structures.h"
#include "../../../voxel_grid_vulkan/voxel_grid.h"
#include "../../sensors/lidar/lidar_scan.h"
#include "../../../renderer/transform.h"
#include "point_map_block.h"

SensorReceiverBlock::SensorReceiverBlock(
    VulkanEngine& engine,
    ManagerBundle& manager_bundle,
    VulkanQueue& compute_queue,
    const Desc& desc)
    :   m_engine(&engine),
        m_desc(desc),
        m_point_cloud_preprocessor(
            engine.device(), 
            compute_queue, 
            manager_bundle.compute_pass_manager()
        ),
        m_lidar_scan_receiver(
            manager_bundle,
            m_point_cloud_preprocessor,
            desc.lidar_port,
            desc.lidar_queue_capacity
        ),
        m_imu_receiver(desc.imu_port, desc.imu_queue_capacity),
        m_steering_angle_receiver(desc.steering_port, desc.steering_queue_capacity),
        m_deskewer(m_odometry_estimator),
        m_voxel_write_list(VulkanBuffer::create_host_visible_storage_buffer(
            engine,
            sizeof(uint32_t) * 4 + sizeof(VoxelWriteGPU) * desc.max_voxel_writes
        ))
{}

SensorReceiverBlock::~SensorReceiverBlock() {
    stop();
}

void SensorReceiverBlock::start_imu_receiver() {
    m_imu_receiver.start();
}

void SensorReceiverBlock::start_lidar_scan_receiver() {
    m_lidar_scan_receiver.start();
}

void SensorReceiverBlock::start_steering_angle_receiver() {
    m_steering_angle_receiver.start();
}

void SensorReceiverBlock::start() {
    start_imu_receiver();
    start_lidar_scan_receiver();
    start_steering_angle_receiver();
}

void SensorReceiverBlock::stop() {
    m_lidar_scan_receiver.stop();
    m_imu_receiver.stop();
    m_steering_angle_receiver.stop();
}

void SensorReceiverBlock::reset_tracking() {
    m_odometry_estimator.clear_history();
    m_pending_imu.clear();
    m_measurements = {};
    m_network_scan.reset();
    m_retired_network_scans.clear();
    m_processed_imu_count = 0;
    m_received_scan_count = 0;

    m_lidar_scan_receiver.clear_pending_messages();
    m_imu_receiver.clear_pending_messages();
    m_steering_angle_receiver.clear_pending_messages();
}

const SensorReceiverBlock::Measurements& SensorReceiverBlock::measurements() const noexcept {
    return m_measurements;
}

void SensorReceiverBlock::voxelize_map(PointMapBlock& map, VoxelGrid& grid) {
    auto& points = map.point_map();
    grid.voxelize_point_cloud(
        *m_engine,
        points.map_point_buffer,
        points.map_normal_buffer,
        points.map_point_count(),
        m_voxel_write_list,
        m_desc.max_voxel_writes
    );
}

void SensorReceiverBlock::update(PointMapBlock& point_map_block, VoxelGrid* voxel_grid) {
    m_measurements.imu.clear();
    m_measurements.fused_scan.reset();
    m_measurements.steering.reset();

    try_receive_and_process_imu();
    if (!m_odometry_estimator.is_gravity_calibration_underway()) {
        try_receive_and_process_lidar_scan(point_map_block, voxel_grid);
    }

    float steering_angle;
    while (m_steering_angle_receiver.try_pop_front(steering_angle)) {
        m_measurements.steering = steering_angle;
    }
}

OdometryEstimator& SensorReceiverBlock::odometry_estimator() {
    return m_odometry_estimator;
}

uint32_t SensorReceiverBlock::processed_imu_count() const noexcept {
    return m_processed_imu_count;
}

uint32_t SensorReceiverBlock::processed_scan_count() const noexcept {
    return m_received_scan_count;
}

bool SensorReceiverBlock::has_lidar_transform() {
    return m_network_scan.get();
}

Transform* SensorReceiverBlock::lidar_tranform() {
    if (!m_network_scan) {
        return nullptr;
    }
    return &m_network_scan->point_cloud().transform;
}

void SensorReceiverBlock::voxelize(
    VoxelGrid* voxel_grid,
    std::unique_ptr<LidarScan>& lidar_scan)
{
    logger().check(voxel_grid, "Voxel grid was null");

    voxel_grid->voxelize_point_cloud(
        *m_engine,
        lidar_scan->point_cloud(),
        lidar_scan->normal_buffer(),
        m_voxel_write_list,
        m_desc.max_voxel_writes
    );
}

void SensorReceiverBlock::try_receive_and_process_imu() {
    LOG_METHOD();

    ImuMeasurement imu_message{};
    while (m_imu_receiver.try_pop_front(imu_message)) {
        m_odometry_estimator.submit_imu(imu_message);
        const auto odometry = m_odometry_estimator.get_latest_odometry();
        if (odometry.sensor_type != TYPE_IMU || odometry.timestamp_ns != imu_message.timestamp) {
            continue;
        }

        m_measurements.imu.push_back(odometry);
        m_pending_imu.push_back(imu_message);
        if (m_pending_imu.size() > m_desc.imu_queue_capacity) {
            m_pending_imu.pop_front();
        }
        ++m_processed_imu_count;
    }
}

void SensorReceiverBlock::try_receive_and_process_lidar_scan(
    PointMapBlock& point_map_block,
    VoxelGrid* voxel_grid)
{
    LidarMessage message;
    if (!m_lidar_scan_receiver.try_pop_front(message)) {
        return;
    }

    Odometry scan_odometry;
    if (m_odometry_estimator.interpolate_odometry(message.scan_timestamp, scan_odometry)) {
        m_deskewer.deskew(message, scan_odometry);
    }

    auto scan = m_lidar_scan_receiver.try_get_lidar_scan_from_lidar_msg(message);
    if (!scan) {
        return;
    }

    if (m_network_scan) {
        m_retired_network_scans.push_back(std::move(m_network_scan));
    }
    m_network_scan = std::move(scan);
    while (m_retired_network_scans.size() > m_engine->num_frames_in_flight()) {
        m_retired_network_scans.pop_front();
    }

    Odometry prediction{};
    const auto timestamp = m_network_scan->timestamp();
    if (!m_odometry_estimator.get_closest_prev_odometry(timestamp, prediction)) {
        prediction.timestamp_ns = timestamp;
    }

    auto& transform = m_network_scan->point_cloud().transform;
    transform.position = prediction.position;
    transform.rotation = prediction.orientation;
    point_map_block.fit(m_network_scan);
    fuse_scan_odometry(prediction);
    point_map_block.insert(m_network_scan);
    voxelize(voxel_grid, m_network_scan);
    ++m_received_scan_count;
}

void SensorReceiverBlock::fuse_scan_odometry(const Odometry& prediction) {
    Odometry previous_scan{};
    m_odometry_estimator.get_last_lidar_odometry(previous_scan);
    m_odometry_estimator.submit_lidar_imu_fusion(*m_network_scan, prediction, previous_scan);
    const auto fused = m_odometry_estimator.get_latest_odometry();
    m_measurements.fused_scan = fused;

    // Fusion replaces the inertial suffix. Rebuild it for the next deskew and
    // GICP seed without reporting the same IMU measurements to clients twice.
    while (!m_pending_imu.empty() && m_pending_imu.front().timestamp <= fused.timestamp_ns) {
        m_pending_imu.pop_front();
    }
    for (const auto& imu : m_pending_imu) {
        m_odometry_estimator.submit_imu(imu);
    }
}
