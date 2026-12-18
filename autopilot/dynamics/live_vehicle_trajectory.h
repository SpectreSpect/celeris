#pragma once

#include <cstdint>
#include <optional>

#include "../../renderer/transform.h"
#include "../odometry/odometry.h"
#include "../vehicle_geometry.h"
#include "gazelle_system.h"

namespace celeris::models {
    /*
        Inputs use one sensor clock in nanoseconds. Each stream is ordered.
        The first fused scan anchors the trajectory. Later scans can lag the
        IMU by up to three seconds. The caller resets on a new sensor epoch.
        Transform is the rear axle centre, with the last measured height and tilt.
    */
    class LiveVehicleTrajectory {
    public:
        LiveVehicleTrajectory(const VehicleGeometry& geometry, double max_steering_angle);

        void reset();

        void set_steering(double angle);

        void observe_imu(const Odometry& imu);

        void correct_pose(const Odometry& lidar);

        [[nodiscard]]
        bool has_pose() const noexcept;

        [[nodiscard]]
        const Transform& transform() const noexcept;

        [[nodiscard]]
        const VehicleState& state() const noexcept;

        [[nodiscard]]
        uint64_t steps() const noexcept;

        [[nodiscard]]
        uint64_t corrections() const noexcept;

    private:
        using Timestamp = simulation::Timestamp;

        VehicleGeometry m_geometry;
        double m_max_steering;
        double m_steering = 0.0;
        std::optional<GazelleSystem> m_system;
        Timestamp m_now{};
        Timestamp m_last_correction{};
        Transform m_transform;
        glm::quat m_observed_rotation{1.0f, 0.0f, 0.0f, 0.0f};
        double m_observed_heading = 0.0;
        VehicleState m_state;
        uint64_t m_corrections = 0;

        void evaluate(Timestamp time);
    };
}
