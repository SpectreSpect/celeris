#pragma once

#include <cstdint>
#include <deque>
#include <optional>
#include <vector>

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
        struct Sample {
            simulation::Timestamp time;
            glm::vec3 position;
            bool applied_event;

            bool operator==(const Sample&) const = default;
        };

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

        /*
            Borrowed until the next update. One post-event position per timestamp,
            plus samples between events. Late scans replace the affected suffix.
            Reset and a new sensor epoch start a new trace.
        */
        [[nodiscard]]
        const std::deque<Sample>& history() const noexcept;

        [[nodiscard]]
        uint64_t revision() const noexcept;

        // Continue from the current rear axle without changing live dynamics.
        [[nodiscard]]
        std::vector<glm::vec3> prediction() const;

    private:
        using Timestamp = simulation::Timestamp;

        VehicleGeometry m_geometry;
        double m_max_steering;
        double m_steering = 0.0;
        std::optional<GazelleSystem> m_system;
        std::deque<Sample> m_history;
        uint64_t m_revision = 0;
        Timestamp m_epoch{};
        Timestamp m_now{};
        Timestamp m_last_correction{};
        Transform m_transform;
        glm::quat m_observed_rotation{1.0f, 0.0f, 0.0f, 0.0f};
        double m_observed_heading = 0.0;
        VehicleState m_state;
        uint64_t m_corrections = 0;

        void evaluate(Timestamp changed_at);

        void update_history(Timestamp changed_at);

        void append_until(Timestamp event_time);
    };
}
