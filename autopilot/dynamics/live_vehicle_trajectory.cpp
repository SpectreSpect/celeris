#include "live_vehicle_trajectory.h"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace celeris::models {
    namespace {
        using namespace std::chrono_literals;

        constexpr auto history_window = 3s;

        simulation::Timestamp sensor_time(const Odometry& sample) {
            return simulation::Timestamp{simulation::Duration{sample.timestamp_ns}};
        }

        glm::vec3 forward_axis(const glm::quat& orientation) {
            return glm::normalize(orientation) * glm::vec3{1.0f, 0.0f, 0.0f};
        }

        bool finite_vector(const glm::vec3& v) {
            return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
        }
    }

    LiveVehicleTrajectory::LiveVehicleTrajectory(
        const VehicleGeometry& geometry,
        double max_steering_angle)
        :   m_geometry(geometry),
            m_max_steering(max_steering_angle)
    {
        if (!std::isfinite(max_steering_angle) || max_steering_angle < 0.0 ||
            max_steering_angle >= glm::half_pi<double>()) {
            throw std::invalid_argument("Invalid steering limit");
        }
        reset();
    }

    void LiveVehicleTrajectory::reset() {
        m_system.reset();
        m_state = {};
        m_transform = Transform{};
        m_transform.position.y = m_geometry.wheel_radius;
        m_steering = 0.0;
        m_corrections = 0;
        m_now = {};
        m_last_correction = {};
    }

    void LiveVehicleTrajectory::set_steering(double angle) {
        if (!std::isfinite(angle)) {
            return;
        }

        m_steering = std::clamp(angle, -m_max_steering, m_max_steering);
        if (m_system && m_state.steering_angle != m_steering) {
            // The steering channel has no timestamp. Hold it from the latest sensor time.
            m_system->insert_event(m_now, VehicleEvent::steering(m_steering));
            evaluate(m_now);
        }
    }

    void LiveVehicleTrajectory::observe_imu(const Odometry& imu) {
        const auto time = sensor_time(imu);
        if (!m_system || time < m_now || time - m_now > history_window) {
            return;
        }

        const auto acceleration = glm::dot(forward_axis(imu.orientation), imu.linear_acceleration);
        if (std::isfinite(acceleration)) {
            m_system->insert_event(time, VehicleEvent::control(acceleration, 0.0));
            evaluate(time);
        }
    }

    void LiveVehicleTrajectory::correct_pose(const Odometry& lidar) {
        const auto time = sensor_time(lidar);
        if (m_system && (time <= m_last_correction || m_now - time > history_window)) {
            return;
        }

        Transform sensor;
        sensor.position = lidar.position;
        sensor.rotation = glm::normalize(lidar.orientation);
        const auto axle = m_geometry.rear_axle_world_position(sensor);
        const auto forward = forward_axis(sensor.rotation);
        const auto speed = glm::dot(forward, lidar.linear_velocity);
        if (!finite_vector(axle) || !finite_vector(forward) || !std::isfinite(speed)) {
            return;
        }

        const auto heading = std::atan2(forward.z, forward.x);
        const glm::dvec2 position{axle.x, axle.z};
        if (!m_system || time - m_now > history_window) {
            const double wheelbase = m_geometry.front_axle_from_rear - m_geometry.rear_axle_from_rear;
            const VehicleState seed{
                .position = position,
                .heading = heading,
                .forward_velocity = speed,
                .steering_angle = m_steering
            };
            m_system.emplace(
                StateEstimate<VehicleState>{seed, time},
                AckermannFlow(wheelbase, m_max_steering),
                VehicleTransition{}
            );
            m_now = time;
        } else {
            m_system->insert_event(time, VehicleEvent::correct_pose(position, heading));
            m_system->insert_event(time, VehicleEvent::velocity(speed));
        }

        ++m_corrections;
        m_last_correction = time;
        m_observed_rotation = sensor.rotation;
        m_observed_heading = heading;
        m_transform.position.y = axle.y;
        evaluate(std::max(time, m_now));
    }

    void LiveVehicleTrajectory::evaluate(Timestamp time) {
        m_now = time;
        m_state = (*m_system)(time);
        m_transform.position.x = static_cast<float>(m_state.position.x);
        m_transform.position.z = static_cast<float>(m_state.position.y);
        const auto yaw = static_cast<float>(m_observed_heading - m_state.heading);
        m_transform.rotation = glm::angleAxis(yaw, glm::vec3{0, 1, 0}) * m_observed_rotation;

        if (time - m_system->initial_state().timestamp > history_window + 1s) {
            m_system->rebase_at(time - history_window);
        }
    }

    bool LiveVehicleTrajectory::has_pose() const noexcept {
        return m_system.has_value();
    }

    const Transform& LiveVehicleTrajectory::transform() const noexcept {
        return m_transform;
    }

    const VehicleState& LiveVehicleTrajectory::state() const noexcept {
        return m_state;
    }

    uint64_t LiveVehicleTrajectory::steps() const noexcept {
        return m_system ? m_system->statistics().steps : 0;
    }

    uint64_t LiveVehicleTrajectory::corrections() const noexcept {
        return m_corrections;
    }
}
