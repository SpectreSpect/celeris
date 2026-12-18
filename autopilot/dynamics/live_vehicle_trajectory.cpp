#include "live_vehicle_trajectory.h"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace celeris::models {
    namespace {
        using namespace std::chrono_literals;

        constexpr auto history_window = 3s;
        constexpr auto trace_window = 2min;
        constexpr std::size_t trace_capacity = 32'768;
        constexpr auto prediction_horizon = 3s;
        constexpr TrajectorySettings settings{};
        constexpr auto sample_spacing =
            settings.step * static_cast<int64_t>(settings.checkpoint_stride);

        glm::vec3 axle_position(const VehicleState& state, float height) {
            return {
                static_cast<float>(state.position.x),
                height,
                static_cast<float>(state.position.y)
            };
        }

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
        m_history.clear();
        ++m_revision;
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
                VehicleTransition{},
                settings
            );
            m_history.clear();
            m_epoch = time;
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
        evaluate(time);
    }

    void LiveVehicleTrajectory::evaluate(Timestamp changed_at) {
        m_now = std::max(changed_at, m_now);
        m_state = (*m_system)(m_now);
        m_transform.position = axle_position(m_state, m_transform.position.y);
        const auto yaw = static_cast<float>(m_observed_heading - m_state.heading);
        m_transform.rotation = glm::angleAxis(yaw, glm::vec3{0, 1, 0}) * m_observed_rotation;

        update_history(changed_at);
        ++m_revision;
        if (m_now - m_system->initial_state().timestamp > history_window + 1s) {
            m_system->rebase_at(m_now - history_window);
        }
    }

    void LiveVehicleTrajectory::update_history(Timestamp changed_at) {
        if (m_history.empty()) {
            m_history.push_back({m_now, m_transform.position, false});
            return;
        }

        while (!m_history.empty() && m_history.back().time >= changed_at) {
            m_history.pop_back();
        }

        /*
            Scans are ordered, so a delayed scan only precedes IMU and steering
            events. Its measured height applies to the whole corrected suffix.
            Read each completed bucket once, before rebase absorbs old events.
        */
        const auto& events = m_system->events();
        auto it = events.lower_bound(EventId::first(changed_at));
        while (it != events.end()) {
            const auto time = it->first.timestamp;
            append_until(time);
            const auto state = time == m_now ? m_state : (*m_system)(time);
            const auto position = axle_position(state, m_transform.position.y);
            m_history.push_back({time, position, true});
            do {
                ++it;
            } while (it != events.end() && it->first.timestamp == time);
        }

        while (m_history.size() > trace_capacity || m_now - m_history.front().time > trace_window) {
            m_history.pop_front();
        }
    }

    void LiveVehicleTrajectory::append_until(Timestamp event_time) {
        if (m_history.empty()) {
            return;
        }

        // The live evaluator already cached the grid checkpoints between events.
        auto time = m_history.back().time;
        const float height = m_history.back().position.y;
        auto interval = sample_spacing - (time - m_epoch) % sample_spacing;
        while (event_time - time > interval) {
            time += interval;
            const auto position = axle_position((*m_system)(time), height);
            m_history.push_back({time, position, false});
            interval = sample_spacing;
        }
    }

    const std::deque<LiveVehicleTrajectory::Sample>& LiveVehicleTrajectory::history() const noexcept {
        return m_history;
    }

    uint64_t LiveVehicleTrajectory::revision() const noexcept {
        return m_revision;
    }

    std::vector<glm::vec3> LiveVehicleTrajectory::prediction() const {
        std::vector<glm::vec3> points;
        if (!m_system) {
            return points;
        }

        const auto preview = m_system->fork();
        points.reserve(1 + prediction_horizon / sample_spacing);
        points.push_back(m_transform.position);
        for (auto dt = sample_spacing; dt <= prediction_horizon; dt += sample_spacing) {
            if (m_now > Timestamp::max() - dt) {
                break;
            }
            const auto state = (*preview)(m_now + dt);
            points.push_back(axle_position(state, m_transform.position.y));
        }
        return points;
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
