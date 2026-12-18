#pragma once

#include <chrono>
#include <optional>
#include <span>

#include "rollout.h"
#include "webots_drive.h"

class Footprint;
struct NonholonomicPos;
struct VehicleGeometry;

namespace celeris::models {
    class LiveVehicleTrajectory;
}

namespace celeris::local {
    /*
        Low-speed observation for control only. A complete half-second of
        corrected rear-axle positions must fit inside the displacement allowed
        by the stop tolerance. The live estimator itself remains untouched.
    */
    [[nodiscard]]
    double observed_speed(
        const models::LiveVehicleTrajectory& trajectory,
        const Settings& settings);

    /*
        Single owner on the mapping thread. Update after the map commits its
        changes and only while the global planner is idle. Measurements are
        borrowed for one tick. Changing routes always disarms the simulator.
    */
    class Navigation {
    public:
        Navigation(const VehicleGeometry& geometry, double steering_limit, Settings settings);

        void set_route(std::span<const NonholonomicPos> path);

        void clear();

        void update(const models::LiveVehicleTrajectory& trajectory, Footprint& footprint);

        void drive();

        void stop() noexcept;

        [[nodiscard]]
        bool driving() const noexcept;

        [[nodiscard]]
        bool ready() const noexcept;

        [[nodiscard]]
        const char* message() const noexcept;

        [[nodiscard]]
        const Plan& plan() const noexcept;

        [[nodiscard]]
        std::uint64_t revision() const noexcept;

    private:
        using Clock = std::chrono::steady_clock;

        models::AckermannFlow m_motion;
        Settings m_settings;
        float m_wheel_radius;
        WebotsDrive m_drive;
        std::optional<RolloutPlanner> m_planner;
        Plan m_plan;
        std::uint64_t m_revision = 0;
        bool m_driving = false;
        bool m_fresh = false;
        const char* m_message = nullptr;
        std::optional<simulation::Timestamp> m_last_tick;
        std::optional<simulation::Timestamp> m_sensor_time;
        Clock::time_point m_last_measurement{};
        Clock::time_point m_last_scan{};
        Clock::time_point m_last_command{};
        std::uint64_t m_corrections = 0;
        double m_previous_steering = 0.0;

        void disarm(const char* reason) noexcept;

        void issue_command();

        bool fresh(Clock::time_point now) const;
    };
}
