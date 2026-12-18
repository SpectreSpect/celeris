#pragma once

#include <concepts>
#include <optional>
#include <span>
#include <vector>

#include "../dynamics/models/ackermann.h"
#include "route.h"

namespace celeris::local {
    struct Settings {
        double cruise_speed = 3.0;
        double braking = 2.0;
        double max_acceleration = 2.0;
        double max_braking = 4.0;
        double max_steering_rate = 0.7;
        double max_steering_acceleration = 1.6;
        double groove_width = 1.5;
        double slope = 0.12;
        double uphill_factor = 2.0;
        double arrival_radius = 0.20;
        double stopped_speed = 0.06;
        double response_time = 0.0;

        void validate() const;
    };

    /*
        One field per decision. Its width and downhill grade are shared by all
        candidates. The longitudinal valley ends one braking distance before
        the stop for the current velocity; at rest it ends at the stop itself.
    */
    class Potential {
    public:
        Potential(const Settings& settings, double initial_offset);

        [[nodiscard]]
        double value(double distance, double remaining, double speed) const;

        [[nodiscard]]
        double change(double before, double after) const;

        [[nodiscard]]
        double radius() const noexcept;

    private:
        double m_radius;
        double m_slope;
        double m_braking;
        double m_uphill_factor;
    };

    struct Rollout {
        std::vector<VehicleState> states;
        double loss = 0.0;
        bool rejected = false;
    };

    enum class Status { Following, Stopping, Switching, Arrived, Blocked, Stalled };

    struct Plan {
        Status status = Status::Blocked;
        std::size_t leg = 0;
        int direction = 1;
        double progress = 0.0;
        double remaining = 0.0;
        double distance = 0.0;
        double radius = 0.0;
        double required_braking = 0.0;
        // Absolute velocity target for a speed-controlled actuator, in signed m/s.
        double target_speed = 0.0;
        double target_steering = 0.0;
        std::vector<Rollout> candidates;
        std::optional<std::size_t> selected;

        [[nodiscard]]
        const Rollout* best() const noexcept;
    };

    /*
        The checker borrows the ordered rear-axle poses, starting with the
        measurement. True means the whole sampled motion is admissible on the
        same map and for the same vehicle as the global route. No references
        may escape. No command is selected when every check fails.
    */
    template<class Check>
    concept passage_check = requires(Check& check, std::span<const VehicleState> states) {
        { check(states) } -> std::same_as<bool>;
    };

    /*
        Route, motion model and settings are owned. Each call consumes a fresh
        measured state in metres/radians, with signed speed and steering rate.
        The model configuration must match the measured vehicle. The progress
        cursor is private to this trip; each rollout advances its own copy.
        The caller executes only the first interval, then measures again.
    */
    class RolloutPlanner {
    public:
        static constexpr auto interval = std::chrono::milliseconds{50};

        RolloutPlanner(Route route, models::AckermannFlow model, Settings settings);

        [[nodiscard]]
        const Route& route() const noexcept;

        template<passage_check Check>
        [[nodiscard]]
        Plan plan(const VehicleState& measured, Check& check) {
            Plan result = predict(measured);
            for (std::size_t i = 0; i < result.candidates.size(); ++i) {
                auto& candidate = result.candidates[i];
                if (check(std::span<const VehicleState>(candidate.states))) {
                    if (stationary(candidate)) {
                        result.status = Status::Stalled;
                        return result;
                    }
                    result.selected = i;
                    result.target_speed = velocity_target(result);
                    result.target_steering = result.target_speed == 0.0
                        ? measured.steering_angle : steering_target(candidate);
                    return result;
                }
                candidate.rejected = true;
            }
            if (!result.candidates.empty()) {
                result.status = Status::Blocked;
            }
            return result;
        }

    private:
        struct Cursor {
            glm::dvec2 position;
            Projection projection;
        };

        Route m_route;
        models::AckermannFlow m_motion;
        Settings m_settings;
        std::size_t m_leg = 0;
        std::optional<Cursor> m_cursor;

        [[nodiscard]]
        Plan predict(const VehicleState& measured);

        [[nodiscard]]
        bool stationary(const Rollout& candidate) const;

        [[nodiscard]]
        double velocity_target(const Plan& plan) const;

        [[nodiscard]]
        double steering_target(const Rollout& candidate) const;

        [[nodiscard]]
        Cursor project(glm::dvec2 position, const Cursor& previous) const;

        [[nodiscard]]
        double remaining(const Cursor& cursor) const;

        [[nodiscard]]
        Rollout simulate(
            VehicleState state,
            const Potential& potential,
            double acceleration,
            double steering_acceleration) const;

        [[nodiscard]]
        VehicleState advance(
            const VehicleState& state,
            double acceleration,
            double steering_acceleration) const;
    };
}
