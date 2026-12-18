#include "rollout.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <utility>

namespace celeris::local {
    namespace {
        using namespace std::chrono_literals;
        constexpr auto horizon = 2s;
        constexpr auto steering_pulse = 350ms;
        constexpr double dt = simulation::to_seconds(RolloutPlanner::interval);

        double required_brake(double speed, double distance, double maximum) {
            if (speed == 0.0) {
                return 0.0;
            }
            return distance <= 0.0 ? maximum : std::min(maximum, speed * speed / (2 * distance));
        }

        bool lower_loss(const Rollout& a, const Rollout& b) {
            return a.loss < b.loss;
        }
    }

    void Settings::validate() const {
        for (const double value : {
            cruise_speed, braking, max_acceleration, max_braking, max_steering_rate,
            max_steering_acceleration, groove_width, slope, uphill_factor,
            arrival_radius, stopped_speed
        }) {
            if (!std::isfinite(value) || value <= 0.0) {
                throw std::invalid_argument("Local planner parameters must be finite and positive");
            }
        }
        if (braking > max_braking || uphill_factor < 1.0 || stopped_speed >= cruise_speed ||
            !std::isfinite(response_time) || response_time < 0.0) {
            throw std::invalid_argument("Incompatible local planner limits");
        }
    }

    Potential::Potential(const Settings& settings, double initial_offset)
        :   m_radius(settings.groove_width + 2.0 * initial_offset),
            m_slope(settings.slope),
            m_braking(settings.braking),
            m_uphill_factor(settings.uphill_factor)
    {
        settings.validate();
        if (!std::isfinite(m_radius) || initial_offset < 0.0) {
            throw std::invalid_argument("Invalid initial lateral distance");
        }
    }

    double Potential::radius() const noexcept {
        return m_radius;
    }

    double Potential::value(double distance, double remaining, double speed) const {
        constexpr double pi = std::numbers::pi;
        const double phase = pi * std::min(distance / m_radius, 1.0);
        const double groove = m_radius * (1.0 - std::cos(phase)) / pi;
        const double stop = speed * speed / (2.0 * m_braking);
        return groove + m_slope * (stop + std::abs(remaining - stop));
    }

    double Potential::change(double before, double after) const {
        const double difference = after - before;
        return difference > 0.0 ? m_uphill_factor * difference : difference;
    }

    const Rollout* Plan::best() const noexcept {
        return selected ? &candidates[*selected] : nullptr;
    }

    RolloutPlanner::RolloutPlanner(Route route, models::AckermannFlow model, Settings settings)
        :   m_route(std::move(route)),
            m_motion(std::move(model)),
            m_settings(settings)
    {
        m_settings.validate();
    }

    const Route& RolloutPlanner::route() const noexcept {
        return m_route;
    }

    RolloutPlanner::Cursor RolloutPlanner::project(
        glm::dvec2 position,
        const Cursor& previous) const
    {
        // A stationary car cannot silently advance to a different visit at a crossing.
        const double reach = 1.5 * glm::distance(previous.position, position);
        const double s = previous.projection.s;
        const auto projection = m_route.project(
            position,
            std::max(m_route.begin(m_leg), s - reach),
            std::min(m_route.end(m_leg), s + reach)
        );
        return {position, projection};
    }

    double RolloutPlanner::remaining(const Cursor& cursor) const {
        const double end = m_route.end(m_leg);
        const double direct = glm::distance(cursor.position, m_route.position(end));
        return std::max(end - cursor.projection.s, direct);
    }

    bool RolloutPlanner::stationary(const Rollout& candidate) const {
        for (const auto& state : candidate.states) {
            if (std::abs(state.forward_velocity) > m_settings.stopped_speed) {
                return false;
            }
        }
        return true;
    }

    double RolloutPlanner::velocity_target(const Plan& plan) const {
        const auto& next = plan.best()->states[1];
        const double speed = next.forward_velocity * plan.direction;
        if (speed <= 0.0 || plan.remaining <= m_settings.arrival_radius) {
            return 0.0;
        }

        // An observed overspeed can persist in the physical prediction while
        // braking. Never feed it back as a higher setpoint. Solve
        // v * response_time + v² / (2 * braking) <= available distance.
        // A lateral error cannot increase the room left along the route.
        const double arc = m_route.end(plan.leg) - plan.progress;
        const double radius = m_settings.arrival_radius;
        const double lateral = plan.distance;
        const double margin = std::sqrt(std::max(0.0, radius * radius - lateral * lateral));
        const double distance = std::max(0.0, arc - margin);
        const double offset = m_settings.braking * m_settings.response_time;
        const double limit = std::sqrt(offset * offset + 2.0 * m_settings.braking * distance)
            - offset;
        return plan.direction * std::min({speed, m_settings.cruise_speed, limit});
    }

    double RolloutPlanner::steering_target(const Rollout& candidate) const {
        // Select the angle the wheels should reach when the setpoint takes
        // effect, within the already checked trajectory.
        const double sample = std::clamp(
            m_settings.response_time / dt,
            1.0,
            static_cast<double>(candidate.states.size() - 1)
        );
        return candidate.states[static_cast<std::size_t>(std::round(sample))].steering_angle;
    }

    Plan RolloutPlanner::predict(const VehicleState& measured) {
        m_motion.validate(measured);
        const auto position = measured.position;
        if (m_cursor) {
            m_cursor = project(position, *m_cursor);
        } else {
            const double start = m_route.begin(m_leg);
            const auto upper = std::min(m_route.end(m_leg), start + m_settings.groove_width);
            m_cursor = Cursor{position, m_route.project(position, start, upper)};
        }

        const Potential field(m_settings, m_cursor->projection.distance);
        Plan result;
        result.leg = m_leg;
        result.direction = m_route.direction(m_leg);
        result.progress = m_cursor->projection.s;
        result.distance = m_cursor->projection.distance;
        result.remaining = remaining(*m_cursor);
        result.radius = field.radius();
        const double speed = measured.forward_velocity * result.direction;
        result.required_braking = required_brake(speed, result.remaining, m_settings.max_braking);

        // Stop at the end plane. Only assess a missed stop once at rest:
        // delayed scan corrections can still move the axle back into tolerance.
        if (result.progress == m_route.end(m_leg) && result.remaining > m_settings.arrival_radius) {
            result.status = std::abs(speed) > m_settings.stopped_speed
                ? Status::Stopping : Status::Stalled;
            result.target_steering = measured.steering_angle;
            return result;
        }

        if (result.remaining <= m_settings.arrival_radius &&
            std::abs(speed) <= m_settings.stopped_speed) {
            if (m_leg + 1 == m_route.leg_count()) {
                result.status = Status::Arrived;
            } else {
                result.status = Status::Switching;
                ++m_leg;
                const double start = m_route.begin(m_leg);
                m_cursor = Cursor{position, m_route.project(position, start, start)};
            }
            return result;
        }

        result.status = speed < -m_settings.stopped_speed ||
            result.required_braking >= m_settings.braking ||
            result.remaining <= m_settings.arrival_radius
            ? Status::Stopping : Status::Following;
        const double drive = m_settings.max_acceleration;
        const double brake = m_settings.braking;
        const std::array accelerations{
            0.0, drive / 2, drive, -brake / 2, -brake, -m_settings.max_braking
        };
        constexpr int levels = 5;
        for (const double acceleration : accelerations) {
            for (int i = 0; i <= levels * 2; ++i) {
                const int level = (i % 2 == 0 ? 1 : -1) * ((i + 1) / 2);
                const double steer = m_settings.max_steering_acceleration * level / levels;
                result.candidates.push_back(simulate(measured, field, acceleration, steer));
            }
        }
        std::stable_sort(result.candidates.begin(), result.candidates.end(), lower_loss);
        return result;
    }

    Rollout RolloutPlanner::simulate(
        VehicleState state,
        const Potential& potential,
        double acceleration,
        double steering_acceleration) const
    {
        auto cursor = *m_cursor;
        const int gear = m_route.direction(m_leg);
        double distance_left = remaining(cursor);
        double value = potential.value(
            cursor.projection.distance,
            distance_left,
            state.forward_velocity
        );

        Rollout result;
        result.states.reserve(1 + horizon / interval);
        result.states.push_back(state);
        for (auto time = 0ms; time < horizon; time += interval) {
            const double speed = state.forward_velocity * gear;
            const double required = required_brake(speed, distance_left, m_settings.max_braking);
            double longitudinal = acceleration;
            if (speed < -m_settings.stopped_speed) {
                longitudinal = m_settings.braking;
            } else if (distance_left <= m_settings.arrival_radius) {
                longitudinal = -m_settings.max_braking;
            } else if (required >= m_settings.braking) {
                longitudinal = -required;
            }

            // After a short steering pulse, bring the wheel rate back to zero.
            const double turn = time < steering_pulse ? steering_acceleration :
                std::clamp(
                    -state.steering_rate / dt,
                    -m_settings.max_steering_acceleration,
                    m_settings.max_steering_acceleration
                );
            state = advance(state, gear * longitudinal, turn);
            cursor = project(state.position, cursor);
            distance_left = remaining(cursor);
            const double next = potential.value(
                cursor.projection.distance,
                distance_left,
                state.forward_velocity
            );
            result.loss += potential.change(value, next);
            result.states.push_back(state);
            value = next;
        }
        return result;
    }

    VehicleState RolloutPlanner::advance(
        const VehicleState& state,
        double acceleration,
        double steering_acceleration) const
    {
        const int gear = m_route.direction(m_leg);
        const double speed = state.forward_velocity * gear;
        double next = speed + dt * acceleration * gear;
        if (speed < -m_settings.stopped_speed) {
            next = std::min(0.0, next);
        } else {
            const auto ceiling = std::max(m_settings.cruise_speed, speed - dt * m_settings.braking);
            next = std::clamp(next, 0.0, ceiling);
        }

        const double rate_limit = m_settings.max_steering_rate;
        const double rate = std::clamp(state.steering_rate, -rate_limit, rate_limit);
        const double next_rate = std::clamp(
            rate + dt * steering_acceleration,
            -rate_limit,
            rate_limit
        );
        const auto command = models::VehicleEvent::control(
            gear * (next - speed) / dt,
            rate,
            (next_rate - rate) / dt
        );
        const auto controlled = models::VehicleTransition{}(state, command);
        const simulation::Timestamp start{};
        return m_motion(controlled, start, start + interval);
    }
}
