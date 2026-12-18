#pragma once

#include <cmath>
#include <stdexcept>
#include <variant>

#include "../ackermann_dynamics.h"
#include "../clock.h"

namespace celeris::models {
    /*
        Each positive interval is one native Ackermann step. The trajectory owns
        the grid and splits steps at events. Position is the planar rear-axle
        centre in metres. Angles are in radians and rates use seconds.
    */
    class AckermannFlow {
    public:
        AckermannFlow(double wheel_base, double max_steering_angle)
            :   m_dynamics(wheel_base, max_steering_angle),
                m_max_steering_angle(max_steering_angle)
        {
            if (!std::isfinite(wheel_base)) {
                throw std::invalid_argument("Non-finite wheelbase");
            }
        }

        void validate(const VehicleState& state) const {
            if (!std::isfinite(state.position.x) || !std::isfinite(state.position.y) ||
                !std::isfinite(state.heading) || !std::isfinite(state.forward_velocity) ||
                !std::isfinite(state.forward_acceleration) ||
                !std::isfinite(state.steering_angle) ||
                !std::isfinite(state.steering_rate) ||
                !std::isfinite(state.steering_acceleration)) {
                throw std::invalid_argument("Non-finite vehicle state");
            }
            if (std::abs(state.steering_angle) > m_max_steering_angle) {
                throw std::invalid_argument("Steering angle exceeds the configured limit");
            }
        }

        [[nodiscard]]
        VehicleState operator()(
            const VehicleState& state,
            simulation::Timestamp from,
            simulation::Timestamp to) const
        {
            validate(state);
            VehicleState result = state;
            m_dynamics.simulate_step_inplace(result, simulation::elapsed_seconds(from, to));
            validate(result);
            return result;
        }

    private:
        AckermannDynamics m_dynamics;
        double m_max_steering_angle;
    };

    struct VehicleEvent {
        struct Control {
            double forward_acceleration;
            double steering_rate;
            double steering_acceleration;

            bool operator==(const Control&) const = default;
        };

        struct PoseCorrection {
            glm::dvec2 position;
            double heading;

            bool operator==(const PoseCorrection&) const = default;
        };

        struct HeadingCorrection {
            double heading;

            bool operator==(const HeadingCorrection&) const = default;
        };

        struct Steering {
            double angle;

            bool operator==(const Steering&) const = default;
        };

        struct Velocity {
            double speed;

            bool operator==(const Velocity&) const = default;
        };

        std::variant<Control, PoseCorrection, Velocity, Steering, HeadingCorrection> value;

        bool operator==(const VehicleEvent&) const = default;

        [[nodiscard]]
        static VehicleEvent control(
            double forward_acceleration,
            double steering_rate,
            double steering_acceleration = 0.0)
        {
            return {Control{forward_acceleration, steering_rate, steering_acceleration}};
        }

        [[nodiscard]]
        static VehicleEvent correct_pose(glm::dvec2 position, double heading) {
            return {PoseCorrection{position, heading}};
        }

        [[nodiscard]]
        static VehicleEvent correct_heading(double heading) {
            return {HeadingCorrection{heading}};
        }

        [[nodiscard]]
        static VehicleEvent steering(double angle) {
            return {Steering{angle}};
        }

        [[nodiscard]]
        static VehicleEvent velocity(double forward_velocity) {
            return {Velocity{forward_velocity}};
        }
    };

    /*
        Inputs replace only the indicated components. In particular a delayed
        pose correction does not undo a velocity measurement or steering command.
        A new rate command defaults to constant rate until another event or
        steering saturation in the native model.
    */
    struct VehicleTransition {
        using HeadingCorrection = VehicleEvent::HeadingCorrection;

        void validate(const VehicleEvent& event) const {
            if (const auto* control = std::get_if<VehicleEvent::Control>(&event.value)) {
                if (!std::isfinite(control->forward_acceleration) ||
                    !std::isfinite(control->steering_rate) ||
                    !std::isfinite(control->steering_acceleration)) {
                    throw std::invalid_argument("Non-finite vehicle control");
                }
            } else if (const auto* pose = std::get_if<VehicleEvent::PoseCorrection>(&event.value)) {
                if (!std::isfinite(pose->position.x) || !std::isfinite(pose->position.y) ||
                    !std::isfinite(pose->heading)) {
                    throw std::invalid_argument("Non-finite vehicle pose correction");
                }
            } else if (const auto* angle = std::get_if<HeadingCorrection>(&event.value)) {
                if (!std::isfinite(angle->heading)) {
                    throw std::invalid_argument("Non-finite vehicle heading correction");
                }
            } else if (const auto* wheel = std::get_if<VehicleEvent::Steering>(&event.value)) {
                if (!std::isfinite(wheel->angle)) {
                    throw std::invalid_argument("Non-finite steering measurement");
                }
            } else if (!std::isfinite(std::get<VehicleEvent::Velocity>(event.value).speed)) {
                throw std::invalid_argument("Non-finite vehicle velocity");
            }
        }

        [[nodiscard]]
        VehicleState operator()(const VehicleState& state, const VehicleEvent& event) const {
            validate(event);
            VehicleState result = state;
            if (const auto* control = std::get_if<VehicleEvent::Control>(&event.value)) {
                result.forward_acceleration = control->forward_acceleration;
                result.steering_rate = control->steering_rate;
                result.steering_acceleration = control->steering_acceleration;
            } else if (const auto* pose = std::get_if<VehicleEvent::PoseCorrection>(&event.value)) {
                result.position = pose->position;
                result.heading = pose->heading;
            } else if (const auto* angle = std::get_if<HeadingCorrection>(&event.value)) {
                result.heading = angle->heading;
            } else if (const auto* wheel = std::get_if<VehicleEvent::Steering>(&event.value)) {
                result.steering_angle = wheel->angle;
                result.steering_rate = 0.0;
                result.steering_acceleration = 0.0;
            } else {
                result.forward_velocity = std::get<VehicleEvent::Velocity>(event.value).speed;
            }
            return result;
        }
    };
}
