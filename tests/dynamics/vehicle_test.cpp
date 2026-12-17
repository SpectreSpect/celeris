#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "autopilot/dynamics/models/ackermann.h"

namespace {
    using namespace std::chrono_literals;
    using celeris::models::AckermannFlow;
    using celeris::models::VehicleEvent;
    using celeris::models::VehicleTransition;
    using celeris::simulation::Timestamp;

    constexpr double wheelbase = 4.29;
    constexpr double steering_limit = 0.6;

    void require(bool condition, const char* message) {
        if (!condition) {
            throw std::runtime_error(message);
        }
    }

    template<class Validator, class Input>
    void expect_invalid(const Validator& validator, const Input& input) {
        try {
            validator.validate(input);
        } catch (const std::invalid_argument&) {
            return;
        }
        throw std::runtime_error("Invalid model input accepted");
    }

    void matches_native_steps() {
        const AckermannFlow flow(wheelbase, steering_limit);
        const AckermannDynamics native(wheelbase, steering_limit);
        VehicleState state{
            .position = {2.0, -3.0},
            .heading = 3.13,
            .forward_velocity = 8.0,
            .forward_acceleration = -1.5,
            .steering_angle = 0.45,
            .steering_rate = 0.9,
            .steering_acceleration = 0.2
        };
        auto time = Timestamp{-15ms};
        for (auto interval : {5ms, 10ms, 100ms, 75ms, 80ms}) {
            auto expected = state;
            native.simulate_step_inplace(expected, std::chrono::duration<double>(interval).count());
            const auto next = flow(state, time, time + interval);
            require(expected == next, "Adapter differs from the native Ackermann step");
            state = next;
            time += interval;
        }
        require(state.steering_angle == steering_limit, "Steering did not saturate");
        require(state.steering_rate == 0.0, "Saturation did not stop outward steering");
        require(state.heading < 0.0, "Heading did not wrap at pi");
    }

    void events_preserve_other_components() {
        const VehicleTransition transition;
        VehicleState state{
            .position = {1.0, 2.0},
            .heading = 0.4,
            .forward_velocity = 3.0,
            .steering_angle = 0.1
        };
        auto expected = state;
        const auto command = VehicleEvent::control(1.0, 0.5, 0.2);
        state = transition(state, command);
        expected.forward_acceleration = 1.0;
        expected.steering_rate = 0.5;
        expected.steering_acceleration = 0.2;
        require(state == expected, "Control changed the pose or velocity");

        state = transition(state, VehicleEvent::correct_pose({-2.0, 4.0}, 0.0));
        expected.position = {-2.0, 4.0};
        expected.heading = 0.0;
        require(state == expected, "Pose correction changed motion or controls");

        state = transition(state, VehicleEvent::velocity(-1.0));
        expected.forward_velocity = -1.0;
        require(state == expected, "Velocity correction changed other components");
        state = transition(state, VehicleEvent::control(0.0, 0.0));
        require(state.steering_acceleration == 0.0, "Stale angular acceleration survived command");
        const AckermannFlow flow(wheelbase, steering_limit);
        const auto next = flow(state, Timestamp{}, Timestamp{10ms});
        require(next.position.x < state.position.x, "Reverse command did not move backwards");
    }

    void invalid_inputs() {
        const AckermannFlow flow(wheelbase, steering_limit);
        const VehicleTransition transition;
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const double infinity = std::numeric_limits<double>::infinity();
        expect_invalid(flow, VehicleState{.steering_angle = -0.61});
        expect_invalid(flow, VehicleState{.forward_velocity = infinity});
        expect_invalid(transition, VehicleEvent::control(nan, 0.0));
        expect_invalid(transition, VehicleEvent::control(0.0, 0.0, infinity));
        expect_invalid(transition, VehicleEvent::correct_pose({1.0, nan}, 0.0));
        expect_invalid(transition, VehicleEvent::velocity(-infinity));
    }
}

int main() {
    try {
        matches_native_steps();
        events_preserve_other_components();
        invalid_inputs();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
