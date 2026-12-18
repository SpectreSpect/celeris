#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <numbers>
#include <span>
#include <stdexcept>
#include <vector>

#include "autopilot/local_planner/rollout.h"

namespace {
    using namespace std::chrono_literals;
    using celeris::local::Plan;
    using celeris::local::Potential;
    using celeris::local::RolloutPlanner;
    using celeris::local::Route;
    using celeris::local::Settings;
    using celeris::local::Status;
    using celeris::models::AckermannFlow;
    using planning::PathPoint;

    constexpr double wheelbase = 4.29;
    constexpr double steering_limit = 0.7;
    constexpr double quarter_turn = std::numbers::pi / 2.0;

    void require(bool condition, const char* message) {
        if (!condition) {
            throw std::runtime_error(message);
        }
    }

    PathPoint point(double x, double z, int direction = 1, double heading = 0.0) {
        return {{{x, z}, heading}, direction};
    }

    void check_field() {
        const Settings settings{};
        const Potential field(settings, 0.0);
        const Potential far(settings, 6.0);
        const double radius = field.radius();
        require(radius > 0 && far.radius() > 6, "The vehicle is outside its own groove");
        require(
            far.value(6.01, 20, 0) > far.value(6, 20, 0),
            "There is no restoring gradient far from the route"
        );
        require(
            field.value(radius * 0.5, 5, 0) > field.value(0, 5, 0),
            "The centre of the groove is not a minimum"
        );

        constexpr double epsilon = 1e-6;
        const auto inside = field.value(radius - epsilon, 12, 0);
        const auto outside = field.value(radius + epsilon, 12, 0);
        require(std::abs(inside - outside) < 1e-5, "Jump in potential at the groove edge");
        const double grade = field.value(0, 2, 0) - field.value(0, 1, 0);
        const double distant_grade =
            field.value(2 * radius, 31, 0) - field.value(2 * radius, 30, 0);
        require(
            grade > 0.0 && std::abs(distant_grade - grade) < 1e-10,
            "Longitudinal grade depends on route position or vanishes outside the groove"
        );

        const double rim = field.value(radius, 8, 0);
        const double bottom = field.value(0, 8, 0);
        const double enter = field.change(rim, bottom);
        const double leave = field.change(bottom, rim);
        require(enter < 0 && leave > -enter, "A complete crossing was scored by endpoints only");

        const double speed = settings.cruise_speed;
        const double stop = speed * speed / (2 * settings.braking);
        for (const double signed_speed : {speed, -speed}) {
            const auto low = field.value(0, stop, signed_speed);
            require(
                field.value(0, stop + 0.1, signed_speed) > low &&
                field.value(0, stop - 0.1, signed_speed) > low,
                "The bottom of the field does not anticipate braking"
            );
        }
    }

    bool passable(std::span<const VehicleState>) {
        return true;
    }

    struct Trip {
        VehicleState measured;
        double largest_offset = 0.0;
        double peak_speed = 0.0;
        std::size_t switches = 0;
        bool reversed = false;
        bool braked = false;
    };

    Trip follow(std::span<const PathPoint> path) {
        const Settings settings{};
        RolloutPlanner planner(Route(path), AckermannFlow(wheelbase, steering_limit), settings);
        Trip trip;
        trip.measured.position = path.front().pose.position;
        trip.measured.heading = path.front().pose.heading;
        for (auto time = 0ms; time <= 18s; time += RolloutPlanner::interval) {
            const Plan plan = planner.plan(trip.measured, passable);
            const double speed = std::abs(trip.measured.forward_velocity);
            // A restricted progress window can stop short of the nearest
            // point just after a switch. Measure drift against the full leg.
            const auto& route = planner.route();
            const auto nearest = route.project(
                trip.measured.position,
                route.begin(plan.leg),
                route.end(plan.leg)
            );
            trip.largest_offset = std::max(trip.largest_offset, nearest.distance);
            trip.peak_speed = std::max(trip.peak_speed, speed);
            require(plan.leg == trip.switches, "Skipped or regressed a gear leg");
            require(speed <= settings.cruise_speed + 1e-8, "Exceeded cruise speed");

            if (plan.status == Status::Arrived || plan.status == Status::Switching) {
                const auto stop = planner.route().position(planner.route().end(plan.leg));
                require(!plan.best(), "A stopped vehicle received a movement command");
                require(speed <= settings.stopped_speed, "Shifted or arrived while moving");
                require(
                    glm::distance(trip.measured.position, stop) <= settings.arrival_radius,
                    "Stopped outside the requested arrival radius"
                );
                if (plan.status == Status::Arrived) {
                    require(trip.switches + 1 == planner.route().leg_count(), "Arrived too soon");
                    return trip;
                }
                ++trip.switches;
                continue;
            }

            const auto* best = plan.best();
            require(best && best->states.size() >= 2, "No control on an unobstructed route");
            require(best->states.front() == trip.measured, "Prediction lost its measured anchor");
            require(std::isfinite(best->loss), "Selected a non-finite rollout");
            // Execute only one control interval. The next decision starts from its result.
            trip.measured = best->states[1];
            const double velocity = trip.measured.forward_velocity;
            require(
                velocity * plan.direction >= -settings.stopped_speed,
                "Movement changed sign before the gear change"
            );
            trip.braked |= speed > 1 && std::abs(velocity) < speed - 1e-6;
            trip.reversed |= velocity < -settings.stopped_speed;
        }
        std::cerr << "Timed out at (" << trip.measured.position.x << ", "
            << trip.measured.position.y << "), speed " << trip.measured.forward_velocity
            << ", switches " << trip.switches << '\n';
        throw std::runtime_error("Closed loop did not finish in 18 seconds");
    }

    void check_straight_and_reverse() {
        const std::vector straight{point(0, 0), point(12, 0)};
        const auto run = follow(straight);
        require(run.peak_speed > 2.5 && run.braked, "Did not cruise and brake on a straight road");
        require(run.largest_offset < 0.05 && !run.reversed, "Drift on the straight road");

        const std::vector reverse{point(0, 0), point(7, 0), point(2, 0, -1)};
        const auto parking = follow(reverse);
        require(parking.switches == 1 && parking.reversed, "Did not reverse after the first leg");
        require(parking.braked && parking.largest_offset < 0.05, "Failed the straight gear change");
    }

    void check_turn() {
        constexpr double radius = 10.0;
        std::vector path{point(0, 0), point(4, 0)};
        for (int i = 1; i <= 40; ++i) {
            const double angle = quarter_turn * i / 40;
            const double x = 4 + radius * std::sin(angle);
            const double z = radius * (1 - std::cos(angle));
            path.push_back(point(x, z, 1, angle));
        }
        path.push_back(point(4 + radius, radius + 5, 1, quarter_turn));
        const auto trip = follow(path);
        require(!trip.reversed && trip.largest_offset < 0.6, "Cut across the corner");
        require(std::abs(trip.measured.heading - quarter_turn) < 0.2, "Poor exit heading");
    }

    void check_velocity_targets() {
        const Settings settings{.response_time = 0.2};
        for (const int gear : {1, -1}) {
            const std::vector path{point(0, 0), point(12 * gear, 0, gear)};
            RolloutPlanner planner(Route(path), AckermannFlow(wheelbase, steering_limit), settings);
            VehicleState state;
            state.forward_velocity = -gear * 0.01;
            const auto start = planner.plan(state, passable);
            require(start.target_speed * gear > 0.0, "Noise of opposite sign prevented startup");

            state.forward_velocity = gear * 4.0;
            const auto cruise = planner.plan(state, passable);
            require(
                cruise.target_speed * gear <= settings.cruise_speed,
                "Observed overspeed fed back into a speed command"
            );
            state.position.x = gear * 11.0;
            const auto approach = planner.plan(state, passable);
            const double speed = approach.target_speed * gear;
            const double travel = speed * settings.response_time +
                speed * speed / (2 * settings.braking);
            require(
                speed > 0.0 && travel <= approach.remaining - settings.arrival_radius + 1e-8,
                "Target velocity exceeds the stopping envelope"
            );
            state.position.x = gear * 12.5;
            const auto stopping = planner.plan(state, passable);
            require(
                stopping.status == Status::Stopping && stopping.target_speed == 0,
                "Did not hold zero speed while settling at the end plane"
            );
            state.forward_velocity = 0.0;
            const auto missed = planner.plan(state, passable);
            require(
                missed.status == Status::Stalled && !missed.best() && missed.target_speed == 0,
                "Drove beyond a missed stop"
            );
        }
    }

    void check_crossing() {
        const std::vector path{
            point(0, 0),
            point(15, 0),
            point(15, 15),
            point(2, 15),
            point(2, -15)
        };
        RolloutPlanner planner(Route(path), AckermannFlow(wheelbase, steering_limit), {});
        VehicleState measured;
        for (int i = 0; i <= 30; ++i) {
            // At x=2 the later branch is strictly closer than the current one.
            measured.position = {i * 0.1, 0.03};
            measured.forward_velocity = 2.0;
            const auto plan = planner.plan(measured, passable);
            require(plan.status == Status::Following && plan.best(), "Stopped at a crossing");
            require(
                std::abs(plan.progress - measured.position.x) < 1e-8,
                "Jumped to a distant visit at the crossing"
            );
        }
    }

    struct Wall {
        double x;
        std::size_t calls = 0;

        bool operator()(std::span<const VehicleState> states) {
            require(states.size() >= 2, "Checked a single state instead of the rollout");
            ++calls;
            for (const auto& state : states) {
                if (state.position.x >= x) {
                    return false;
                }
            }
            return true;
        }
    };

    void check_blocked() {
        const std::vector path{point(0, 0), point(12, 0)};
        RolloutPlanner planner(Route(path), AckermannFlow(wheelbase, steering_limit), {});
        Wall checker{0.0};
        const auto plan = planner.plan({}, checker);
        require(plan.status == Status::Blocked && !plan.best(), "Drove through a blocked route");
        require(
            checker.calls > 1 && checker.calls == plan.candidates.size(),
            "Blocked decision did not check every candidate"
        );
        for (const auto& candidate : plan.candidates) {
            require(candidate.rejected, "Missing collision rejection");
        }
        Wall close{0.1};
        const auto waiting = planner.plan({}, close);
        require(
            waiting.status == Status::Stalled && !waiting.best(),
            "A stationary fallback was mistaken for a usable route"
        );
        const auto retry = planner.plan({}, passable);
        require(retry.best() && retry.progress == 0, "Blocked rollouts changed measured progress");
        Wall ahead{2.5};
        const auto slower = planner.plan({}, ahead);
        require(
            slower.best() && slower.candidates.front().rejected && ahead.calls > 1,
            "Did not search for an admissible alternative"
        );
        require(
            ahead(slower.best()->states) && !ahead(retry.best()->states),
            "Obstacle checks did not change the selected trajectory"
        );
    }
}

int main() {
    try {
        check_field();
        check_straight_and_reverse();
        check_turn();
        check_velocity_targets();
        check_crossing();
        check_blocked();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
