#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iostream>

#include "autopilot/dynamics/live_vehicle_trajectory.h"
#include "autopilot/local_planner/navigation.h"
#include "trajectory_contract_tests.h"

namespace {
    using namespace std::chrono_literals;
    using celeris::models::LiveVehicleTrajectory;
    using celeris::tests::require_trajectory;
    using std::chrono::nanoseconds;

    constexpr double steering_limit = 0.6;
    constexpr auto epoch = 1'700'000'000s + 17ns;

    Odometry straight_scan(
        const VehicleGeometry& geometry,
        nanoseconds time,
        float axle_x,
        float speed)
    {
        Odometry scan;
        scan.timestamp_ns = time.count();
        scan.position = {
            axle_x + geometry.lidar_from_rear - geometry.rear_axle_from_rear,
            geometry.lidar_height,
            geometry.lidar_from_left - geometry.size.x * 0.5f
        };
        scan.linear_velocity.x = speed;
        return scan;
    }

    Odometry imu(nanoseconds time, float acceleration = 0.0f) {
        Odometry sample;
        sample.sensor_type = TYPE_IMU;
        sample.timestamp_ns = time.count();
        sample.linear_acceleration.x = acceleration;
        return sample;
    }

    void check_first_scan(VehicleGeometry geometry) {
        geometry.lidar_from_left += 0.25f;
        LiveVehicleTrajectory live(geometry, steering_limit);
        live.observe_imu(imu(epoch - 20ms, 1));
        require_trajectory(!live.has_pose(), "IMU invented a pose before the first scan");
        require_trajectory(
            live.history().empty() && live.prediction().empty(),
            "Trajectory was visible before the first scan"
        );

        Odometry scan;
        scan.timestamp_ns = epoch.count();
        scan.position = {14, 3, -7};
        scan.orientation = glm::angleAxis(-glm::half_pi<float>(), glm::vec3(0, 1, 0));
        scan.linear_velocity = {0, 0, 3};
        live.correct_pose(scan);

        const glm::vec3 axle{
            14.25f,
            3.0f + geometry.wheel_radius - geometry.lidar_height,
            -7.0f + geometry.rear_axle_from_rear - geometry.lidar_from_rear
        };
        require_trajectory(live.has_pose(), "First scan did not anchor the trajectory");
        require_trajectory(
            live.history().size() == 1 && !live.history().front().applied_event,
            "The initial state was marked as a discrete event"
        );
        require_trajectory(live.steps() == 0, "Integrated from zero to the sensor epoch");
        require_trajectory(
            glm::distance(live.transform().position, axle) < 1e-5f,
            "Incorrect rotated LiDAR to rear axle offset"
        );

        live.observe_imu(imu(epoch + 1s));
        require_trajectory(
            glm::distance(live.transform().position, axle + glm::vec3(0, 0, 3)) < 1e-5f,
            "Projection of speed or time since first scan is incorrect"
        );
    }

    void check_late_scan(const VehicleGeometry& geometry) {
        LiveVehicleTrajectory ordered(geometry, steering_limit);
        LiveVehicleTrajectory delayed(geometry, steering_limit);
        const auto first = straight_scan(geometry, epoch, 0, 1);
        auto correction = straight_scan(geometry, epoch + 250ms, 20, 4);
        correction.position.y += 1.0f;
        ordered.correct_pose(first);
        delayed.correct_pose(first);
        ordered.correct_pose(correction);

        for (const auto& sample : {imu(epoch + 500ms, 2), imu(epoch + 1500ms)}) {
            ordered.observe_imu(sample);
            delayed.observe_imu(sample);
        }
        const auto before = delayed.state();
        delayed.correct_pose(correction);

        require_trajectory(delayed.corrections() == 2, "Delayed scan was discarded");
        require_trajectory(delayed.state() != before, "Delayed scan left the old forecast in use");
        require_trajectory(delayed.state() == ordered.state(), "Result depends on delivery order");
        require_trajectory(
            delayed.history() == ordered.history() && delayed.prediction() == ordered.prediction(),
            "Late correction left stale geometry"
        );
        std::size_t events = 0;
        for (const auto& sample : delayed.history()) {
            const auto time = sample.time.time_since_epoch() - epoch;
            const float height = geometry.wheel_radius + (time < 250ms ? 0.0f : 1.0f);
            require_trajectory(
                std::abs(sample.position.y - height) < 1e-5f,
                "Applied a height correction to the wrong part of the trace"
            );
            if (!sample.applied_event) {
                continue;
            }
            ++events;
            const double x = sample.position.x;
            require_trajectory(
                (time == 250ms && std::abs(x - 20) < 1e-5) ||
                (time == 500ms && std::abs(x - 21) < 1e-5) ||
                (time == 1500ms && std::abs(x - 26) < 1e-5),
                "Marker does not show the post-event position"
            );
        }
        require_trajectory(events == 3, "Missing or duplicated event timestamps after replay");
        // 0.25 s at 4 m/s, followed by 1 s accelerating from 4 to 6 m/s.
        require_trajectory(
            std::abs(delayed.state().position.x - 26) < 1e-5 &&
            std::abs(delayed.state().forward_velocity - 6) < 1e-8,
            "Later IMU measurements were lost after the delayed correction"
        );
    }

    void check_steering_and_reset(const VehicleGeometry& geometry) {
        LiveVehicleTrajectory live(geometry, steering_limit);
        live.correct_pose(straight_scan(geometry, epoch, 0, 4));
        live.set_steering(0.3);
        require_trajectory(
            live.history().size() == 1 && live.history().front().applied_event,
            "Steering at the initial time did not update its marker"
        );
        const auto forecast = live.prediction();
        live.observe_imu(imu(epoch + 1s));
        require_trajectory(
            forecast.size() == 31 && forecast[10] == live.transform().position,
            "Turning prediction diverged from live dynamics"
        );

        const auto wheelbase = geometry.front_axle_from_rear - geometry.rear_axle_from_rear;
        const double radius = wheelbase / std::tan(0.3);
        const double angle = 4.0 / radius;
        const glm::dvec2 expected{radius * std::sin(angle), radius * (1 - std::cos(angle))};
        require_trajectory(
            glm::distance(live.state().position, expected) < 1e-5 &&
            std::abs(live.state().heading - angle) < 1e-8,
            "Measured steering did not produce the expected circular arc"
        );
        const auto nose = live.transform().rotation * glm::vec3(1, 0, 0);
        require_trajectory(
            std::abs(std::atan2(nose.z, nose.x) - angle) < 1e-6,
            "Rendered heading disagrees with the dynamics"
        );

        live.reset();
        require_trajectory(
            live.history().empty() && live.prediction().empty(),
            "Reset left stale trajectory geometry"
        );
        require_trajectory(
            !live.has_pose() && live.corrections() == 0 && live.steps() == 0,
            "Reset left stale observations or cached dynamics"
        );
        require_trajectory(
            live.transform().position == glm::vec3(0, geometry.wheel_radius, 0),
            "Reset did not place the wheels on the ground"
        );
        live.correct_pose(straight_scan(geometry, 0ns, 0, 2));
        live.observe_imu(imu(1s));
        require_trajectory(
            glm::distance(live.state().position, glm::dvec2(2, 0)) < 1e-5,
            "Previous clock or steering survived reset"
        );
    }

    void check_prediction(const VehicleGeometry& geometry) {
        LiveVehicleTrajectory live(geometry, steering_limit);
        live.correct_pose(straight_scan(geometry, epoch, 10, -2));
        live.observe_imu(imu(epoch + 15ms, -1));
        const auto state = live.state();
        const auto revision = live.revision();
        const auto steps = live.steps();
        const auto points = live.prediction();
        require_trajectory(
            !points.empty() && points.front() == live.transform().position &&
            std::abs(points.back().x - (10.0 - 0.03 - 6.0 - 4.5)) < 1e-5,
            "Reverse prediction lost speed or acceleration"
        );
        require_trajectory(
            live.state() == state && live.steps() == steps && live.revision() == revision &&
            live.history().size() == 2 && live.history().back().position == points.front(),
            "A preview affected the live trajectory"
        );

        live.observe_imu(imu(epoch + 3015ms));
        require_trajectory(
            live.transform().position == points.back() && live.revision() != revision,
            "Off-grid prediction did not match the next live observation"
        );
        live.correct_pose(straight_scan(geometry, epoch + 10s, 50, 0));
        const auto stopped = live.prediction();
        require_trajectory(
            live.history().size() == 1 && !live.history().front().applied_event &&
            stopped.front() == stopped.back() && stopped.front() == live.transform().position,
            "New session connected the old trace to a stationary vehicle"
        );
    }

    void check_stop_observation(const VehicleGeometry& geometry) {
        const celeris::local::Settings settings{.response_time = 0.2};
        for (const int sign : {-1, 1}) {
            LiveVehicleTrajectory live(geometry, steering_limit);
            const float drift = sign * 0.10f;
            live.correct_pose(straight_scan(geometry, 0ms, 0.0f, drift));
            require_trajectory(
                observed_speed(live, settings) == live.state().forward_velocity,
                "A single pose was treated as stationary evidence"
            );
            for (int i = 1; i <= 6; ++i) {
                live.correct_pose(straight_scan(geometry, i * 100ms, 0.0f, drift));
            }
            require_trajectory(
                observed_speed(live, settings) == 0.0 && live.state().forward_velocity == drift,
                "Stationary observation failed or mutated the live estimator"
            );
            for (int i = 1; i <= 6; ++i) {
                const auto time = 600ms + i * 100ms;
                live.correct_pose(straight_scan(geometry, time, 0.01f * sign * i, drift));
            }
            require_trajectory(
                observed_speed(live, settings) == drift,
                "A slowly moving vehicle was classified as stopped"
            );
        }
    }

    void check_history_window(const VehicleGeometry& geometry) {
        LiveVehicleTrajectory live(geometry, steering_limit);
        live.correct_pose(straight_scan(geometry, 0ns, 0, 1));
        for (auto time = 1s; time <= 6s; time += 1s) {
            live.observe_imu(imu(time));
        }

        const auto prediction = live.state();
        const auto revision = live.revision();
        for (const auto time : {nanoseconds{1s}, 3s - 1ns}) {
            live.correct_pose(straight_scan(geometry, time, 80, 5));
            require_trajectory(
                live.corrections() == 1 && live.state() == prediction &&
                live.revision() == revision,
                "A scan older than the history window changed the prediction"
            );
        }

        live.correct_pose(straight_scan(geometry, 3s, 0, 3));
        require_trajectory(
            live.corrections() == 2 && std::abs(live.state().position.x - 9) < 1e-5,
            "A scan exactly at the history boundary was rejected"
        );
        live.correct_pose(straight_scan(geometry, 4s, 20, 2));
        require_trajectory(
            live.corrections() == 3 && std::abs(live.state().position.x - 24) < 1e-5,
            "Valid late correction was lost after trimming history"
        );
        require_trajectory(
            live.history().front().time.time_since_epoch() == 0s &&
            live.history().back().position == live.transform().position,
            "Rebase dropped the earlier trail or its corrected endpoint"
        );
        for (auto time = 7s; time <= 125s; time += 1s) {
            live.observe_imu(imu(time));
        }
        require_trajectory(
            live.history().front().time.time_since_epoch() == 5s &&
            live.history().back().time.time_since_epoch() == 125s,
            "Trace did not retain the last two minutes"
        );
    }
}

int main() {
    try {
        const auto config = std::filesystem::path(CELERIS_SOURCE_DIR) /
            "configs/vehicles/gazelle_next_sim.yaml";
        const auto geometry = load_vehicle_geometry(config);
        check_first_scan(geometry);
        check_late_scan(geometry);
        check_steering_and_reset(geometry);
        check_prediction(geometry);
        check_stop_observation(geometry);
        check_history_window(geometry);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
