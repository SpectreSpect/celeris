#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iostream>

#include "autopilot/dynamics/live_vehicle_trajectory.h"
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
        const auto correction = straight_scan(geometry, epoch + 250ms, 20, 4);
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
        live.observe_imu(imu(epoch + 1s));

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

    void check_history_window(const VehicleGeometry& geometry) {
        LiveVehicleTrajectory live(geometry, steering_limit);
        live.correct_pose(straight_scan(geometry, 0ns, 0, 1));
        for (auto time = 1s; time <= 6s; time += 1s) {
            live.observe_imu(imu(time));
        }

        const auto prediction = live.state();
        for (const auto time : {nanoseconds{1s}, 3s - 1ns}) {
            live.correct_pose(straight_scan(geometry, time, 80, 5));
            require_trajectory(
                live.corrections() == 1 && live.state() == prediction,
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
        check_history_window(geometry);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
