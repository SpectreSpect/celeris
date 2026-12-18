#include "navigation.h"

#include <cmath>
#include <stdexcept>

#include "../../a_star/footprint/footprint.h"
#include "../dynamics/live_vehicle_trajectory.h"

namespace celeris::local {
    namespace {
        using namespace std::chrono_literals;

        class MapPassage {
        public:
            MapPassage(Footprint& footprint, float ground)
                :   m_footprint(footprint),
                    m_ground(ground)
            {}

            bool operator()(std::span<const VehicleState> states) {
                m_poses.clear();
                m_poses.reserve(states.size());
                for (const auto& state : states) {
                    NonholonomicPos pose;
                    pose.pos = {
                        static_cast<float>(state.position.x),
                        m_ground,
                        static_cast<float>(state.position.y)
                    };
                    pose.theta = static_cast<float>(state.heading);
                    m_poses.push_back(pose);
                }
                return m_footprint.evaluate_path(m_poses).is_passible;
            }

        private:
            Footprint& m_footprint;
            float m_ground;
            std::vector<NonholonomicPos> m_poses;
        };

        Route global_route(std::span<const NonholonomicPos> path) {
            std::vector<planning::PathPoint> points;
            points.reserve(path.size());
            for (const auto& pose : path) {
                const planning::Pose axle{{pose.pos.x, pose.pos.z}, pose.theta};
                points.push_back({axle, pose.dir < 0.0f ? -1 : 1});
            }
            return Route(points);
        }
    }

    double observed_speed(
        const models::LiveVehicleTrajectory& trajectory,
        const Settings& settings)
    {
        const double speed = trajectory.state().forward_velocity;
        const auto& samples = trajectory.history();
        if (samples.empty() || std::abs(speed) > settings.braking * settings.response_time) {
            return speed;
        }

        constexpr auto window = 500ms;
        const double tolerance = settings.stopped_speed * simulation::to_seconds(window);
        const auto& latest = samples.back();
        glm::dvec2 low(latest.position.x, latest.position.z);
        auto high = low;
        auto previous = latest.time;
        for (auto it = samples.rbegin(); it != samples.rend(); ++it) {
            const glm::dvec2 position(it->position.x, it->position.z);
            low = glm::min(low, position);
            high = glm::max(high, position);
            if (previous - it->time > 100ms || glm::distance(low, high) > tolerance) {
                return speed;
            }
            if (latest.time - it->time >= window) {
                return 0.0;
            }
            previous = it->time;
        }
        return speed;
    }

    Navigation::Navigation(
        const VehicleGeometry& geometry,
        double steering_limit,
        Settings settings)
        :   m_motion(geometry.front_axle_from_rear - geometry.rear_axle_from_rear, steering_limit),
            m_settings(settings),
            m_wheel_radius(geometry.wheel_radius)
    {
        m_settings.validate();
    }

    void Navigation::set_route(std::span<const NonholonomicPos> path) {
        clear();
        try {
            m_planner.emplace(global_route(path), m_motion, m_settings);
        } catch (const std::invalid_argument&) {
            m_message = "No usable motion in the global route.";
        }
    }

    void Navigation::clear() {
        disarm(nullptr);
        m_planner.reset();
        m_plan = {};
        m_sensor_time.reset();
        m_last_tick.reset();
        m_last_scan = {};
        m_fresh = false;
        ++m_revision;
    }

    void Navigation::drive() {
        if (ready() && !m_driving) {
            m_last_tick.reset();
            m_last_command = Clock::now();
            m_driving = true;
            m_message = nullptr;
        }
    }

    void Navigation::disarm(const char* reason) noexcept {
        m_drive.stop();
        m_driving = false;
        m_message = reason;
    }

    void Navigation::stop() noexcept {
        disarm("Webots drive stopped.");
    }

    bool Navigation::fresh(Clock::time_point now) const {
        return now - m_last_measurement < 250ms && now - m_last_scan < 1s;
    }

    void Navigation::update(const models::LiveVehicleTrajectory& trajectory, Footprint& footprint) {
        if (!m_planner || !trajectory.has_pose()) {
            m_fresh = false;
            if (m_driving) {
                disarm("Vehicle pose lost.");
            }
            return;
        }

        const auto now = Clock::now();
        const auto time = trajectory.history().back().time;
        if (m_sensor_time && (time < *m_sensor_time || time - *m_sensor_time > 3s)) {
            clear();
            m_message = "Sensor clock changed. Build a new global path.";
            return;
        }
        if (!m_sensor_time) {
            m_corrections = trajectory.corrections();
        }
        if (time != m_sensor_time) {
            m_sensor_time = time;
            m_last_measurement = now;
        }
        if (m_corrections != trajectory.corrections()) {
            m_corrections = trajectory.corrections();
            m_last_scan = now;
        }
        m_fresh = fresh(now);
        if (!m_fresh || (m_driving && now - m_last_command >= 250ms)) {
            if (m_driving) {
                disarm("Sensor or control timeout. Drive stopped.");
            }
            return;
        }

        if (m_last_tick && time - *m_last_tick < RolloutPlanner::interval) {
            if (m_driving && now - m_last_command >= 80ms) {
                issue_command();
            }
            return;
        }
        const auto& axle = trajectory.transform();
        const auto contact = axle.position + glm::normalize(axle.rotation) *
            glm::vec3(0, -m_wheel_radius, 0);
        MapPassage passage(footprint, contact.y);
        auto state = trajectory.state();
        if (now - m_last_scan < 250ms) {
            state.forward_velocity = observed_speed(trajectory, m_settings);
        }
        // Wheel measurements can lag the actuator request. Estimate the actual
        // rate over two successive planning samples on the sensor clock.
        if (m_last_tick) {
            const double dt = simulation::elapsed_seconds(*m_last_tick, time);
            state.steering_rate = (state.steering_angle - m_previous_steering) / dt;
        }
        m_previous_steering = state.steering_angle;
        m_last_tick = time;
        m_plan = m_planner->plan(state, passage);
        ++m_revision;

        if (m_driving) {
            issue_command();
        }
    }

    void Navigation::issue_command() {
        if (!fresh(Clock::now()) || Clock::now() - m_last_command >= 250ms) {
            disarm("Sensor or control timeout. Drive stopped.");
            return;
        }
        if (m_plan.status == Status::Stalled || m_plan.status == Status::Arrived ||
            m_plan.status == Status::Blocked) {
            m_message = nullptr;
            disarm(message());
            return;
        }

        const auto sent = m_drive.send(m_plan.target_speed, m_plan.target_steering);
        if (sent == WebotsDrive::Result::Pending) {
            m_message = "Connecting to Webots...";
            return;
        }
        if (sent == WebotsDrive::Result::Failed) {
            disarm("Webots bridge unavailable. Check sd_vehicle and restart drive.");
            return;
        }
        m_message = nullptr;
        m_last_command = Clock::now();
    }

    bool Navigation::driving() const noexcept {
        return m_driving;
    }

    bool Navigation::ready() const noexcept {
        return m_fresh && m_plan.best() != nullptr;
    }

    const char* Navigation::message() const noexcept {
        if (m_message) {
            return m_message;
        }
        if (!m_planner) {
            return "Build a global path from the Gazelle.";
        }
        if (!m_fresh) {
            return "Waiting for live measurements.";
        }
        switch (m_plan.status) {
        case Status::Following:
            return m_driving ? "Driving in Webots" : "Preview only";
        case Status::Stopping:
            return "Braking";
        case Status::Switching:
            return "Stopped for direction change";
        case Status::Arrived:
            return "Destination reached";
        case Status::Blocked:
            return "No passable local trajectory";
        case Status::Stalled:
            return "No further progress. Check the route and replan.";
        }
        return "";
    }

    const Plan& Navigation::plan() const noexcept {
        return m_plan;
    }

    std::uint64_t Navigation::revision() const noexcept {
        return m_revision;
    }
}
