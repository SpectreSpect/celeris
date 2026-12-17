#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "planet_model.h"

namespace {
    using namespace std::chrono_literals;
    using namespace celeris::models;
    using celeris::simulation::Duration;
    using celeris::simulation::Timestamp;

    void require(bool condition, const char* message) {
        if (!condition) {
            throw std::runtime_error(message);
        }
    }

    void close(double actual, double expected, double tolerance, const char* message) {
        require(std::abs(actual - expected) <= tolerance, message);
    }

    template<class Callable, class... Args>
    void expect_invalid(const Callable& function, const Args&... args) {
        try {
            static_cast<void>(function(args...));
        } catch (const std::invalid_argument&) {
            return;
        }
        throw std::runtime_error("Invalid planet input accepted");
    }

    [[nodiscard]]
    PlanetState evolve(const PlanetFlow& flow, PlanetState state, Duration duration) {
        return flow(state, Timestamp{}, Timestamp{duration});
    }

    void test_impact_law() {
        const PlanetConfig config{.gravity = 0, .restitution = 0.6, .friction = 0.3};
        const PlanetState incoming{0, config.contact_radius(), 4, -5};
        const auto after = evolve(PlanetFlow{config}, incoming, 1ms);
        require(after.impacts == 1 && !after.contact, "Wrong mode after impact");
        close(after.vy, 3, 1e-12, "Wrong normal restitution");
        close(after.vx, 4 - 0.3 * 8, 1e-12, "Wrong tangential impulse");

        const PlanetState slow{0, config.contact_radius(), 0.1, -0.2};
        const auto settled = evolve(PlanetFlow{config}, slow, 1ms);
        close(settled.vy, 0, 1e-12, "Small bounce did not dissipate");
        close(settled.vx, 0.04, 1e-12, "Impact removed too much tangential speed");

        const PlanetState arriving{0, config.contact_radius() + 0.05, 0, -5};
        const auto boundary = evolve(PlanetFlow{config}, arriving, 10ms);
        require(boundary.impacts == 1, "An impact at the endpoint was delayed");
        close(boundary.vy, 3, 1e-12, "Endpoint returned the pre-impact state");
    }

    void test_fast_crossing_and_grazing() {
        PlanetConfig config{
            .radius = 1,
            .body_radius = 0.1,
            .gravity = 0.1,
            .restitution = 1,
            .friction = 0
        };
        const auto reflected = evolve(PlanetFlow{config}, {-4, 0, 200, 0}, 40ms);
        require(reflected.impacts == 1, "Fast body crossed the planet");
        require(reflected.vx < -190 && reflected.x < -1.1, "Wrong exit from fast impact");

        config.gravity = 0;
        const PlanetFlow flow{config};
        const auto grazing = evolve(flow, {-0.08, 1.0999, 16, 0}, 10ms);
        require(grazing.impacts == 1 && grazing.vy > 0, "Missed a grazing chord");
        const auto near_miss = evolve(flow, {-0.08, 1.1001, 16, 0}, 10ms);
        require(near_miss.impacts == 0 && near_miss.vy == 0, "Spurious grazing impact");
    }

    void test_contact_and_friction() {
        const PlanetConfig config{.restitution = 0.6, .friction = 0.3};
        const PlanetFlow flow{config};
        PlanetState state{0, 15, 3, -5};
        const double radius = config.contact_radius();
        for (int step = 0; step < 2000; ++step) {
            state = evolve(flow, state, 10ms);
            require(std::hypot(state.x, state.y) >= radius - 1e-9, "Planet penetration");
            require(
                state.friction_force <= config.friction * state.normal_force + 1e-10,
                "Friction exceeds the Coulomb bound"
            );
        }
        require(state.impacts > 0 && state.contact, "Body never settled");
        close(std::hypot(state.vx, state.vy), 0, 1e-9, "Sliding continued after rest");
        close(state.normal_force, config.gravity / radius / radius, 1e-9, "Wrong support");

        const PlanetTransition event{config};
        const PlanetState top{0, radius, 0, 0, 0, 0, true};
        const auto stuck = evolve(flow, event(top, PlanetEvent::wind(1, 0)), 1s);
        close(stuck.x, 0, 1e-12, "Static friction failed");
        close(stuck.friction_force, 1, 1e-12, "Static friction changed the applied force");
        const auto lift = evolve(flow, event(top, PlanetEvent::wind(0, 12)), 100ms);
        require(!lift.contact && lift.y > radius && lift.vy > 0, "Wind failed to lift the body");
        const auto fast = evolve(flow, event(top, PlanetEvent::impulse(14, 0)), 100ms);
        require(!fast.contact && std::hypot(fast.x, fast.y) > radius, "Negative reaction");
    }

    void test_orbit() {
        const PlanetConfig config;
        const double radius = 20;
        const double speed = std::sqrt(config.gravity / radius);
        const auto state = evolve(PlanetFlow{config}, {radius, 0, 0, speed}, 30s);
        require(!state.contact && state.impacts == 0, "Circular orbit hit the surface");
        const double energy = 0.5 * (state.vx * state.vx + state.vy * state.vy) -
            config.gravity / std::hypot(state.x, state.y);
        close(energy, -0.5 * config.gravity / radius, 1e-7, "Orbital energy drifted");
    }

    void test_events_and_replay() {
        const PlanetTransition event;
        const PlanetFlow flow;
        const auto launched = event({}, PlanetEvent::launch(0, 20, 2, 0));
        const auto jumping = event(launched, PlanetEvent::jump(3));
        require(jumping.vy == 3 && jumping.vx == 2, "Jump is not radial");
        require(launched.vy == 0, "Transition mutated a snapshot");

        const auto base = evolve(flow, {}, 1500ms);
        const auto corrected = event(base, PlanetEvent::jump(4));
        const auto future = evolve(flow, corrected, 2500ms);
        const auto intermediate = evolve(flow, corrected, 1200ms);
        require(evolve(flow, intermediate, 1300ms) == future, "Restart lost discrete state");
        require(evolve(flow, {}, 1500ms) == base, "Repeated query changed the trajectory");
    }

    void test_invalid_input() {
        const PlanetFlow flow;
        const PlanetTransition event;
        constexpr double nan = std::numeric_limits<double>::quiet_NaN();
        expect_invalid(flow, PlanetState{}, Timestamp{}, Timestamp{});
        expect_invalid(flow, PlanetState{0, 0}, Timestamp{}, Timestamp{1ms});
        expect_invalid(flow, PlanetState{.vx = nan}, Timestamp{}, Timestamp{1ms});
        expect_invalid(flow, PlanetState{.contact = true}, Timestamp{}, Timestamp{1ms});
        expect_invalid(event, PlanetState{}, PlanetEvent::jump(-1));
        expect_invalid(event, PlanetState{}, PlanetEvent::wind(nan, 0));
        expect_invalid(event, PlanetState{}, PlanetEvent::launch(0, 0, 0, 0));
        expect_invalid(event, PlanetState{}, PlanetEvent::impulse(0, nan));
        expect_invalid(&evolve, flow, PlanetState{}, -1ms);
        try {
            const PlanetFlow invalid{PlanetConfig{.restitution = 1.5}};
        } catch (const std::invalid_argument&) {
            return;
        }
        throw std::runtime_error("Superelastic restitution accepted");
    }
}

int main() {
    try {
        test_impact_law();
        test_fast_crossing_and_grazing();
        test_contact_and_friction();
        test_orbit();
        test_events_and_replay();
        test_invalid_input();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
