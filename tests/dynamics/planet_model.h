#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <stdexcept>

#include "autopilot/dynamics/ode.h"

namespace celeris::models {
    /*
        SI units. The planet is fixed at the origin. gravity is GM, in m^3/s^2.
        The nonrotating body is a disk. Both the flow and the event handler must
        receive the same configuration. Wind is a held acceleration in world axes.
    */
    struct PlanetState {
        double x = -16;
        double y = 13;
        double vx = 6;
        double vy = 0;
        double wind_x = 0;
        double wind_y = 0;
        bool contact = false;
        std::uint64_t impacts = 0;
        double normal_force = 0;
        double friction_force = 0;

        bool operator==(const PlanetState&) const = default;
    };

    struct PlanetConfig {
        double radius = 10;
        double body_radius = 0.55;
        double gravity = 981;
        double restitution = 0.72;
        double friction = 0.18;
        double bounce_threshold = 0.25;
        double mass = 1;
        double drag = 0;

        [[nodiscard]]
        double contact_radius() const {
            return radius + body_radius;
        }

        void validate() const {
            if (!std::isfinite(contact_radius()) || radius <= 0 || body_radius <= 0 ||
                !std::isfinite(gravity) || gravity < 0 ||
                !std::isfinite(restitution) || restitution < 0 || restitution > 1 ||
                !std::isfinite(friction) || friction < 0 ||
                !std::isfinite(bounce_threshold) || bounce_threshold <= 0 ||
                !std::isfinite(mass) || mass <= 0 || !std::isfinite(drag) || drag < 0) {
                throw std::invalid_argument("Invalid planet parameters");
            }
        }

        bool operator==(const PlanetConfig&) const = default;
    };

    struct PlanetEvent {
        enum class Kind { jump, wind, impulse, launch };

        Kind kind;
        double x;
        double y;
        double vx = 0;
        double vy = 0;

        [[nodiscard]]
        static PlanetEvent jump(double outward_speed) {
            return {Kind::jump, outward_speed, 0};
        }

        [[nodiscard]]
        static PlanetEvent wind(double ax, double ay) {
            return {Kind::wind, ax, ay};
        }

        [[nodiscard]]
        static PlanetEvent impulse(double impulse_x, double impulse_y) {
            return {Kind::impulse, impulse_x, impulse_y};
        }

        [[nodiscard]]
        static PlanetEvent launch(double x, double y, double vx, double vy) {
            return {Kind::launch, x, y, vx, vy};
        }

        bool operator==(const PlanetEvent&) const = default;
    };

    namespace planet_detail {
        struct Surface {
            double distance;
            double nx;
            double ny;
            double radial;
            double tangent;

            explicit Surface(const PlanetState& state)
                :   distance(std::hypot(state.x, state.y)),
                    nx(state.x / distance),
                    ny(state.y / distance),
                    radial(nx * state.vx + ny * state.vy),
                    tangent(nx * state.vy - ny * state.vx)
            {}

            [[nodiscard]]
            double reaction(const PlanetState& state, const PlanetConfig& config) const {
                const double r = config.contact_radius();
                return config.gravity / r / r - tangent * tangent / r -
                    nx * state.wind_x - ny * state.wind_y;
            }
        };

        [[nodiscard]]
        inline double tolerance(const PlanetConfig& config) {
            return config.contact_radius() * 1e-12;
        }

        inline void validate_state(const PlanetState& s, const PlanetConfig& config) {
            const double distance = std::hypot(s.x, s.y);
            const double gap = distance - config.contact_radius();
            if (!std::isfinite(distance) || gap < -tolerance(config) ||
                !std::isfinite(std::hypot(s.vx, s.vy)) ||
                !std::isfinite(std::hypot(s.wind_x, s.wind_y)) ||
                !std::isfinite(s.normal_force) || s.normal_force < 0 ||
                !std::isfinite(s.friction_force) || s.friction_force < 0) {
                throw std::invalid_argument("Invalid planet state or body inside the surface");
            }
            if (s.contact && (gap > tolerance(config) || std::abs(Surface(s).radial) > 1e-9)) {
                throw std::invalid_argument("Surface contact requires a tangent velocity");
            }
        }

        struct Rate {
            double dx;
            double dy;
            double dvx;
            double dvy;
        };

        struct FlightEquation {
            const PlanetConfig& config;

            [[nodiscard]]
            Rate operator()(double, const PlanetState& s) const {
                // Extend gravity inside the planet for trial stages during impact localization.
                const double r = std::max(config.radius, std::hypot(s.x, s.y));
                const double scale = config.gravity / r / r / r;
                return {
                    s.vx,
                    s.vy,
                    s.wind_x - scale * s.x - config.drag * s.vx,
                    s.wind_y - scale * s.y - config.drag * s.vy
                };
            }
        };

        struct Arithmetic {
            [[nodiscard]]
            PlanetState advance(PlanetState state, const Rate& rate, double dt) const {
                state.x += dt * rate.dx;
                state.y += dt * rate.dy;
                state.vx += dt * rate.dvx;
                state.vy += dt * rate.dvy;
                return state;
            }
        };

        inline void release(PlanetState& state) {
            state.contact = false;
            state.normal_force = 0;
            state.friction_force = 0;
        }
    }

    class PlanetTransition {
    public:
        PlanetTransition() = default;

        explicit PlanetTransition(PlanetConfig config)
            :   m_config(config)
        {
            m_config.validate();
        }

        void validate(const PlanetEvent& event) const {
            if (!std::isfinite(event.x) || !std::isfinite(event.y) ||
                !std::isfinite(event.vx) || !std::isfinite(event.vy)) {
                throw std::invalid_argument("Planet event must be finite");
            }

            switch (event.kind) {
                case PlanetEvent::Kind::jump:
                    if (event.x < 0) {
                        throw std::invalid_argument("Jump speed must be nonnegative");
                    }
                    break;
                case PlanetEvent::Kind::launch:
                    planet_detail::validate_state({event.x, event.y, event.vx, event.vy}, m_config);
                    break;
                case PlanetEvent::Kind::wind:
                case PlanetEvent::Kind::impulse:
                    break;
                default:
                    throw std::invalid_argument("Unknown planet event");
            }
        }

        [[nodiscard]]
        PlanetState operator()(const PlanetState& state, const PlanetEvent& event) const {
            planet_detail::validate_state(state, m_config);
            validate(event);

            PlanetState next = state;
            switch (event.kind) {
                case PlanetEvent::Kind::jump: {
                    const planet_detail::Surface surface(state);
                    next.vx += event.x * surface.nx;
                    next.vy += event.x * surface.ny;
                    break;
                }
                case PlanetEvent::Kind::wind:
                    next.wind_x = event.x;
                    next.wind_y = event.y;
                    break;
                case PlanetEvent::Kind::impulse:
                    next.vx += event.x / m_config.mass;
                    next.vy += event.y / m_config.mass;
                    break;
                case PlanetEvent::Kind::launch:
                    next.x = event.x;
                    next.y = event.y;
                    next.vx = event.vx;
                    next.vy = event.vy;
                    break;
            }

            planet_detail::release(next);
            planet_detail::validate_state(next, m_config);
            const planet_detail::Surface surface(next);
            const double boundary = m_config.contact_radius() + planet_detail::tolerance(m_config);
            if (surface.distance <= boundary &&
                std::abs(surface.radial) <= 1e-12 && surface.reaction(next, m_config) >= 0) {
                next.contact = true;
                next.normal_force = m_config.mass * surface.reaction(next, m_config);
                planet_detail::validate_state(next, m_config);
            }
            return next;
        }

    private:
        PlanetConfig m_config;
    };

    /*
        A positive interval can contain both free flight and contact. RK4 trials
        bracket entry into the contact disk. Low-speed impacts settle when a
        compressive reaction is possible. Surface sliding uses a Coulomb impulse
        limited by both the normal impulse and the impulse needed to stop slip.
        All data needed to restart the calculation are in the returned state.
    */
    class PlanetFlow {
    public:
        PlanetFlow() = default;

        explicit PlanetFlow(PlanetConfig config)
            :   m_config(config)
        {
            m_config.validate();
        }

        void validate(const PlanetState& state) const {
            planet_detail::validate_state(state, m_config);
        }

        [[nodiscard]]
        PlanetState operator()(
            const PlanetState& state,
            simulation::Timestamp from,
            simulation::Timestamp to) const
        {
            if (to <= from) {
                throw std::invalid_argument("Planet flow must advance time");
            }
            validate(state);
            PlanetState result = state;
            constexpr auto step = std::chrono::milliseconds(10);
            while (from < to) {
                const auto end = from > simulation::Timestamp::max() - step
                    ? to : std::min(from + step, to);
                advance(result, simulation::to_seconds(end - from));
                validate(result);
                from = end;
            }
            return result;
        }

    private:
        using Surface = planet_detail::Surface;

        PlanetConfig m_config;

        [[nodiscard]]
        PlanetState flight(const PlanetState& start, double seconds) const {
            return RungeKutta4{}(
                start,
                0,
                seconds,
                planet_detail::FlightEquation{m_config},
                planet_detail::Arithmetic{}
            );
        }

        [[nodiscard]]
        double flight_step(const PlanetState& state, const Surface& surface, double dt) const {
            const double radius = m_config.contact_radius();
            const double distance = std::max(0.15 * radius, 0.5 * (surface.distance - radius));
            const double speed = std::hypot(state.vx, state.vy);
            const double acceleration = m_config.gravity / radius / radius +
                std::hypot(state.wind_x, state.wind_y);
            const double bound = std::max(speed, std::sqrt(acceleration * distance));
            if (bound > 0) {
                dt = std::min(dt, distance / bound);
            }
            if (m_config.drag > 0) {
                dt = std::min(dt, 0.25 / m_config.drag);
            }
            return dt;
        }

        /*
            A short grazing chord can start and end outside the disk. In that case
            first locate the radial minimum, then bisect on the incoming branch.
        */
        [[nodiscard]]
        double impact_time(
            const PlanetState& state,
            const Surface& start,
            const PlanetState& trial,
            double dt) const
        {
            const double radius = m_config.contact_radius();
            double hi = dt;
            const Surface end(trial);
            if (end.distance >= radius && end.radial < -1e-12 &&
                end.distance - radius <= planet_detail::tolerance(m_config)) {
                return dt;
            }
            if (end.distance > radius || end.radial >= 0) {
                if (start.radial >= 0 || end.radial <= 0) {
                    return -1;
                }
                double lo = 0;
                for (int i = 0; i < 40; ++i) {
                    const double mid = std::midpoint(lo, hi);
                    if (Surface(flight(state, mid)).radial < 0) {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                if (Surface(flight(state, hi)).distance >= radius) {
                    return -1;
                }
            }

            double lo = 0;
            for (int i = 0; i < 40; ++i) {
                const double mid = std::midpoint(lo, hi);
                if (Surface(flight(state, mid)).distance > radius) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            return hi;
        }

        void impact(PlanetState& state, const Surface& surface) const {
            const double inward = std::max(0.0, -surface.radial);
            const double rebound = inward < m_config.bounce_threshold
                ? 0.0 : m_config.restitution * inward;
            const double friction_limit = m_config.friction * (inward + rebound);
            const double tangential = surface.tangent -
                std::clamp(surface.tangent, -friction_limit, friction_limit);
            state.x = m_config.contact_radius() * surface.nx;
            state.y = m_config.contact_radius() * surface.ny;
            state.vx = rebound * surface.nx - tangential * surface.ny;
            state.vy = rebound * surface.ny + tangential * surface.nx;
            if (state.impacts == std::numeric_limits<std::uint64_t>::max()) {
                throw std::overflow_error("Planet impact counter overflow");
            }
            ++state.impacts;
            const double reaction = Surface(state).reaction(state, m_config);
            state.contact = rebound == 0 && reaction >= 0;
            state.normal_force = state.contact ? m_config.mass * reaction : 0;
            state.friction_force = 0;
        }

        void slide(PlanetState& state, const Surface& surface, double dt) const {
            const double reaction = surface.reaction(state, m_config);
            const double acceleration = surface.nx * state.wind_y - surface.ny * state.wind_x -
                m_config.drag * surface.tangent;
            const double trial_speed = surface.tangent + acceleration * dt;
            const double limit = m_config.friction * reaction * dt;
            const double correction = std::clamp(trial_speed, -limit, limit);
            const double speed = trial_speed - correction;
            const double radius = m_config.contact_radius();
            const double angle = std::midpoint(surface.tangent, speed) * dt / radius;
            const double nx = surface.nx * std::cos(angle) - surface.ny * std::sin(angle);
            const double ny = surface.nx * std::sin(angle) + surface.ny * std::cos(angle);
            state.x = radius * nx;
            state.y = radius * ny;
            state.vx = -ny * speed;
            state.vy = nx * speed;
            state.contact = true;
            state.normal_force = m_config.mass * reaction;
            state.friction_force = m_config.mass * std::abs(correction) / dt;
            if (Surface(state).reaction(state, m_config) < 0) {
                planet_detail::release(state);
            }
        }

        void advance(PlanetState& state, double remaining) const {
            const double radius = m_config.contact_radius();
            const double tolerance = planet_detail::tolerance(m_config);
            for (int i = 0; remaining > 0; ++i) {
                if (i == 4096) {
                    throw std::runtime_error("Too many planet substeps. Reduce the time step");
                }
                const Surface surface(state);
                const double dt = flight_step(state, surface, remaining);
                if (!(dt > 0) || remaining - dt == remaining) {
                    throw std::overflow_error("Planet substep is below time resolution");
                }
                if (surface.distance <= radius + tolerance) {
                    if (surface.radial < -1e-12) {
                        impact(state, surface);
                        continue;
                    }
                    if (surface.radial <= 1e-12 && surface.reaction(state, m_config) >= 0) {
                        slide(state, surface, dt);
                        remaining -= dt;
                        continue;
                    }
                }

                planet_detail::release(state);
                const PlanetState trial = flight(state, dt);
                const double hit = impact_time(state, surface, trial, dt);
                if (hit < 0) {
                    state = trial;
                    remaining -= dt;
                } else {
                    state = flight(state, hit);
                    impact(state, Surface(state));
                    remaining -= hit;
                }
            }
        }
    };
}
