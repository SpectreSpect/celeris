#include "gazelle_simulation.h"

#include <chrono>
#include <stdexcept>
#include <utility>

#include "../../a_star/nonholonomic_a_star.h"
#include "../vehicle_geometry.h"

namespace celeris::models {
    namespace {
        using namespace std::chrono_literals;
        using simulation::Timestamp;

        StateEstimate<VehicleState> initial_pose() {
            return {VehicleState{.position = {-18.0, -4.0}, .forward_velocity = 4.5}, Timestamp{}};
        }

        std::vector<VehicleState> sample_drive(GazelleSystem::Base& preview) {
            std::vector<VehicleState> path;
            constexpr auto interval = 40ms;
            path.reserve(GazelleSimulation::duration / interval + 1);
            for (auto t = 0ms; t <= GazelleSimulation::duration; t += interval) {
                path.push_back(preview(Timestamp{t}));
            }
            return path;
        }
    }

    GazelleSystem make_gazelle_system(const VehicleGeometry& geometry, bool cache_enabled) {
        const double wheelbase = geometry.front_axle_from_rear - geometry.rear_axle_from_rear;
        const double limit = NonholonomicAStar::NonholonomicAStarParams{}.max_steer;
        return GazelleSystem(
            initial_pose(),
            AckermannFlow(wheelbase, limit),
            VehicleTransition{},
            {.cache_enabled = cache_enabled}
        );
    }

    void schedule_drive(GazelleSystem& system) {
        // Equal opposite steering lobes return the vehicle to its initial heading.
        system.insert_event(Timestamp{1s}, VehicleEvent::control(0, 0.72));
        system.insert_event(Timestamp{1500ms}, VehicleEvent::control(0, 0));
        system.insert_event(Timestamp{2250ms}, VehicleEvent::control(0, -0.72));
        system.insert_event(Timestamp{3250ms}, VehicleEvent::control(0, 0));
        system.insert_event(Timestamp{4s}, VehicleEvent::control(0, 0.72));
        system.insert_event(Timestamp{4500ms}, VehicleEvent::control(0, 0));
    }

    VehicleEvent late_heading_correction(const VehicleState& previous, double angle_radians) {
        return VehicleEvent::correct_heading(previous.heading + angle_radians);
    }

    GazelleSimulation::GazelleSimulation(const VehicleGeometry& geometry)
        :   m_system(make_gazelle_system(geometry, true))
    {
        reset();
    }

    void GazelleSimulation::reset() {
        m_system.reset(initial_pose());
        schedule_drive(m_system);
        m_edits.clear();
        m_comparison.reset();
        m_original.clear();
        m_revised = sample_drive(*m_system.fork());
        seek(Timestamp{delivery});
    }

    void GazelleSimulation::seek(Timestamp time) {
        if (time > Timestamp{duration}) {
            throw std::out_of_range("Time exceeds drive duration");
        }
        m_current = m_system.define_state_at(time);
    }

    void GazelleSimulation::correct_heading(Timestamp measured_at, double delta_radians) {
        if (measured_at > m_current.timestamp) {
            throw std::invalid_argument("Measurement is in the future");
        }
        const auto previous = (*m_system.fork())(measured_at);
        apply(measured_at, late_heading_correction(previous, delta_radians));
    }

    void GazelleSimulation::control(double acceleration, double steering_rate) {
        apply(m_current.timestamp, VehicleEvent::control(acceleration, steering_rate));
    }

    void GazelleSimulation::undo() {
        if (!m_edits.empty()) {
            apply(m_edits.back().timestamp, std::nullopt);
        }
    }

    void GazelleSimulation::apply(Timestamp time, std::optional<VehicleEvent> change) {
        /*
            Even a finite command can overflow during a later step. Check both
            the complete drive and the exact cursor on independent timelines
            before changing the live history or touching its checkpoints.
        */
        auto preview = m_system.fork();
        if (change) {
            preview->insert_event(time, *change);
        } else {
            preview->erase_event(m_edits.back());
        }
        auto revised = sample_drive(*preview);
        auto reference = preview->fork(false);
        const auto full_state = (*reference)(m_current.timestamp);

        const auto before = m_system.statistics();
        if (change) {
            m_edits.reserve(m_edits.size() + 1);
            m_edits.push_back(m_system.insert_event(time, std::move(*change)));
        } else {
            m_system.erase_event(m_edits.back());
            m_edits.pop_back();
        }
        const auto current = m_system.define_state_at(m_current.timestamp);
        const auto after = m_system.statistics();

        m_current = current;
        m_comparison = ReplayComparison{
            .full_steps = reference->statistics().steps,
            .cached_steps = after.steps - before.steps,
            .invalidated = after.invalidated - before.invalidated,
            .identical = current.state == full_state
        };
        m_original = std::move(m_revised);
        m_revised = std::move(revised);
    }
}
