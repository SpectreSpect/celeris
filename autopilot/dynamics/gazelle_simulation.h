#pragma once

#include <optional>
#include <vector>

#include "hybrid_dynamical_system.h"
#include "models/ackermann.h"

struct VehicleGeometry;

namespace celeris::models {
    using GazelleSystem = HybridDynamicalSystem<
        VehicleState,
        VehicleEvent,
        AckermannFlow,
        VehicleTransition>;

    [[nodiscard]]
    GazelleSystem make_gazelle_system(const VehicleGeometry& geometry, bool cache_enabled);

    void schedule_drive(GazelleSystem& system);

    // Record an absolute heading only. Earlier edits can still move the axle.
    [[nodiscard]]
    VehicleEvent late_heading_correction(const VehicleState& previous, double angle_radians);

    struct ReplayComparison {
        std::uint64_t full_steps;
        std::uint64_t cached_steps;
        std::uint64_t invalidated;
        bool identical;

        bool operator==(const ReplayComparison&) const = default;
    };

    /*
        The animation reads a single live timeline. A proposed edit or undo
        must admit the whole preview and a full replay to the current cursor.
        Model errors in these checks leave the live timeline, plots and undo
        history unchanged. Neither check contributes to the measured query.
    */
    class GazelleSimulation {
    public:
        using Timestamp = simulation::Timestamp;
        static constexpr auto duration = std::chrono::seconds{8};
        static constexpr auto delivery = std::chrono::milliseconds{2700};

        explicit GazelleSimulation(const VehicleGeometry& geometry);

        void reset();

        void seek(Timestamp time);

        void correct_heading(Timestamp measured_at, double delta_radians);

        void control(double acceleration, double steering_rate);

        void undo();

        [[nodiscard]]
        bool can_undo() const {
            return !m_edits.empty();
        }

        [[nodiscard]]
        const StateEstimate<VehicleState>& current() const {
            return m_current;
        }

        [[nodiscard]]
        const std::optional<ReplayComparison>& comparison() const {
            return m_comparison;
        }

        [[nodiscard]]
        const std::vector<VehicleState>& original() const {
            return m_original;
        }

        [[nodiscard]]
        const std::vector<VehicleState>& revised() const {
            return m_revised;
        }

    private:
        // An empty change undoes the last user edit.
        void apply(Timestamp time, std::optional<VehicleEvent> change);

        GazelleSystem m_system;
        StateEstimate<VehicleState> m_current{};
        std::vector<EventId> m_edits;
        std::vector<VehicleState> m_original;
        std::vector<VehicleState> m_revised;
        std::optional<ReplayComparison> m_comparison;
    };
}
