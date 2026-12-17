#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>

#include "autopilot/dynamics/gazelle_simulation.h"
#include "autopilot/dynamics/ode.h"
#include "autopilot/vehicle_geometry.h"

namespace {
    using namespace std::chrono_literals;
    using celeris::Euler;
    using celeris::OdeFlow;
    using celeris::RungeKutta4;
    using celeris::numerical_integration_method;
    using celeris::models::GazelleSimulation;
    using celeris::models::VehicleEvent;
    using celeris::models::make_gazelle_system;
    using celeris::models::schedule_drive;
    using celeris::simulation::Timestamp;

    constexpr Timestamp measured{1500ms};
    constexpr Timestamp delivered{2700ms};
    constexpr Timestamp finish{GazelleSimulation::duration};
    constexpr double correction = std::numbers::pi / 12;

    void require(bool condition, const char* message) {
        if (!condition) {
            throw std::runtime_error(message);
        }
    }

    struct Rate {
        double value;
    };

    struct Arithmetic {
        [[nodiscard]]
        double advance(double y, Rate rate, double h) const {
            return y + rate.value * h;
        }
    };

    struct CubicInTime {
        [[nodiscard]]
        Rate operator()(double t, double) const {
            return {t * t * t};
        }
    };

    struct Exponential {
        [[nodiscard]]
        Rate operator()(double, double y) const {
            return {y};
        }
    };

    struct WrongDerivative {
        [[nodiscard]]
        double advance(double y, double rate, double h) const {
            return y + rate * h;
        }
    };

    static_assert(numerical_integration_method<Euler, double, CubicInTime, Arithmetic>);
    static_assert(numerical_integration_method<RungeKutta4, double, Exponential, Arithmetic>);
    static_assert(!numerical_integration_method<Euler, double, Exponential, WrongDerivative>);
    static_assert(!numerical_integration_method<RungeKutta4, double, int, Arithmetic>);

    void check_ode_methods() {
        const OdeFlow euler(CubicInTime{}, Arithmetic{}, Euler{});
        const OdeFlow rk4(CubicInTime{}, Arithmetic{});
        const auto initial = Timestamp{2s};
        const auto end = initial + 250ms;
        require(euler(1.0, initial, end) == 3, "Euler ignored the initial time or duration");
        const auto exact = 1 + (std::pow(2.25, 4) - 16) / 4;
        require(std::abs(rk4(1.0, initial, end) - exact) < 1e-13, "Wrong RK4 stage times");

        const OdeFlow growth(Exponential{}, Arithmetic{});
        const auto step = growth(1.0, Timestamp{}, Timestamp{1s});
        require(std::abs(step - 65.0 / 24) < 1e-13, "Wrong RK4 stage states");
        const auto last = Timestamp::max();
        const auto tiny = growth(1.0, last - 1ns, last);
        require(std::abs(tiny - 1.000000001) < 1e-15, "Lost a nanosecond near clock maximum");

        try {
            static_cast<void>(rk4(1.0, end, initial));
        } catch (const std::invalid_argument&) {
            return;
        }
        throw std::runtime_error("ODE adapter accepted a negative interval");
    }

    void check_late_measurement(const VehicleGeometry& geometry) {
        GazelleSimulation demo(geometry);
        const auto baseline = demo.revised();
        const auto uncorrected = demo.current();
        require(uncorrected.timestamp == delivered, "Demo did not start at delivery time");
        require(!baseline.empty() && demo.original().empty(), "Bad preview after reset");
        require(!demo.can_undo() && !demo.comparison(), "Fresh demo retained an edit");

        auto full = make_gazelle_system(geometry, false);
        schedule_drive(full);
        const auto previous = full(measured);
        const auto observation = VehicleEvent::correct_heading(previous.heading + correction);
        full.insert_event(measured, observation);
        demo.correct_heading(measured, correction);
        require(demo.can_undo() && demo.comparison(), "Missing comparison for late sample");
        const auto result = *demo.comparison();
        require(result.identical, "Independent replay disagreed with the measured query");
        require(result.full_steps == 270, "Full replay missed the 10 ms grid");
        require(result.cached_steps == 130, "Expected restart at the 1.4 s checkpoint");
        require(result.invalidated > 0, "Correction did not invalidate the affected suffix");
        require(demo.original() == baseline, "Original curve changed during correction");
        require(demo.revised() != baseline, "Preview ignored the correction");
        require(demo.current().state != uncorrected.state, "Current state ignored correction");

        for (auto t : {delivered, measured - 1ns, measured, finish, measured + 1ns, delivered}) {
            demo.seek(t);
            require(demo.current().timestamp == t, "Seek returned the wrong instant");
            require(demo.current().state == full(t), "Full and cached histories diverged");
        }
        const auto revised = demo.revised();
        demo.undo();
        require(demo.current().state == uncorrected.state, "Undo did not restore the drive");
        require(demo.original() == revised && demo.revised() == baseline, "Undo lost a preview");
        require(!demo.can_undo(), "Unexpected edit after undo");
        demo.undo();
        require(demo.revised() == baseline, "Empty undo changed history");
    }

    void check_out_of_order_headings(const VehicleGeometry& geometry) {
        constexpr Timestamp later{2s};
        GazelleSimulation demo(geometry);
        demo.seek(later);
        const auto before = demo.current().state;
        demo.seek(delivered);
        demo.correct_heading(later, correction);
        demo.correct_heading(measured, -correction);
        demo.seek(later);

        GazelleSimulation earlier_only(geometry);
        earlier_only.correct_heading(measured, -correction);
        earlier_only.seek(later);
        auto expected = earlier_only.current().state;
        require(expected.position != before.position, "First correction did not move the car");
        expected.heading = before.heading + correction;
        require(demo.current().state == expected, "Heading restored a stale position on replay");
        require(
            demo.comparison() && demo.comparison()->identical,
            "Out-of-order replay disagreed with full solve"
        );
    }

    void check_controls_and_restart(const VehicleGeometry& geometry) {
        GazelleSimulation demo(geometry);
        const auto baseline = demo.revised();
        const auto initial = demo.current();
        demo.correct_heading(measured, correction);
        const auto corrected = demo.current();
        demo.control(-1.25, -0.3);
        auto expected = corrected.state;
        expected.forward_acceleration = -1.25;
        expected.steering_rate = -0.3;
        require(demo.current().state == expected, "Control changed unrelated state fields");
        demo.seek(delivered + 100ms);
        require(
            std::abs(demo.current().state.forward_velocity - (expected.forward_velocity - 0.125)) <
                1e-12,
            "Control was not integrated"
        );

        demo.seek(measured);
        demo.undo();
        require(demo.current().timestamp == measured, "Undo moved the cursor");
        demo.seek(delivered);
        require(demo.current().state == corrected.state, "Undo also erased the previous edit");
        demo.reset();
        require(demo.current().timestamp == initial.timestamp, "Reset did not rewind");
        require(demo.current().state == initial.state, "Reset retained a correction");
        require(demo.original().empty() && demo.revised() == baseline, "Reset lost the drive");
        require(!demo.can_undo() && !demo.comparison(), "Reset retained edit metadata");
    }

    void check_rejected_edits(const VehicleGeometry& geometry) {
        GazelleSimulation demo(geometry);
        const auto before = demo.current();
        const auto preview = demo.revised();
        for (const auto time : {Timestamp{-1ns}, finish + 1ns}) {
            try {
                demo.seek(time);
                throw std::runtime_error("Out-of-range seek accepted");
            } catch (const std::out_of_range&) {
            }
        }
        try {
            demo.correct_heading(delivered + 1ns, correction);
            throw std::runtime_error("Future observation accepted");
        } catch (const std::invalid_argument&) {
        }
        try {
            demo.control(std::numeric_limits<double>::quiet_NaN(), 0);
            throw std::runtime_error("Non-finite command accepted");
        } catch (const std::invalid_argument&) {
        }
        try {
            demo.correct_heading(measured, std::numeric_limits<double>::infinity());
            throw std::runtime_error("Non-finite heading accepted");
        } catch (const std::invalid_argument&) {
        }
        require(demo.current().timestamp == before.timestamp, "Rejected command moved the cursor");
        require(demo.current().state == before.state, "Rejected command changed the vehicle");
        require(demo.revised() == preview && !demo.can_undo(), "Rejected command edited history");
    }

    void check_forecast_failure(const VehicleGeometry& geometry) {
        GazelleSimulation demo(geometry);
        const auto baseline = demo.revised();
        demo.correct_heading(measured, correction);
        demo.seek(Timestamp{5s});
        const auto before = demo.current();
        const auto revised = demo.revised();
        const auto comparison = demo.comparison();

        try {
            demo.control(1e308, 0);
            throw std::runtime_error("Command with a non-finite forecast accepted");
        } catch (const std::invalid_argument&) {
        }
        require(demo.current().timestamp == before.timestamp, "Forecast failure moved the cursor");
        require(demo.current().state == before.state, "Forecast failure changed the vehicle");
        require(demo.original() == baseline, "Forecast failure replaced the original curve");
        require(demo.revised() == revised, "Forecast failure replaced the revised curve");
        require(demo.comparison() == comparison, "Forecast failure published new statistics");
        require(demo.can_undo(), "Forecast failure deleted the previous edit");

        demo.seek(finish);
        require(demo.current().state == revised.back(), "Rejected command remained in history");
        demo.undo();
        require(!demo.can_undo() && demo.revised() == baseline, "Forecast failure broke undo");
        require(demo.current().state == baseline.back(), "Undo restored the wrong final state");
    }
}

int main() {
    try {
        check_ode_methods();
        const auto config = std::filesystem::path(CELERIS_SOURCE_DIR) /
            "configs/vehicles/gazelle_next_sim.yaml";
        const auto geometry = load_vehicle_geometry(config);
        check_late_measurement(geometry);
        check_out_of_order_headings(geometry);
        check_controls_and_restart(geometry);
        check_rejected_edits(geometry);
        check_forecast_failure(geometry);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
