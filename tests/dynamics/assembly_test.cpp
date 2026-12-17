#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>

#include "autopilot/dynamics/hybrid_dynamical_system.h"
#include "autopilot/dynamics/ode.h"
#include "trajectory_contract_tests.h"

namespace {
    using namespace std::chrono_literals;
    using celeris::simulation::Timestamp;
    using celeris::tests::require_trajectory;

    struct Rate {
        double value;
    };

    // The consumer gets a read-only value at every stage, including temporary stages.
    struct Decay {
        double coefficient;
        double max_state;

        void validate(const double& state) const {
            if (!std::isfinite(state) || state > max_state) {
                throw std::invalid_argument("State outside the model domain");
            }
        }

        Rate operator()(double, const double& state) const {
            validate(state);
            return {-coefficient * state};
        }

        Rate operator()(double, double&&) const = delete;
    };

    struct Arithmetic {
        double advance(const double& state, const Rate& rate, double step) const {
            return state + step * rate.value;
        }

        double advance(const double&, Rate&&, double) const = delete;
    };

    struct Impulse {
        double limit = 10.0;

        void validate(double change) const {
            if (std::abs(change) > limit) {
                throw std::invalid_argument("Impulse too large");
            }
        }

        double operator()(double state, double change) const {
            return state + change;
        }
    };

    // Intentionally supplies an unrelated entry before attachment to its new owner.
    class PreloadedCache : public celeris::MapTrajectoryCache<double> {
    public:
        PreloadedCache() {
            store(Timestamp{}, 900.0, true);
        }
    };

    using Flow = celeris::OdeFlow<Decay, Arithmetic>;
    using System = celeris::HybridDynamicalSystem<double, double, Flow, Impulse, PreloadedCache>;

    struct UncheckedEquation {
        Rate operator()(double, double state) const {
            return {state};
        }
    };

    static_assert(celeris::continuous_flow<Flow, double>);
    using UncheckedFlow = celeris::OdeFlow<UncheckedEquation, Arithmetic>;
    static_assert(!celeris::continuous_flow<UncheckedFlow, double>);
    static_assert(!celeris::continuous_flow<celeris::OdeFlow<Decay, Rate>, double>);

    void check_fork_and_cut() {
        System live({2, Timestamp{}}, Flow({1, 10}, {}), {}, {10ms, 1});
        require_trajectory(live(Timestamp{}) == 2, "Unrelated cache content was reused");
        const auto initial = live.insert_event(Timestamp{30ms}, 1.0);
        const auto end = Timestamp{85ms};
        const auto expected = live(end);
        live.rebase_at(Timestamp{15ms});
        live.clear_cache();
        auto copy = live.fork();
        require_trajectory((*copy)(end) == expected, "Fork changed an off-grid initial state");
        require_trajectory(copy->cache_size() == 8, "Hidden pre-cut grid node was cached");
        copy->erase_event(initial);
        require_trajectory((*copy)(end) < expected, "Branch edit was ignored");
        require_trajectory(live(end) == expected, "Edit escaped the branch");
        require_trajectory(
            std::abs(expected - 2 * std::exp(-0.085) - std::exp(-0.055)) < 1e-9,
            "Hybrid trajectory disagrees with the analytic solution"
        );
    }

    void reject_replacement(System& live, System::Evaluator candidate) {
        const auto end = Timestamp{90ms};
        const auto expected = live(end);
        const auto before = live.statistics();
        try {
            live.replace_evaluator(std::move(candidate));
            throw std::runtime_error("Incompatible evaluator accepted");
        } catch (const std::invalid_argument&) {
        }
        require_trajectory(
            live.statistics().invalidated == before.invalidated,
            "Invalid replacement evicted the cache"
        );
        live.clear_cache();
        require_trajectory(live(end) == expected, "Rejected replacement changed the model");
    }

    void check_replacement() {
        System live({2, Timestamp{}}, Flow({1, 10}, {}), {});
        live.rebase_at(Timestamp{15ms});
        live.insert_event(Timestamp{35ms}, 2.0);
        live.prescribe(Timestamp{70ms}, 5.0);
        reject_replacement(live, {Flow({2, 1}, {}), {}, {}});
        reject_replacement(live, {Flow({2, 3}, {}), {}, {}});
        reject_replacement(live, {Flow({2, 10}, {}), Impulse{1}, {}});

        const auto start = live.initial_state();
        const auto end = Timestamp{90ms};
        const auto old = live(end);
        live.replace_evaluator({Flow({2, 10}, {}), {}, {7ms, 2}});
        require_trajectory(live.cache_size() == 0, "Old model cache survived replacement");
        System reference(start, Flow({2, 10}, {}), {}, {7ms, 2, false});
        reference.insert_event(Timestamp{35ms}, 2.0);
        reference.prescribe(Timestamp{70ms}, 5.0);
        for (auto time : {Timestamp{19ms}, Timestamp{38ms}, end}) {
            require_trajectory(live(time) == reference(time), "Bad model or anchor after change");
        }
        require_trajectory(live(end) != old, "Evaluator never changed");
    }
}

int main() {
    try {
        check_fork_and_cut();
        check_replacement();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
