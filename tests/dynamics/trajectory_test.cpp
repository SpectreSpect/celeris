#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <utility>

#include "autopilot/dynamics/hybrid_dynamical_system.h"
#include "planet_model.h"
#include "trajectory_contract_tests.h"

namespace {
    using namespace std::chrono_literals;
    using celeris::HybridDynamicalSystem;
    using celeris::simulation::Duration;
    using celeris::simulation::Timestamp;
    using celeris::tests::check_trajectory_contract;
    using celeris::tests::require_trajectory;

    constexpr Timestamp start{};

    struct State {
        double x = 0.25;
        double memory = 0.5;
        int count = 0;
        bool blocked = false;

        bool operator==(const State&) const = default;
    };

    struct Change {
        double scale;
        double offset;
        bool block_flow = false;
    };

    struct ScalarFlow {
        void validate(const State& state) const {
            if (!std::isfinite(state.x) || !std::isfinite(state.memory)) {
                throw std::invalid_argument("Invalid scalar state");
            }
        }

        [[nodiscard]]
        State operator()(State s, Timestamp from, Timestamp to) const {
            if (s.blocked) {
                throw std::domain_error("Deliberate propagation failure");
            }
            const auto dt = celeris::simulation::elapsed_seconds(from, to);
            s.x += dt * (s.memory - s.x * s.x);
            return s;
        }
    };

    struct Action {
        void validate(const Change& change) const {
            if (!std::isfinite(change.scale) || !std::isfinite(change.offset)) {
                throw std::invalid_argument("Invalid event");
            }
        }

        [[nodiscard]]
        State operator()(State state, const Change& change) const {
            state.x = state.x * change.scale + change.offset;
            state.memory += change.offset;
            ++state.count;
            state.blocked = change.block_flow;
            return state;
        }
    };

    using System = HybridDynamicalSystem<State, Change, ScalarFlow, Action>;

    template<class Y, class Event, class Flow, class Transition>
    struct Factory {
        [[nodiscard]]
        auto operator()(bool cached, std::uint64_t stride) const {
            return HybridDynamicalSystem<Y, Event, Flow, Transition>(
                {Y{}, start},
                Flow{},
                Transition{},
                {10ms, stride, cached}
            );
        }
    };

    using ScalarFactory = Factory<State, Change, ScalarFlow, Action>;

    template<class Error, class Function, class... Args>
    void expect_error(Function operation, Args&&... args) {
        try {
            static_cast<void>(std::invoke(operation, std::forward<Args>(args)...));
        } catch (const Error&) {
            return;
        }
        throw std::runtime_error("Expected trajectory exception was not thrown");
    }

    void check_histories() {
        check_trajectory_contract(
            ScalarFactory{},
            Change{2, 0.5},
            Change{1, 0.25},
            Change{0.5, 0.125}
        );

        using namespace celeris::models;
        check_trajectory_contract(
            Factory<PlanetState, PlanetEvent, PlanetFlow, PlanetTransition>{},
            PlanetEvent::wind(0.5, 1),
            PlanetEvent::launch(0, 10.6, 1, -3),
            PlanetEvent::jump(4)
        );
    }

    void check_same_timestamp() {
        auto system = ScalarFactory{}(true, 1);
        const auto first = system.insert_event(start, {2, 1});
        system.insert_event(start, {3, 2});
        const auto prescribed = system.prescribe(start, {0.5, 0, 5}, -1);
        const auto before = system(start);
        require_trajectory(before == State{8, 3, 7}, "Priority or insertion order changed");
        require_trajectory(system.statistics().event_applications == 3, "Wrong bucket size");

        system.replace_event(first, {4, 1});
        require_trajectory(system(start) == State{11, 3, 7}, "Replacement reordered the bucket");
        system.erase_event(prescribed);
        require_trajectory(system(start) == State{8, 3.5, 2}, "Full prescription was not erased");
        require_trajectory(before == State{8, 3, 7}, "A returned snapshot changed after an edit");
        expect_error<std::out_of_range>(&System::erase_event, system, prescribed);
        expect_error<std::out_of_range>(&System::replace_event, system, prescribed, Change{1, 0});

        system.reset({{}, start});
        system.insert_event(start, {2, 3});
        expect_error<std::out_of_range>(&System::erase_event, system, first);
        require_trajectory(system(start) == State{3.5, 3.5, 1}, "Reset retained an old event");
    }

    void check_invalidation() {
        auto cached = ScalarFactory{}(true, 1);
        auto full = ScalarFactory{}(false, 1);
        const auto prefix = cached(start + 9ms);
        static_cast<void>(cached(start + 12ms));
        static_cast<void>(cached(start + 25ms));
        const auto stats = cached.statistics();
        cached.insert_event(start + 12ms, {2, 1});
        full.insert_event(start + 12ms, {2, 1});
        require_trajectory(cached.statistics().invalidated > stats.invalidated, "Stale suffix");
        require_trajectory(cached(start + 9ms) == prefix, "Late event changed history");
        require_trajectory(cached.statistics().hits == stats.hits + 1, "Prefix cache was lost");
        for (const auto time : {12ms, 20ms, 25ms}) {
            require_trajectory(cached(start + time) == full(start + time), "Stale cache entry");
        }
        require_trajectory(full.cache_size() == 0, "Full replay retained samples");
        const auto before = cached(start + 37ms);
        cached.clear_cache();
        require_trajectory(cached.cache_size() == 0, "Cache eviction was incomplete");
        require_trajectory(cached(start + 37ms) == before, "Eviction changed the trajectory");
    }

    void check_failed_operations() {
        constexpr double nan = std::numeric_limits<double>::quiet_NaN();
        auto system = ScalarFactory{}(true, 1);
        const auto id = system.insert_event(start + 15ms, {2, 1});
        const auto expected = system(start + 50ms);
        const auto before = system.cache_size();
        expect_error<std::invalid_argument>(&System::replace_event, system, id, Change{nan, 1});
        expect_error<std::invalid_argument>(
            &System::insert_event,
            system,
            start,
            Change{1, nan},
            0
        );
        expect_error<std::invalid_argument>(&System::prescribe, system, start, State{nan}, 0);
        expect_error<std::invalid_argument>(&System::reset, system, System::Estimate{{nan}, start});
        require_trajectory(system.cache_size() == before, "Rejected edit evicted answers");
        require_trajectory(system(start + 50ms) == expected, "Rejected edit changed history");

        const auto failure = system.insert_event(start + 22ms, {1, 0, true});
        expect_error<std::domain_error>(&System::define_state_at, system, start + 50ms);
        expect_error<std::domain_error>(&System::rebase_at, system, start + 45ms);
        require_trajectory(system(start) == State{}, "Failed rebase moved the initial time");
        system.erase_event(failure);
        require_trajectory(system(start + 50ms) == expected, "Failed evaluation poisoned replay");

        system.rebase_at(start + 15ms);
        expect_error<std::out_of_range>(&System::erase_event, system, id);
        expect_error<std::out_of_range>(&System::define_state_at, system, start);
        expect_error<std::out_of_range>(&System::rebase_at, system, start);
        expect_error<std::out_of_range>(&System::branch_at, system, start);
        expect_error<std::out_of_range>(&System::insert_event, system, start, Change{1, 0}, 0);
        expect_error<std::out_of_range>(&System::prescribe, system, start, State{}, 0);
        require_trajectory(system(start + 50ms) == expected, "Past edit affected retained values");
    }

    struct TickFlow {
        void validate(std::uint64_t) const {}

        [[nodiscard]]
        std::uint64_t operator()(std::uint64_t ticks, Timestamp from, Timestamp to) const {
            require_trajectory(to > from, "Clock did not advance");
            return ticks + static_cast<std::uint64_t>((to - from).count());
        }
    };

    struct ResetTicks {
        void validate(std::uint64_t) const {}

        [[nodiscard]]
        std::uint64_t operator()(std::uint64_t, std::uint64_t value) const {
            return value;
        }
    };

    using TickSystem = HybridDynamicalSystem<std::uint64_t, std::uint64_t, TickFlow, ResetTicks>;

    void check_time_boundaries() {
        constexpr auto first = Timestamp::min();
        constexpr auto last = Timestamp::max();
        constexpr auto max_ticks = std::numeric_limits<std::uint64_t>::max();
        TickSystem system({0, first}, {}, {}, {Duration::max(), max_ticks, true});
        require_trajectory(system(last) == max_ticks, "Signed clock span overflowed");
        require_trajectory(system.statistics().steps == 3, "Wrong full-span subdivision");
        system.rebase_at(last - 2ns);
        system.clear_cache();
        require_trajectory(system(last) == max_ticks, "Rebase adjacent to clock limit failed");
        system.insert_event(last, 24, std::numeric_limits<int>::max());
        system.insert_event(last, 17, std::numeric_limits<int>::min());
        system.branch_at(last);
        require_trajectory(system(last) == 24, "Event bucket at final tick was truncated");

        TickSystem many({0, start}, {}, {}, {1ns, 100000, true});
        require_trajectory(many(start + 1ms) == 1000000, "Long iterative replay failed");
        require_trajectory(many.statistics().steps == 1000000, "Skipped canonical grid point");
        require_trajectory(many.cache_size() <= 11, "Sparse checkpoints were ignored");
    }

    void check_invalid_settings(celeris::TrajectorySettings settings) {
        try {
            const TickSystem invalid({0, start}, {}, {}, settings);
        } catch (const std::invalid_argument&) {
            return;
        }
        throw std::runtime_error("Invalid grid accepted");
    }
}

int main() {
    try {
        check_histories();
        check_same_timestamp();
        check_invalidation();
        check_failed_operations();
        check_time_boundaries();
        check_invalid_settings({0ns, 1});
        check_invalid_settings({-1ns, 1});
        check_invalid_settings({10ms, 0});
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
