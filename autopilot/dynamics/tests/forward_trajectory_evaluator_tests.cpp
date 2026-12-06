#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

#include "../forward_trajectory_evaluator.h"
#include "../map_prescribed_values_source.h"
#include "../map_trajectory_cache.h"
#include "../trajectory_adapter.h"
#include "component_contract_test_support.h"
#include "component_test_models.h"
#include "trajectory_anchor_rule_contract_tests.h"
#include "trajectory_evaluator_contract_tests.h"

namespace {
    using namespace celeris;
    using namespace celeris::tests;
    using namespace std::chrono_literals;
    using Timestamp = simulation::Timestamp;
    using Source = MapPrescribedValuesSource<int>;
    using Cache = MapTrajectoryCache<int>;

    class InjectedFailure : public std::runtime_error {
    public:
        InjectedFailure() : std::runtime_error("Injected forward evaluator failure") {}
    };

    struct AcceptEverySource {
        template<class Y>
        bool operator()(const PrescribedValuesViewInterface<Y>&) const {
            return true;
        }
    };

    // Не более двух переходов: t<=0 — база, 0<t<=1s — опора 0, t>1s — опора 1s.
    class SteppedAnchor {
    public:
        SteppedAnchor() = default;
        SteppedAnchor(const SteppedAnchor&) = delete;
        SteppedAnchor& operator=(const SteppedAnchor&) = delete;

        template<class Y>
        TrajectoryAnchorPlan operator()(
            Timestamp& time,
            const PrescribedValuesViewInterface<Y>&)
        {
            if (time <= Timestamp{}) {
                return std::nullopt;
            }

            return std::vector{time <= Timestamp{1s} ? Timestamp{} : Timestamp{1s}};
        }
    };

    class CausalPastAnchor {
    public:
        static constexpr bool is_causal = true;

        template<class Y>
        TrajectoryAnchorPlan operator()(
            Timestamp& time,
            const PrescribedValuesViewInterface<Y>& values)
        {
            if (time > Timestamp{}) {
                if (auto previous = values.at_or_before(time)) {
                    return std::vector{previous->first};
                }
            }

            return m_fallback(time, values);
        }

    private:
        SteppedAnchor m_fallback;
    };

    struct UnclaimedCausality : CausalPastAnchor {
        static constexpr bool is_causal = false;
    };

    struct WrongCausalityFlag : SteppedAnchor {
        static constexpr int is_causal = 1;
    };

    static_assert(causal_trajectory_anchor_rule<CausalPastAnchor, int>);
    static_assert(!causal_trajectory_anchor_rule<SteppedAnchor, int>);
    static_assert(!causal_trajectory_anchor_rule<UnclaimedCausality, int>);
    static_assert(!causal_trajectory_anchor_rule<WrongCausalityFlag, int>);

    int increment(int state, int offset) {
        return static_cast<int>(
            std::clamp(
                static_cast<std::int64_t>(state) + offset,
                static_cast<std::int64_t>(std::numeric_limits<int>::min()),
                static_cast<std::int64_t>(std::numeric_limits<int>::max())
            )
        );
    }

    // Тестовый перенос определён для всех int и s<t, без вычитания времён.
    class IncrementPropagator {
    public:
        explicit IncrementPropagator(int offset = 2) : m_offset(offset) {}

        IncrementPropagator(const IncrementPropagator&) = delete;
        IncrementPropagator& operator=(const IncrementPropagator&) = delete;

        int operator()(std::span<TrajectoryAnchor<int>> anchors, Timestamp& to) {
            require(anchors.size() == 1, "Increment needs one anchor");
            require(anchors.front().timestamp < to, "Propagator received a non-forward interval");
            return increment(anchors.front().state, m_offset);
        }

    private:
        int m_offset;
    };

    using Evaluator = ForwardTrajectoryEvaluator<
        int,
        SteppedAnchor,
        IncrementPropagator,
        AcceptEverySource>;

    using CausalEvaluator = ForwardTrajectoryEvaluator<
        int,
        CausalPastAnchor,
        IncrementPropagator,
        AcceptEverySource>;

    static_assert(!std::move_constructible<SteppedAnchor>);
    static_assert(!std::move_constructible<IncrementPropagator>);
    static_assert(std::derived_from<Evaluator, TrajectoryEvaluatorInterface<int>>);

    std::unique_ptr<Evaluator> make_evaluator(int offset = 2) {
        return std::make_unique<Evaluator>(
            std::make_unique<SteppedAnchor>(),
            std::make_unique<IncrementPropagator>(offset),
            10,
            AcceptEverySource{}
        );
    }

    std::unique_ptr<CausalEvaluator> make_causal_evaluator() {
        return std::make_unique<CausalEvaluator>(
            std::make_unique<CausalPastAnchor>(),
            std::make_unique<IncrementPropagator>(),
            10,
            AcceptEverySource{}
        );
    }

    auto make_fixture(bool seed = false, int offset = 2) {
        auto source = std::make_unique<Source>();

        if (seed) {
            source->set(Timestamp{}, 30);
            source->set(Timestamp{3s}, 55);
        }

        return std::make_unique<EvaluatorContractFixture<int, Source>>(
            std::move(source),
            make_evaluator(offset)
        );
    }

    const std::array sample_times{
        Timestamp{2s},
        Timestamp{-1ns},
        Timestamp{},
        Timestamp{1ns},
        Timestamp{1s},
        Timestamp{3s},
        Timestamp::min(),
        Timestamp::max()
    };
    const std::array<PrescribedValuesChange<int>, 8> source_changes{{
        SetPrescribedValue<int>{Timestamp{}, 20},
        ErasePrescribedValue{Timestamp{}},
        SetPrescribedValue<int>{Timestamp{1s}, 40},
        ErasePrescribedValue{Timestamp{1s}},
        SetPrescribedValue<int>{Timestamp{3s}, 70},
        ErasePrescribedValue{Timestamp{3s}},
        SetPrescribedValue<int>{Timestamp::max(), 90},
        ErasePrescribedValue{Timestamp::max()}
    }};

    void check_evaluator_contract() {
        for (bool seed : {false, true}) {
            test_trajectory_evaluator_contract<int>(
                [seed] { return make_fixture(seed); },
                sample_times,
                source_changes
            );
        }
    }

    void check_causal_rule_contract() {
        Source before;
        Source after;

        for (auto* source : {&before, &after}) {
            source->set(Timestamp{}, 10);
            source->set(Timestamp{1s}, 20);
        }

        const PrescribedValuesView<int, Source> before_view(before);
        const PrescribedValuesView<int, Source> after_view(after);
        const std::array times{
            Timestamp::min(),
            Timestamp{},
            Timestamp{1ns},
            Timestamp{1s},
            Timestamp{2s}
        };
        auto make_rule = [] { return CausalPastAnchor{}; };

        after.set(Timestamp{3s}, 40);
        test_causal_trajectory_anchor_rule_contract<int>(
            make_rule,
            before_view,
            after_view,
            times
        );

        before.set(Timestamp{3s}, 40);
        after.set(Timestamp{3s}, 70);
        test_causal_trajectory_anchor_rule_contract<int>(
            make_rule,
            before_view,
            after_view,
            times
        );

        after.erase(Timestamp{3s});
        test_causal_trajectory_anchor_rule_contract<int>(
            make_rule,
            before_view,
            after_view,
            times
        );
    }

    void check_causal_evaluator_contract() {
        for (bool seed : {false, true}) {
            test_trajectory_evaluator_contract<int>(
                [seed] {
                    auto source = std::make_unique<Source>();

                    if (seed) {
                        source->set(Timestamp{}, 30);
                        source->set(Timestamp{3s}, 55);
                    }

                    return std::make_unique<EvaluatorContractFixture<int, Source>>(
                        std::move(source),
                        make_causal_evaluator()
                    );
                },
                sample_times,
                source_changes
            );
        }
    }

    void check_causal_cache_preservation() {
        auto cache = std::make_unique<Cache>();
        const auto* stored = cache.get();
        auto evaluator = make_causal_evaluator();
        const auto* observed = evaluator.get();
        TrajectoryAdapter<int, Cache, Source> trajectory(
            std::move(cache),
            std::make_unique<Source>(),
            std::move(evaluator)
        );
        const Timestamp changed_time{1s};
        const std::array<PrescribedValuesChange<int>, 3> edits{{
            SetPrescribedValue<int>{changed_time, 40},
            SetPrescribedValue<int>{changed_time, 50},
            ErasePrescribedValue{changed_time}
        }};
        const std::array expected{42, 52, 14};

        for (std::size_t index = 0; index < edits.size(); ++index) {
            std::array<std::optional<int>, sample_times.size()> previous;

            for (std::size_t i = 0; i < sample_times.size(); ++i) {
                (void)trajectory(sample_times[i]);
                previous[i] = stored->find(sample_times[i]);
            }

            const auto region = observed->invalidation_region(
                trajectory.source_view(),
                edits[index]
            );
            const auto intervals = invalidation_intervals(*region);
            require(
                intervals && intervals->size() == 1 &&
                    intervals->front().lower == changed_time && !intervals->front().upper,
                "Causal invalidation lost its half-line interval description"
            );

            for (auto time : sample_times) {
                require(
                    (*region)(time) == (time >= changed_time),
                    "Causal invalidation has an incorrect boundary"
                );
            }

            trajectory.change(edits[index]);

            for (std::size_t i = 0; i < sample_times.size(); ++i) {
                if (sample_times[i] < changed_time) {
                    require(
                        previous[i] && stored->find(sample_times[i]) == previous[i],
                        "Causal invalidation discarded an earlier cached value"
                    );
                } else {
                    require(
                        !stored->find(sample_times[i]),
                        "Causal invalidation retained a value at or after the change"
                    );
                }
            }

            require(
                trajectory(Timestamp{2s}) == expected[index],
                "Causal source update returned a stale dependent value"
            );
        }
    }

    void check_causal_invalidation_extremes() {
        for (auto changed_time : {Timestamp::min(), Timestamp::max()}) {
            auto cache = std::make_unique<Cache>();
            const auto* stored = cache.get();
            TrajectoryAdapter<int, Cache, Source> trajectory(
                std::move(cache),
                std::make_unique<Source>(),
                make_causal_evaluator()
            );
            const std::array<PrescribedValuesChange<int>, 2> edits{{
                SetPrescribedValue<int>{changed_time, 90},
                ErasePrescribedValue{changed_time}
            }};

            for (const auto& edit : edits) {
                for (auto time : sample_times) {
                    (void)trajectory(time);
                }

                trajectory.change(edit);

                for (auto time : sample_times) {
                    require(
                        stored->find(time).has_value() == (time < changed_time),
                        "Causal invalidation mishandled an extreme timestamp"
                    );
                }
            }

            const int expected = changed_time == Timestamp::min() ? 10 : 14;
            require(trajectory(changed_time) == expected, "Erased extreme value remained stale");
        }
    }

    void check_unclaimed_causality() {
        ForwardTrajectoryEvaluator evaluator(
            std::make_unique<UnclaimedCausality>(),
            std::make_unique<IncrementPropagator>(),
            10,
            AcceptEverySource{}
        );
        const Source source;
        const PrescribedValuesView<int, Source> values(source);
        const auto region = evaluator.invalidation_region(
            values,
            SetPrescribedValue<int>{Timestamp{1s}, 40}
        );

        for (auto time : sample_times) {
            require((*region)(time), "A false causality flag enabled selective invalidation");
        }
    }

    void check_values_and_prescribed_anchors() {
        auto trajectory = make_fixture();
        require((*trajectory)(Timestamp::min()) == 10, "Wrong base at the earliest time");
        require((*trajectory)(Timestamp{}) == 10, "Wrong base at the origin");
        require((*trajectory)(Timestamp{1ns}) == 12, "Wrong first propagation");
        require((*trajectory)(Timestamp{2s}) == 14, "Wrong nested propagation");
        require((*trajectory)(Timestamp::max()) == 14, "Wrong value at the latest time");

        trajectory->change(SetPrescribedValue<int>{Timestamp{1s}, 40});
        require((*trajectory)(Timestamp{1s}) == 40, "Prescribed anchor lost priority");
        require((*trajectory)(Timestamp{2s}) == 42, "Propagation ignored the prescribed anchor");

        trajectory->change(ErasePrescribedValue{Timestamp{1s}});
        require((*trajectory)(Timestamp{2s}) == 14, "Erased anchor did not restore the base chain");
    }

    struct HalfStepAnchor {
        TrajectoryAnchorPlan operator()(
            Timestamp time,
            const PrescribedValuesViewInterface<double>&)
        {
            if (time <= Timestamp{}) {
                return std::nullopt;
            }

            return std::vector{time <= Timestamp{500ms} ? Timestamp{} : Timestamp{500ms}};
        }
    };

    struct EulerPropagator {
        double operator()(std::span<TrajectoryAnchor<double>> anchors, Timestamp to) {
            require(anchors.size() == 1, "Euler needs one anchor");
            const auto& [from, state] = anchors.front();
            return state + simulation::to_seconds(to - from) * state;
        }
    };

    /*
        Цепочки используют только 0 и 500ms. При ограниченных заданных состояниях
        разности времён представимы, а результаты Эйлера конечны на всём Timestamp.
    */
    struct BoundedEulerSource {
        bool operator()(const PrescribedValuesViewInterface<double>& values) const {
            auto entry = values.lower_bound(Timestamp::min());

            while (entry) {
                if (!std::isfinite(entry->second) || std::abs(entry->second) > 100.0) {
                    return false;
                }

                entry = values.upper_bound(entry->first);
            }

            return true;
        }
    };

    template<template<class> class Storage>
    auto make_euler_trajectory() {
        using DoubleSource = MapPrescribedValuesSource<double>;
        using EulerEvaluator = ForwardTrajectoryEvaluator<
            double,
            HalfStepAnchor,
            EulerPropagator,
            BoundedEulerSource>;

        return std::make_unique<TrajectoryAdapter<double, Storage<double>, DoubleSource>>(
            std::make_unique<Storage<double>>(),
            std::make_unique<DoubleSource>(),
            std::make_unique<EulerEvaluator>(
                std::make_unique<HalfStepAnchor>(),
                std::make_unique<EulerPropagator>(),
                1.0,
                BoundedEulerSource{}
            )
        );
    }

    void check_canonical_numerical_chain() {
        const std::array times{
            Timestamp{1s},
            Timestamp{250ms},
            Timestamp{500ms},
            Timestamp{750ms},
            Timestamp{},
            Timestamp::min(),
            Timestamp::max()
        };
        test_trajectory_contract<double>(
            [] { return make_euler_trajectory<MapTrajectoryCache>(); },
            times
        );
        test_trajectory_contract<double>(
            [] { return make_euler_trajectory<models::NoCache>(); },
            times
        );

        auto trajectory = make_euler_trajectory<MapTrajectoryCache>();
        require((*trajectory)(Timestamp{250ms}) == 1.25, "Wrong quarter-time value");
        require((*trajectory)(Timestamp{500ms}) == 1.5, "Wrong canonical anchor value");
        require((*trajectory)(Timestamp{750ms}) == 1.875, "Wrong intermediate propagation");
        require((*trajectory)(Timestamp{1s}) == 2.25, "Propagation used a noncanonical anchor");
    }

    struct NonlocalAnchor {
        TrajectoryAnchorPlan operator()(
            Timestamp time,
            const PrescribedValuesViewInterface<int>& values)
        {
            if (time <= Timestamp{}) {
                return std::nullopt;
            }

            if (values.find(Timestamp::max())) {
                return std::vector{Timestamp{}};
            }

            return std::vector{time <= Timestamp{1s} ? Timestamp{} : Timestamp{1s}};
        }
    };

    struct DishonestCausalAnchor : NonlocalAnchor {
        static constexpr bool is_causal = true;
    };

    void reject_false_causality_claim() {
        Source before;
        Source after;
        before.set(Timestamp{}, 10);
        after.set(Timestamp{}, 10);
        after.set(Timestamp::max(), 90);
        const PrescribedValuesView<int, Source> before_view(before);
        const PrescribedValuesView<int, Source> after_view(after);
        const std::array times{Timestamp{1s}, Timestamp{2s}};

        expect_exception<ContractViolation>(
            [&] {
                test_causal_trajectory_anchor_rule_contract<int>(
                    [] { return DishonestCausalAnchor{}; },
                    before_view,
                    after_view,
                    times
                );
            },
            "Causality suite accepted a rule that depends on future data"
        );
    }

    void check_nonlocal_invalidation() {
        using NonlocalEvaluator = ForwardTrajectoryEvaluator<
            int,
            NonlocalAnchor,
            IncrementPropagator,
            AcceptEverySource>;

        auto evaluator = std::make_unique<NonlocalEvaluator>(
            std::make_unique<NonlocalAnchor>(),
            std::make_unique<IncrementPropagator>(),
            10,
            AcceptEverySource{}
        );
        const auto* observed = evaluator.get();
        auto cache = std::make_unique<Cache>();
        const auto* stored = cache.get();
        TrajectoryAdapter<int, Cache, Source> trajectory(
            std::move(cache),
            std::make_unique<Source>(),
            std::move(evaluator)
        );

        for (auto time : sample_times) {
            (void)trajectory(time);
        }

        const PrescribedValuesChange<int> change =
            SetPrescribedValue<int>{Timestamp::max(), 90};
        const auto region = observed->invalidation_region(trajectory.source_view(), change);

        for (auto time : sample_times) {
            require((*region)(time), "Full invalidation omitted a timestamp");
        }

        const auto intervals = invalidation_intervals(*region);
        require(
            intervals && intervals->size() == 1 &&
                !intervals->front().lower && !intervals->front().upper,
            "Full invalidation lost its unbounded interval description"
        );
        require(trajectory(Timestamp{2s}) == 14, "Wrong value before the nonlocal change");
        trajectory.change(change);

        for (auto time : sample_times) {
            require(!stored->find(time), "Source change retained a computed cache entry");
        }

        require(
            trajectory(Timestamp{2s}) == 12,
            "A later source change left an earlier value stale"
        );
        trajectory.change(ErasePrescribedValue{Timestamp::max()});
        require(trajectory(Timestamp{2s}) == 14, "Nonlocal invalidation failed after erasing data");
    }

    struct RequiresOrigin {
        bool operator()(const PrescribedValuesViewInterface<int>& values) const {
            return values.find(Timestamp{}).has_value();
        }
    };

    void check_source_compatibility() {
        using RestrictedEvaluator = ForwardTrajectoryEvaluator<
            int,
            SteppedAnchor,
            IncrementPropagator,
            RequiresOrigin>;
        auto make_restricted = [] {
            return std::make_unique<RestrictedEvaluator>(
                std::make_unique<SteppedAnchor>(),
                std::make_unique<IncrementPropagator>(),
                10,
                RequiresOrigin{}
            );
        };

        expect_exception<std::invalid_argument>(
            [&] {
                TrajectoryAdapter<int, Cache, Source> incompatible(
                    std::make_unique<Cache>(),
                    std::make_unique<Source>(),
                    make_restricted()
                );
            },
            "Evaluator accepted an incompatible initial source"
        );

        auto source = std::make_unique<Source>();
        source->set(Timestamp{}, 10);
        auto cache = std::make_unique<Cache>();
        const auto* stored = cache.get();
        TrajectoryAdapter<int, Cache, Source> trajectory(
            std::move(cache),
            std::move(source),
            make_restricted()
        );
        require(trajectory(Timestamp{2s}) == 14, "Wrong compatible-source value");

        expect_exception<std::invalid_argument>(
            [&] { trajectory.change(ErasePrescribedValue{Timestamp{}}); },
            "Evaluator accepted incompatible proposed data"
        );
        require(trajectory.source_view().find(Timestamp{}) == 10, "Rejected change modified D");
        require(stored->find(Timestamp{2s}) == 14, "Rejected change invalidated the cache");

        trajectory.change(SetPrescribedValue<int>{Timestamp{}, 20});
        require(trajectory(Timestamp{2s}) == 24, "Compatible proposed data were not applied");
    }

    class ObservedContext final : public TrajectoryEvaluationContext<int> {
    public:
        explicit ObservedContext(const PrescribedValuesViewInterface<int>& values)
            :   m_values(values) {}

        const PrescribedValuesViewInterface<int>& prescribed_values() const noexcept override {
            return m_values;
        }

        int resolve(Timestamp) override {
            ++resolves;
            return 10;
        }

        int resolves = 0;

    private:
        const PrescribedValuesViewInterface<int>& m_values;
    };

    void reject_nonforward_anchors() {
        const Source source;
        const PrescribedValuesView<int, Source> values(source);

        for (auto anchor : {Timestamp{1s}, Timestamp{2s}}) {
            auto rule = [anchor](Timestamp, const PrescribedValuesViewInterface<int>&) {
                return TrajectoryAnchorPlan{std::vector{Timestamp{}, anchor}};
            };
            ForwardTrajectoryEvaluator evaluator(
                std::make_unique<decltype(rule)>(rule),
                std::make_unique<IncrementPropagator>(),
                10,
                AcceptEverySource{}
            );
            ObservedContext context(values);

            expect_exception<std::logic_error>(
                [&] { (void)evaluator.evaluate(Timestamp{1s}, context); },
                "Evaluator accepted an equal or later anchor"
            );
            require(context.resolves == 0, "Invalid anchor reached resolve before validation");
        }
    }

    void check_extreme_time_span() {
        auto rule = [](Timestamp, const PrescribedValuesViewInterface<int>&) {
            return TrajectoryAnchorPlan{std::vector{Timestamp::min()}};
        };
        auto compatible = [](const PrescribedValuesViewInterface<int>& values) {
            return values.find(Timestamp::min()).has_value();
        };
        using ExtremeEvaluator = ForwardTrajectoryEvaluator<
            int,
            decltype(rule),
            IncrementPropagator,
            decltype(compatible)>;
        auto source = std::make_unique<Source>();
        source->set(Timestamp::min(), 10);
        TrajectoryAdapter<int, Cache, Source> trajectory(
            std::make_unique<Cache>(),
            std::move(source),
            std::make_unique<ExtremeEvaluator>(
                std::make_unique<decltype(rule)>(rule),
                std::make_unique<IncrementPropagator>(),
                5,
                compatible
            )
        );

        require(trajectory(Timestamp::min()) == 10, "Wrong earliest prescribed value");
        require(trajectory(Timestamp::max()) == 12, "Extreme anchor span was mishandled");
    }

    struct State {
        explicit State(int input) : value(input) {}

        State(const State&) = default;
        State(State&&) = default;
        State& operator=(const State&) = delete;
        State& operator=(State&&) = delete;

        int value;
    };

    struct StatePropagator {
        State operator()(std::span<TrajectoryAnchor<State>> anchors, Timestamp) {
            require(anchors.size() == 1, "State sample needs one anchor");
            auto& state = anchors.front().state;
            state.value = increment(state.value, 2);
            return std::move(state);
        }
    };

    void check_nonassignable_state() {
        using StateSource = MapPrescribedValuesSource<State>;
        using StateEvaluator = ForwardTrajectoryEvaluator<
            State,
            CausalPastAnchor,
            StatePropagator,
            AcceptEverySource>;
        const std::array<PrescribedValuesChange<State>, 2> edits{{
            SetPrescribedValue<State>{Timestamp{}, State{20}},
            ErasePrescribedValue{Timestamp{}}
        }};

        test_trajectory_evaluator_contract<State>(
            [] {
                return std::make_unique<EvaluatorContractFixture<State, StateSource>>(
                    std::make_unique<StateSource>(),
                    std::make_unique<StateEvaluator>(
                        std::make_unique<CausalPastAnchor>(),
                        std::make_unique<StatePropagator>(),
                        State{10},
                        AcceptEverySource{}
                    )
                );
            },
            sample_times,
            edits,
            [](const State& left, const State& right) { return left.value == right.value; }
        );

        StateSource before;
        StateSource after;
        before.set(Timestamp{}, State{10});
        after.set(Timestamp{}, State{10});
        after.set(Timestamp::max(), State{20});
        const PrescribedValuesView<State, StateSource> before_view(before);
        const PrescribedValuesView<State, StateSource> after_view(after);
        const std::array times{Timestamp::min(), Timestamp{}, Timestamp{1ns}, Timestamp{2s}};
        test_causal_trajectory_anchor_rule_contract<State>(
            [] { return CausalPastAnchor{}; },
            before_view,
            after_view,
            times,
            [](const State& left, const State& right) { return left.value == right.value; }
        );
    }

    class ThrowOncePropagator {
    public:
        int operator()(std::span<TrajectoryAnchor<int>> anchors, Timestamp to) {
            require(anchors.size() == 1, "Throwing sample needs one anchor");
            auto& state = anchors.front().state;
            state = increment(state, 2);

            if (to > Timestamp{1s} && std::exchange(m_fail, false)) {
                throw InjectedFailure();
            }

            return state;
        }

    private:
        bool m_fail = true;
    };

    void check_propagation_exception_recovery() {
        using ThrowingEvaluator = ForwardTrajectoryEvaluator<
            int,
            SteppedAnchor,
            ThrowOncePropagator,
            AcceptEverySource>;
        auto cache = std::make_unique<Cache>();
        const auto* stored = cache.get();
        TrajectoryAdapter<int, Cache, Source> trajectory(
            std::move(cache),
            std::make_unique<Source>(),
            std::make_unique<ThrowingEvaluator>(
                std::make_unique<SteppedAnchor>(),
                std::make_unique<ThrowOncePropagator>(),
                10,
                AcceptEverySource{}
            )
        );

        expect_exception<InjectedFailure>(
            [&] { (void)trajectory(Timestamp{2s}); },
            "Expected a propagation failure after the child completed"
        );
        require(!stored->find(Timestamp{2s}), "Failed propagation published a partial result");
        require(stored->find(Timestamp{1s}) == 12, "Failed propagation corrupted the child cache");
        require(trajectory(Timestamp{2s}) == 14, "Propagation did not recover after failure");
        require(trajectory(Timestamp{}) == 10, "Working state mutation changed the base state");
    }

    class ThrowOnceAnchor {
    public:
        TrajectoryAnchorPlan operator()(
            Timestamp time,
            const PrescribedValuesViewInterface<int>& values)
        {
            if (time == Timestamp{1s} && std::exchange(m_fail, false)) {
                throw InjectedFailure();
            }

            return m_inner(time, values);
        }

    private:
        bool m_fail = true;
        SteppedAnchor m_inner;
    };

    void check_anchor_exception_recovery() {
        using ThrowingEvaluator = ForwardTrajectoryEvaluator<
            int,
            ThrowOnceAnchor,
            IncrementPropagator,
            AcceptEverySource>;
        TrajectoryAdapter<int, Cache, Source> trajectory(
            std::make_unique<Cache>(),
            std::make_unique<Source>(),
            std::make_unique<ThrowingEvaluator>(
                std::make_unique<ThrowOnceAnchor>(),
                std::make_unique<IncrementPropagator>(),
                10,
                AcceptEverySource{}
            )
        );

        expect_exception<InjectedFailure>(
            [&] { (void)trajectory(Timestamp{2s}); },
            "Expected anchor failure in a nested evaluation"
        );
        require(trajectory(Timestamp{2s}) == 14, "Nested anchor failure damaged a later request");
    }

    void check_evaluator_replacement() {
        test_evaluator_replacement_contract<int>(
            [] { return make_fixture(true, 2); },
            [] { return make_fixture(true, 7); },
            [] { return make_evaluator(7); },
            sample_times
        );
    }

    void reject_null_components() {
        expect_exception<std::invalid_argument>(
            [] {
                Evaluator evaluator(
                    nullptr,
                    std::make_unique<IncrementPropagator>(),
                    10,
                    AcceptEverySource{}
                );
            },
            "Evaluator accepted a null anchor rule"
        );
        expect_exception<std::invalid_argument>(
            [] {
                Evaluator evaluator(
                    std::make_unique<SteppedAnchor>(),
                    nullptr,
                    10,
                    AcceptEverySource{}
                );
            },
            "Evaluator accepted a null state propagator"
        );
    }
}

int main() {
    const std::array tests{
        std::pair{"forward evaluator contract", &check_evaluator_contract},
        std::pair{"causal anchor rule contract", &check_causal_rule_contract},
        std::pair{"causal forward evaluator contract", &check_causal_evaluator_contract},
        std::pair{
            "causal invalidation preserves earlier cache entries",
            &check_causal_cache_preservation
        },
        std::pair{"causal invalidation at extreme timestamps", &check_causal_invalidation_extremes},
        std::pair{"false causality flag keeps full invalidation", &check_unclaimed_causality},
        std::pair{"rejects false causality claims", &reject_false_causality_claim},
        std::pair{"base values and prescribed anchors", &check_values_and_prescribed_anchors},
        std::pair{
            "canonical numerical chain with and without cache",
            &check_canonical_numerical_chain
        },
        std::pair{"nonlocal source changes invalidate earlier times", &check_nonlocal_invalidation},
        std::pair{"explicit source compatibility", &check_source_compatibility},
        std::pair{"rejects non-forward anchors before resolve", &reject_nonforward_anchors},
        std::pair{"extreme forward time span", &check_extreme_time_span},
        std::pair{"non-assignable state with custom comparison", &check_nonassignable_state},
        std::pair{
            "propagation failure preserves child results",
            &check_propagation_exception_recovery
        },
        std::pair{"nested anchor failure recovery", &check_anchor_exception_recovery},
        std::pair{"dynamic forward evaluator replacement", &check_evaluator_replacement},
        std::pair{"rejects null forward evaluator components", &reject_null_components}
    };

    int failures = 0;

    for (const auto& [name, test] : tests) {
        try {
            test();
            std::cout << "PASS: " << name << '\n';
        } catch (const std::exception& error) {
            ++failures;
            std::cerr << "FAIL: " << name << ": " << error.what() << '\n';
        } catch (...) {
            ++failures;
            std::cerr << "FAIL: " << name << ": unknown exception\n";
        }
    }

    return failures == 0 ? 0 : 1;
}
