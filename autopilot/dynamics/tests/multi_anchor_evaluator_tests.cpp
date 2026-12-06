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

#include "../fixed_grid_anchor_rule.h"
#include "../forward_trajectory_evaluator.h"
#include "../map_prescribed_values_source.h"
#include "../map_trajectory_cache.h"
#include "../trajectory_adapter.h"
#include "component_contract_test_support.h"
#include "component_test_models.h"
#include "forward_state_propagator_contract_tests.h"
#include "trajectory_anchor_rule_contract_tests.h"
#include "trajectory_evaluator_contract_tests.h"

namespace {
    using namespace celeris;
    using namespace celeris::tests;
    using namespace std::chrono_literals;
    using Timestamp = simulation::Timestamp;
    using Source = MapPrescribedValuesSource<int>;
    using Cache = MapTrajectoryCache<int>;

    struct AcceptEverySource {
        bool operator()(const PrescribedValuesViewInterface<int>&) const {
            return true;
        }
    };

    struct Audit {
        std::vector<Timestamp> calls;
        std::optional<Timestamp> fail_at;
    };

    /*
        Тестовая схема по 1..4 опорам: сумма состояний + 1 с насыщением int.
        Определена для всех int, включая любой запуск/сброс истории. int64_t
        вмещает промежуточную сумму. Наблюдение и внедрённая ошибка технические.
    */
    struct SumHistory {
        std::shared_ptr<Audit> audit;

        int operator()(std::span<TrajectoryAnchor<int>> anchors, Timestamp to) {
            require(!anchors.empty() && anchors.size() <= 4, "Unsupported sum history");
            std::int64_t result = 1;

            for (const auto& anchor : anchors) {
                result += anchor.state;
            }

            if (audit) {
                audit->calls.push_back(to);

                if (audit->fail_at == to) {
                    audit->fail_at.reset();

                    for (auto& anchor : anchors) {
                        anchor.state = -999;
                    }

                    throw std::runtime_error("Injected failure after resolving all anchors");
                }
            }

            return static_cast<int>(std::clamp(
                result,
                static_cast<std::int64_t>(std::numeric_limits<int>::min()),
                static_cast<std::int64_t>(std::numeric_limits<int>::max())
            ));
        }
    };

    using SumEvaluator = ForwardTrajectoryEvaluator<
        int,
        FixedGridAnchorRule,
        SumHistory,
        AcceptEverySource>;

    std::unique_ptr<SumEvaluator> make_sum_evaluator(
        std::size_t count = 4,
        std::shared_ptr<Audit> audit = {})
    {
        require(count > 0 && count <= 4, "Sum fixture supports histories of one to four anchors");
        return std::make_unique<SumEvaluator>(
            std::make_unique<FixedGridAnchorRule>(Timestamp{}, 1s, count),
            std::make_unique<SumHistory>(std::move(audit)),
            1,
            AcceptEverySource{}
        );
    }

    auto make_sum_fixture(std::size_t count = 4) {
        return std::make_unique<EvaluatorContractFixture<int, Source>>(
            std::make_unique<Source>(),
            make_sum_evaluator(count)
        );
    }

    const std::array sample_times{
        Timestamp{5500ms},
        Timestamp::min(),
        Timestamp{},
        Timestamp{500ms},
        Timestamp{1s},
        Timestamp{2s},
        Timestamp{3s},
        Timestamp{4s},
        Timestamp{5s}
    };
    const std::array<PrescribedValuesChange<int>, 7> changes{{
        SetPrescribedValue<int>{Timestamp{}, 10},
        ErasePrescribedValue{Timestamp{}},
        SetPrescribedValue<int>{Timestamp{1500ms}, 7},
        SetPrescribedValue<int>{Timestamp{1500ms}, 12},
        ErasePrescribedValue{Timestamp{1500ms}},
        SetPrescribedValue<int>{Timestamp{3s}, 5},
        ErasePrescribedValue{Timestamp{3s}}
    }};

    void check_four_anchor_contract() {
        test_trajectory_evaluator_contract<int>(
            [] { return make_sum_fixture(); },
            sample_times,
            changes
        );
        const std::array<ForwardPropagationSample<int>, 3> inputs{{
            {{{Timestamp{}, 1}}, Timestamp{4s}},
            {{{Timestamp{2s}, 4}, {Timestamp{1s}, 2}}, Timestamp{4s}},
            {{
                {Timestamp{3s}, 8},
                {Timestamp{2s}, 4},
                {Timestamp{1s}, 2},
                {Timestamp{}, 1}
            }, Timestamp{4s}}
        }};
        test_forward_state_propagator_contract<int>([] { return SumHistory{}; }, inputs);
    }

    template<template<class> class Storage>
    void check_query_order_for_cache() {
        using Trajectory = TrajectoryAdapter<int, Storage<int>, Source>;
        test_trajectory_contract<int>(
            [] {
                return std::make_unique<Trajectory>(
                    std::make_unique<Storage<int>>(),
                    std::make_unique<Source>(),
                    make_sum_evaluator()
                );
            },
            sample_times
        );
    }

    void check_query_order() {
        check_query_order_for_cache<MapTrajectoryCache>();
        check_query_order_for_cache<models::NoCache>();
        check_query_order_for_cache<models::SingleEntryCache>();
    }

    void check_shared_dependencies_and_updates() {
        auto audit = std::make_shared<Audit>();
        auto cache = std::make_unique<Cache>();
        const auto* stored = cache.get();
        TrajectoryAdapter<int, Cache, Source> trajectory(
            std::move(cache),
            std::make_unique<Source>(),
            make_sum_evaluator(4, audit)
        );
        const std::vector expected_calls{
            Timestamp{1s}, Timestamp{2s}, Timestamp{3s}, Timestamp{4s}, Timestamp{5s}
        };
        require(trajectory(Timestamp{5s}) == 31, "Wrong four-anchor recurrence");
        require(audit->calls == expected_calls, "Shared ancestors were recomputed with full cache");
        require(trajectory(Timestamp{3s}) == 8, "Shared ancestor has a different result");
        require(audit->calls == expected_calls, "Warm query called the propagator");
        require(trajectory(Timestamp{500ms}) == 2, "Wrong value before event");

        trajectory.change(SetPrescribedValue<int>{Timestamp{1500ms}, 7});
        require(stored->find(Timestamp{500ms}) == 2, "Event invalidated an earlier value");
        require(!stored->find(Timestamp{5s}), "Event retained a dependent cached result");
        require(trajectory(Timestamp{2s}) == 8, "Method did not restart at the event");
        require(trajectory(Timestamp{5s}) == 64, "History crossed the event or used stale values");
        trajectory.change(ErasePrescribedValue{Timestamp{1500ms}});
        require(
            trajectory(Timestamp{5s}) == 31,
            "Erasing event did not restore the dependency graph"
        );
    }

    void check_failed_parent_preserves_all_children() {
        auto audit = std::make_shared<Audit>();
        audit->fail_at = Timestamp{5s};
        auto cache = std::make_unique<Cache>();
        const auto* stored = cache.get();
        TrajectoryAdapter<int, Cache, Source> trajectory(
            std::move(cache),
            std::make_unique<Source>(),
            make_sum_evaluator(4, audit)
        );

        expect_exception<std::runtime_error>(
            [&] { (void)trajectory(Timestamp{5s}); },
            "Expected failure in a parent with several dependencies"
        );
        require(!stored->find(Timestamp{5s}), "Failed parent published a result");
        const std::array expected{1, 2, 4, 8, 16};

        for (std::size_t i = 0; i < expected.size(); ++i) {
            const Timestamp time{std::chrono::seconds(i)};
            require(stored->find(time) == expected[i], "Working mutation corrupted a child");
        }

        const auto completed = audit->calls.size();
        require(trajectory(Timestamp{5s}) == 31, "Parent did not recover");
        require(audit->calls.size() == completed + 1, "Retry discarded successful children");
    }

    void check_history_size_replacement() {
        test_evaluator_replacement_contract<int>(
            [] { return make_sum_fixture(1); },
            [] { return make_sum_fixture(4); },
            [] { return make_sum_evaluator(4); },
            sample_times
        );
    }

    class RecordingContext final : public TrajectoryEvaluationContext<int> {
    public:
        explicit RecordingContext(const PrescribedValuesViewInterface<int>& values)
            :   m_values(values) {}

        const PrescribedValuesViewInterface<int>& prescribed_values() const noexcept override {
            return m_values;
        }

        int resolve(Timestamp time) override {
            resolved.push_back(time);

            if (fail_at == time) {
                fail_at.reset();
                throw std::runtime_error("Injected dependency failure");
            }

            return m_values.find(time).value();
        }

        std::vector<Timestamp> resolved;
        std::optional<Timestamp> fail_at;

    private:
        const PrescribedValuesViewInterface<int>& m_values;
    };

    void check_order_duplicates_and_working_copies() {
        Source source;
        source.set(Timestamp{1ns}, 11);
        source.set(Timestamp{2ns}, 22);
        const PrescribedValuesView<int, Source> values(source);
        RecordingContext context(values);
        const std::vector times{Timestamp{2ns}, Timestamp{1ns}, Timestamp{2ns}};
        auto rule = [times](Timestamp, const PrescribedValuesViewInterface<int>&) {
            return TrajectoryAnchorPlan{times};
        };
        auto propagate = [&](std::span<TrajectoryAnchor<int>> anchors, Timestamp to) {
            require(context.resolved == times, "Propagation began before the whole plan resolved");
            require(to == Timestamp{3ns} && anchors.size() == 3, "Wrong propagation arguments");

            for (std::size_t i = 0; i < times.size(); ++i) {
                require(anchors[i].timestamp == times[i], "Adapter reordered or deduplicated plan");
            }

            const int result = 100 * anchors[0].state + 10 * anchors[1].state + anchors[2].state;
            anchors[0].state = -1;
            require(anchors[2].state == 22, "Duplicate anchors share mutable state");
            return result;
        };
        ForwardTrajectoryEvaluator evaluator(
            std::make_unique<decltype(rule)>(rule),
            std::make_unique<decltype(propagate)>(propagate),
            0,
            AcceptEverySource{}
        );
        require(evaluator.evaluate(Timestamp{3ns}, context) == 2332, "Wrong ordered result");
        require(source.find(Timestamp{2ns}) == 22, "Working mutation changed the source");
    }

    void check_dependency_failure_does_not_call_propagator() {
        Source source;
        source.set(Timestamp{}, 10);
        source.set(Timestamp{1ns}, 11);
        source.set(Timestamp{2ns}, 12);
        const PrescribedValuesView<int, Source> values(source);
        RecordingContext context(values);
        context.fail_at = Timestamp{1ns};
        auto rule = [](Timestamp, const PrescribedValuesViewInterface<int>&) {
            return TrajectoryAnchorPlan{std::vector{Timestamp{}, Timestamp{1ns}, Timestamp{2ns}}};
        };
        int calls = 0;
        auto propagate = [&](std::span<TrajectoryAnchor<int>> anchors, Timestamp) {
            ++calls;
            require(anchors.size() == 3, "Propagation received an incomplete batch");
            return anchors[0].state + anchors[1].state + anchors[2].state;
        };
        ForwardTrajectoryEvaluator evaluator(
            std::make_unique<decltype(rule)>(rule),
            std::make_unique<decltype(propagate)>(propagate),
            0,
            AcceptEverySource{}
        );

        expect_exception<std::runtime_error>(
            [&] { (void)evaluator.evaluate(Timestamp{3ns}, context); },
            "Expected failure while gathering the second anchor"
        );
        require(calls == 0, "Partial batch reached the propagator");
        require(evaluator.evaluate(Timestamp{3ns}, context) == 33, "Failed batch polluted a retry");
        require(calls == 1, "Retry did not invoke the propagator exactly once");
    }

    void check_empty_plan_is_not_base() {
        const Source source;
        const PrescribedValuesView<int, Source> values(source);
        RecordingContext context(values);
        auto rule = [](Timestamp time, const PrescribedValuesViewInterface<int>&)
            -> TrajectoryAnchorPlan
        {
            if (time <= Timestamp{}) {
                return std::nullopt;
            }

            return std::vector<Timestamp>{};
        };
        auto propagate = [](std::span<TrajectoryAnchor<int>> anchors, Timestamp) {
            require(anchors.empty(), "Expected an empty explicit plan");
            return 7;
        };
        ForwardTrajectoryEvaluator evaluator(
            std::make_unique<decltype(rule)>(rule),
            std::make_unique<decltype(propagate)>(propagate),
            10,
            AcceptEverySource{}
        );
        require(evaluator.evaluate(Timestamp{}, context) == 10, "Wrong explicit base value");
        require(evaluator.evaluate(Timestamp{1ns}, context) == 7, "Empty plan was treated as base");
        require(context.resolved.empty(), "An empty plan requested a dependency");
        const std::array times{Timestamp{}, Timestamp{1ns}};
        test_trajectory_anchor_rule_contract<int>([rule] { return rule; }, values, times);
    }

    void reject_cycle_in_later_branch() {
        const Source source;
        const PrescribedValuesView<int, Source> values(source);
        const std::array times{Timestamp{2ns}};
        auto make_rule = [] {
            return [](Timestamp time, const PrescribedValuesViewInterface<int>&)
                -> TrajectoryAnchorPlan
            {
                if (time == Timestamp{}) {
                    return std::nullopt;
                }

                return std::vector{
                    Timestamp{},
                    time == Timestamp{1ns} ? Timestamp{2ns} : Timestamp{1ns}
                };
            };
        };
        expect_exception<ContractViolation>(
            [&] { test_trajectory_anchor_rule_contract<int>(make_rule, values, times); },
            "Rule suite ignored a cycle in a non-first branch"
        );
    }

    void reject_unbounded_test_graph() {
        const Source source;
        const PrescribedValuesView<int, Source> values(source);
        const std::array times{Timestamp{}};
        auto make_rule = [] {
            return [](Timestamp time, const PrescribedValuesViewInterface<int>&) {
                return TrajectoryAnchorPlan{std::vector{time + 1ns}};
            };
        };
        expect_exception<ContractViolation>(
            [&] { test_trajectory_anchor_rule_contract<int>(make_rule, values, times, 64); },
            "Rule suite did not stop at its graph exploration budget"
        );
    }

    void reject_history_dependent_plan_order() {
        Source source;
        source.set(Timestamp{}, 1);
        source.set(Timestamp{1ns}, 2);
        const PrescribedValuesView<int, Source> values(source);
        const std::array times{Timestamp{2ns}};
        auto make_rule = [] {
            return [reverse = false](Timestamp, const PrescribedValuesViewInterface<int>&) mutable {
                reverse = !reverse;
                return TrajectoryAnchorPlan{reverse ?
                    std::vector{Timestamp{}, Timestamp{1ns}} :
                    std::vector{Timestamp{1ns}, Timestamp{}}};
            };
        };
        expect_exception<ContractViolation>(
            [&] { test_trajectory_anchor_rule_contract<int>(make_rule, values, times); },
            "Rule suite compared plans as unordered sets"
        );
    }

    struct NoncausalSecondAnchor {
        static constexpr bool is_causal = true;

        TrajectoryAnchorPlan operator()(
            Timestamp time,
            const PrescribedValuesViewInterface<int>& values) const
        {
            if (time <= Timestamp{}) {
                return std::nullopt;
            }

            if (time <= Timestamp{1s}) {
                return std::vector{Timestamp{}};
            }

            return std::vector{
                Timestamp{1s},
                values.find(Timestamp::max()) ? Timestamp{500ms} : Timestamp{}
            };
        }
    };

    void reject_noncausal_secondary_dependency() {
        Source before;
        Source after;
        after.set(Timestamp::max(), 1);
        const PrescribedValuesView<int, Source> before_view(before);
        const PrescribedValuesView<int, Source> after_view(after);
        const std::array times{Timestamp{2s}};
        expect_exception<ContractViolation>(
            [&] {
                test_causal_trajectory_anchor_rule_contract<int>(
                    [] { return NoncausalSecondAnchor{}; },
                    before_view,
                    after_view,
                    times
                );
            },
            "Causality suite checked only the first anchor"
        );
    }

    struct State {
        explicit State(int input) : value(input) {}

        State(const State&) = default;
        State(State&&) = default;
        State& operator=(const State&) = delete;
        State& operator=(State&&) = delete;

        int value;
    };

    void check_nonassignable_batch() {
        auto rule = [](Timestamp& time, const PrescribedValuesViewInterface<State>&)
            -> TrajectoryAnchorPlan
        {
            if (time <= Timestamp{1ns}) {
                return std::nullopt;
            }

            return TrajectoryAnchorPlan{std::vector{Timestamp{1ns}, Timestamp{}}};
        };
        auto propagate = [](std::span<TrajectoryAnchor<State>> anchors, Timestamp) {
            require(anchors.size() == 2, "Missing nonassignable anchor");
            anchors[0].state.value += anchors[1].state.value;
            return std::move(anchors[0].state);
        };
        auto compatible = [](const PrescribedValuesViewInterface<State>& values) {
            const auto first = values.find(Timestamp{});
            const auto second = values.find(Timestamp{1ns});
            return first && second && first->value >= 0 && first->value <= 100 &&
                second->value >= 0 && second->value <= 100;
        };
        using StateSource = MapPrescribedValuesSource<State>;
        StateSource source;
        source.set(Timestamp{}, State{10});
        source.set(Timestamp{1ns}, State{20});
        const PrescribedValuesView<State, StateSource> values(source);

        class Context final : public TrajectoryEvaluationContext<State> {
        public:
            explicit Context(const PrescribedValuesViewInterface<State>& view) : m_view(view) {}

            const PrescribedValuesViewInterface<State>&
            prescribed_values() const noexcept override {
                return m_view;
            }

            State resolve(Timestamp time) override {
                return m_view.find(time).value();
            }

        private:
            const PrescribedValuesViewInterface<State>& m_view;
        } context(values);

        ForwardTrajectoryEvaluator evaluator(
            std::make_unique<decltype(rule)>(rule),
            std::make_unique<decltype(propagate)>(propagate),
            State{0},
            compatible
        );
        require(evaluator.evaluate(Timestamp{2ns}, context).value == 30, "Wrong batch value");
        require(source.find(Timestamp{1ns})->value == 20, "Moving a state changed the source");
        const std::array<ForwardPropagationSample<State>, 2> samples{{
            {{{Timestamp{1ns}, State{20}}, {Timestamp{}, State{10}}}, Timestamp{2ns}},
            {{{Timestamp{1ns}, State{30}}, {Timestamp{}, State{15}}}, Timestamp{2ns}}
        }};
        test_forward_state_propagator_contract<State>(
            [propagate] { return propagate; },
            samples,
            [](const State& left, const State& right) { return left.value == right.value; }
        );
    }

    void reject_propagator_cache_without_anchors() {
        const std::array<ForwardPropagationSample<int>, 2> inputs{{
            {{{Timestamp{}, 1}, {Timestamp{1ns}, 2}}, Timestamp{2ns}},
            {{{Timestamp{}, 10}, {Timestamp{1ns}, 20}}, Timestamp{2ns}}
        }};
        auto make_propagator = [] {
            return [saved = std::optional<int>{}](
                std::span<TrajectoryAnchor<int>> anchors,
                Timestamp) mutable
            {
                if (!saved) {
                    saved = anchors[0].state + anchors[1].state;
                }

                return *saved;
            };
        };
        expect_exception<ContractViolation>(
            [&] { test_forward_state_propagator_contract<int>(make_propagator, inputs); },
            "Propagator suite missed stale results after changing anchor states"
        );
    }

    /*
        Тестовая AB2 для y'=clamp(y,-100,100), с запуском Эйлером.
        Для двух опор h=to-t_n, k=t_n-t_(n-1); интеграл линейной экстраполяции
        производной даёт y_n+h*((1+h/(2k))*r_n-h/(2k)*r_(n-1)).
        При одной опоре используется y+h*r(y). На малых образцах это y'=y.

        Область: одна/две опоры от новой к старой, положительные интервалы <=1s,
        |y|<=1e200. Ограниченная производная и дискретность Clock ограничивают
        приращения; результаты остаются в этой области с округлением double.
        Это проверочная модель для композиции, не библиотечный интегратор.
    */
    struct AdamsBashforth2 {
        double operator()(std::span<TrajectoryAnchor<double>> anchors, Timestamp to) {
            require(anchors.size() == 1 || anchors.size() == 2, "AB2 needs one or two anchors");

            for (const auto& anchor : anchors) {
                require(
                    std::isfinite(anchor.state) && std::abs(anchor.state) <= 1e200,
                    "AB2 state is outside its model domain"
                );
            }

            const auto& latest = anchors.front();
            const double h = simulation::to_seconds(to - latest.timestamp);
            require(h > 0.0 && h <= 1.0, "AB2 received an unsupported target step");
            const auto derivative = [](double y) { return std::clamp(y, -100.0, 100.0); };
            const double current = derivative(latest.state);

            if (anchors.size() == 1) {
                return latest.state + h * current;
            }

            const auto& previous = anchors[1];
            const double k = simulation::to_seconds(latest.timestamp - previous.timestamp);
            require(k > 0.0 && k <= 1.0, "AB2 received unordered or distant history");
            const double ratio = h / (2.0 * k);
            return latest.state +
                h * ((1.0 + ratio) * current - ratio * derivative(previous.state));
        }
    };

    /*
        Сетка с шагом 1s и двумя опорами обеспечивает интервалы модели AB2.
        |D|<=1e100 и база 1 оставляют запас для ограниченных приращений на всём
        конечном диапазоне Clock. После каждой заданной точки история запускается
        заново. Для практических прогонов выбираем короткие горизонты рекурсии.
    */
    struct BoundedNumericalSource {
        bool operator()(const PrescribedValuesViewInterface<double>& values) const {
            auto entry = values.lower_bound(Timestamp::min());

            while (entry) {
                if (!std::isfinite(entry->second) || std::abs(entry->second) > 1e100) {
                    return false;
                }

                entry = values.upper_bound(entry->first);
            }

            return true;
        }
    };

    using NumericalSource = MapPrescribedValuesSource<double>;
    using NumericalEvaluator = ForwardTrajectoryEvaluator<
        double,
        FixedGridAnchorRule,
        AdamsBashforth2,
        BoundedNumericalSource>;

    std::unique_ptr<NumericalEvaluator> make_numerical_evaluator() {
        return std::make_unique<NumericalEvaluator>(
            std::make_unique<FixedGridAnchorRule>(Timestamp{}, 1s, 2),
            std::make_unique<AdamsBashforth2>(),
            1.0,
            BoundedNumericalSource{}
        );
    }

    bool equivalent(double left, double right) {
        return std::abs(left - right) <= 1e-12 * std::max({1.0, std::abs(left), std::abs(right)});
    }

    void check_numerical_propagator_contract() {
        const std::array<ForwardPropagationSample<double>, 4> inputs{{
            {{{Timestamp{}, 1.0}}, Timestamp{1s}},
            {{{Timestamp{1s}, 2.0}, {Timestamp{}, 1.0}}, Timestamp{2s}},
            {{{Timestamp{2s}, 15.0}, {Timestamp{1500ms}, 10.0}}, Timestamp{3s}},
            {{{Timestamp{3s}, 35.0}, {Timestamp{2s}, 15.0}}, Timestamp{3500ms}}
        }};
        test_forward_state_propagator_contract<double>(
            [] { return AdamsBashforth2{}; },
            inputs,
            equivalent
        );
    }

    void check_numerical_values_and_restart() {
        auto cache = std::make_unique<MapTrajectoryCache<double>>();
        const auto* stored = cache.get();
        TrajectoryAdapter<double, MapTrajectoryCache<double>, NumericalSource> trajectory(
            std::move(cache),
            std::make_unique<NumericalSource>(),
            make_numerical_evaluator()
        );
        const std::array expected{2.0, 4.5, 10.25};

        for (std::size_t i = 0; i < expected.size(); ++i) {
            require(
                equivalent(trajectory(Timestamp{std::chrono::seconds(i + 1)}), expected[i]),
                "Wrong startup or two-anchor numerical value"
            );
        }

        require(equivalent(trajectory(Timestamp{3500ms}), 16.09375), "Wrong off-grid AB2 step");
        require(equivalent(trajectory(Timestamp{500ms}), 1.5), "Wrong pre-event value");
        trajectory.change(SetPrescribedValue<double>{Timestamp{1500ms}, 10.0});
        require(stored->find(Timestamp{500ms}) == 1.5, "Restart discarded earlier cached values");
        require(equivalent(trajectory(Timestamp{2s}), 15.0), "Event did not restart the method");
        require(
            equivalent(trajectory(Timestamp{3s}), 35.0),
            "AB2 ignored unequal history intervals"
        );
        require(equivalent(trajectory(Timestamp{3500ms}), 55.0), "Wrong shortened target step");
        trajectory.change(SetPrescribedValue<double>{Timestamp{1500ms}, 20.0});
        require(equivalent(trajectory(Timestamp{3500ms}), 110.0), "Replacement kept stale history");
        trajectory.change(ErasePrescribedValue{Timestamp{1500ms}});
        require(
            equivalent(trajectory(Timestamp{3500ms}), 16.09375),
            "Erasing event kept a restart"
        );
    }

    void check_numerical_evaluator_contract() {
        const std::array<PrescribedValuesChange<double>, 5> edits{{
            SetPrescribedValue<double>{Timestamp{1500ms}, 10.0},
            SetPrescribedValue<double>{Timestamp{1500ms}, 20.0},
            ErasePrescribedValue{Timestamp{1500ms}},
            SetPrescribedValue<double>{Timestamp{}, 2.0},
            ErasePrescribedValue{Timestamp{}}
        }};
        test_trajectory_evaluator_contract<double>(
            [] {
                return std::make_unique<EvaluatorContractFixture<double, NumericalSource>>(
                    std::make_unique<NumericalSource>(),
                    make_numerical_evaluator()
                );
            },
            sample_times,
            edits
        );
        using WithoutCache = TrajectoryAdapter<double, models::NoCache<double>, NumericalSource>;
        test_trajectory_contract<double>(
            [] {
                return std::make_unique<WithoutCache>(
                    std::make_unique<models::NoCache<double>>(),
                    std::make_unique<NumericalSource>(),
                    make_numerical_evaluator()
                );
            },
            sample_times
        );
    }
}

int main() {
    const std::array tests{
        std::pair{"four-anchor evaluator and propagator contracts", &check_four_anchor_contract},
        std::pair{"query order with full, evicting and absent caches", &check_query_order},
        std::pair{"shared dependencies and source updates", &check_shared_dependencies_and_updates},
        std::pair{
            "failed parent preserves every child",
            &check_failed_parent_preserves_all_children
        },
        std::pair{"history size replacement", &check_history_size_replacement},
        std::pair{
            "ordered duplicate anchors are working copies",
            &check_order_duplicates_and_working_copies
        },
        std::pair{
            "dependency failure precedes propagation",
            &check_dependency_failure_does_not_call_propagator
        },
        std::pair{"empty plan differs from base", &check_empty_plan_is_not_base},
        std::pair{"rejects cycle in a later branch", &reject_cycle_in_later_branch},
        std::pair{"bounds exploration of a nonterminating graph", &reject_unbounded_test_graph},
        std::pair{"rejects history-dependent anchor order", &reject_history_dependent_plan_order},
        std::pair{"rejects noncausal second anchor", &reject_noncausal_secondary_dependency},
        std::pair{"batches of states without assignment or default", &check_nonassignable_batch},
        std::pair{
            "rejects propagation cached without anchor values",
            &reject_propagator_cache_without_anchors
        },
        std::pair{
            "numerical multi-anchor propagator contract",
            &check_numerical_propagator_contract
        },
        std::pair{
            "numerical startup, unequal steps and event restart",
            &check_numerical_values_and_restart
        },
        std::pair{
            "numerical evaluator with cache and without cache",
            &check_numerical_evaluator_contract
        }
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
