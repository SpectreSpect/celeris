#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <exception>
#include <iostream>
#include <iterator>
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <span>
#include <utility>
#include <vector>

#include "../fixed_grid_anchor_rule.h"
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
    namespace models = celeris::tests::models;
    using Timestamp = simulation::Timestamp;
    using Duration = simulation::Duration;
    using Source = MapPrescribedValuesSource<int>;

    static_assert(causal_trajectory_anchor_rule<FixedGridAnchorRule, int>);
    static_assert(trajectory_anchor_rule<const FixedGridAnchorRule, int>);

    TrajectoryAnchorPlan single_anchor(std::optional<Timestamp> time) {
        if (!time) {
            return std::nullopt;
        }

        return std::vector{*time};
    }

    void check_configuration() {
        for (auto step : {Duration::zero(), Duration{-1ns}, Duration::min()}) {
            expect_exception<std::invalid_argument>(
                [step] { (void)FixedGridAnchorRule(Timestamp{}, step); },
                "Fixed grid accepted a nonpositive step"
            );
        }

        const FixedGridAnchorRule rule(Timestamp{-5ns}, 3ns);
        require(rule.origin() == Timestamp{-5ns}, "Wrong grid origin");
        require(rule.step() == 3ns, "Wrong grid step");
        require(rule.max_anchors() == 1, "Default grid history is not one anchor");
        expect_exception<std::invalid_argument>(
            [] { (void)FixedGridAnchorRule(Timestamp{}, 1s, 0); },
            "Fixed grid accepted an empty history limit"
        );
    }

    struct AnchorSample {
        Timestamp time;
        std::optional<Timestamp> expected;
    };

    void check_grid_boundaries() {
        const Source source;
        const PrescribedValuesView<int, Source> values(source);
        const FixedGridAnchorRule rule(Timestamp{10ns}, 3ns);
        const std::array<AnchorSample, 9> samples{{
            {Timestamp{-1ns}, std::nullopt},
            {Timestamp{9ns}, std::nullopt},
            {Timestamp{10ns}, std::nullopt},
            {Timestamp{11ns}, Timestamp{10ns}},
            {Timestamp{12ns}, Timestamp{10ns}},
            {Timestamp{13ns}, Timestamp{10ns}},
            {Timestamp{14ns}, Timestamp{13ns}},
            {Timestamp{16ns}, Timestamp{13ns}},
            {Timestamp{17ns}, Timestamp{16ns}}
        }};

        for (const auto& sample : samples) {
            require(
                rule(sample.time, values) == single_anchor(sample.expected),
                "Wrong strict grid predecessor"
            );
        }
    }

    void check_prescribed_anchors() {
        Source source;
        source.set(Timestamp{-5s}, 1);
        source.set(Timestamp{400ms}, 4);
        source.set(Timestamp{700ms}, 7);
        source.set(Timestamp{1s}, 10);
        source.set(Timestamp{1700ms}, 17);
        source.set(Timestamp{3s}, 30);
        const PrescribedValuesView<int, Source> values(source);
        const FixedGridAnchorRule rule(Timestamp{}, 1s);
        const std::array<AnchorSample, 9> samples{{
            {Timestamp{}, std::nullopt},
            {Timestamp{100ms}, Timestamp{}},
            {Timestamp{500ms}, Timestamp{400ms}},
            {Timestamp{700ms}, Timestamp{400ms}},
            {Timestamp{1s}, Timestamp{700ms}},
            {Timestamp{1s} + 1ns, Timestamp{1s}},
            {Timestamp{2s}, Timestamp{1700ms}},
            {Timestamp{2400ms}, Timestamp{2s}},
            {Timestamp{3s}, Timestamp{2s}}
        }};

        for (const auto& sample : samples) {
            require(
                rule(sample.time, values) == single_anchor(sample.expected),
                "Wrong grid/source predecessor"
            );
        }

        source.erase(Timestamp{700ms});
        require(
            rule(Timestamp{1s}, values) == single_anchor(Timestamp{400ms}),
            "Deleted anchor remained selected"
        );
    }

    // Эталон явно перечисляет узлы сетки и D, не повторяя формулу вычисления остатка.
    void check_enumerated_reference() {
        Source source;
        std::set<Timestamp> prescribed;

        for (int tick : {-17, -4, 2, 5, 18, 35, 60}) {
            const Timestamp time{Duration{tick}};
            source.set(time, tick);
            prescribed.insert(time);
        }

        const PrescribedValuesView<int, Source> values(source);

        for (int origin : {-12, -1, 0, 9}) {
            for (int step : {1, 2, 3, 7}) {
                auto candidates = prescribed;

                for (int tick = origin; tick <= 40; tick += step) {
                    candidates.insert(Timestamp{Duration{tick}});
                }

                for (std::size_t count : {1, 2, 4}) {
                    const Timestamp start{Duration{origin}};
                    const FixedGridAnchorRule rule(start, Duration{step}, count);

                    for (int tick = -20; tick <= 40; ++tick) {
                        const Timestamp time{Duration{tick}};
                        TrajectoryAnchorPlan expected;

                        if (time > start) {
                            expected.emplace();
                            auto it = candidates.lower_bound(time);

                            while (expected->size() < count) {
                                const auto anchor = *--it;
                                expected->push_back(anchor);

                                if (anchor == start || prescribed.contains(anchor)) {
                                    break;
                                }
                            }
                        }

                        require(
                            rule(time, values) == expected,
                            "Grid disagrees with enumerated history"
                        );
                    }
                }
            }
        }
    }

    void check_history_boundaries() {
        Source source;
        source.set(Timestamp{-1s}, 1);
        const PrescribedValuesView<int, Source> values(source);
        const FixedGridAnchorRule rule(Timestamp{}, 1s, 4);
        require(rule.max_anchors() == 4, "Wrong history limit");
        require(!rule(Timestamp{}, values), "Origin did not select the base case");
        require(rule(Timestamp{500ms}, values) == single_anchor(Timestamp{}), "Wrong startup");
        require(
            rule(Timestamp{4s}, values) == TrajectoryAnchorPlan{
                std::vector{Timestamp{3s}, Timestamp{2s}, Timestamp{1s}, Timestamp{}}
            },
            "History did not stop at the grid origin"
        );

        source.set(Timestamp{1500ms}, 15);
        require(
            rule(Timestamp{4500ms}, values) == TrajectoryAnchorPlan{
                std::vector{Timestamp{4s}, Timestamp{3s}, Timestamp{2s}, Timestamp{1500ms}}
            },
            "Off-grid event did not bound history"
        );
        source.set(Timestamp{2s}, 20);
        require(
            rule(Timestamp{3s}, values) == single_anchor(Timestamp{2s}),
            "History crossed a prescribed value on the grid"
        );
        source.erase(Timestamp{2s});
        require(
            rule(Timestamp{3s}, values) ==
                TrajectoryAnchorPlan{std::vector{Timestamp{2s}, Timestamp{1500ms}}},
            "Erasing an event did not restore the preceding history"
        );

        const FixedGridAnchorRule huge(Timestamp{}, 1s, std::numeric_limits<std::size_t>::max());
        require(
            huge(Timestamp{1s}, values) == single_anchor(Timestamp{}),
            "History allocated or traversed its whole configured limit"
        );
    }

    struct ExtremeSample {
        Timestamp origin;
        Duration step;
        Timestamp time;
        std::optional<Timestamp> expected;
    };

    void check_extreme_arithmetic() {
        const Source source;
        const PrescribedValuesView<int, Source> values(source);
        const auto first = Timestamp::min();
        const auto last = Timestamp::max();
        const auto large_step = Duration::max();
        const std::array<ExtremeSample, 14> samples{{
            {first, large_step, first, std::nullopt},
            {first, large_step, first + 1ns, first},
            {first, large_step, Timestamp{-1ns}, first},
            {first, large_step, Timestamp{}, Timestamp{-1ns}},
            {first, large_step, last - 1ns, Timestamp{-1ns}},
            {first, large_step, last, last - 1ns},
            {first, 1ns, last, last - 1ns},
            {first, 2ns, last - 1ns, last - 3ns},
            {last, 1ns, first, std::nullopt},
            {last, 1ns, last, std::nullopt},
            {last - 2ns, large_step, last, last - 2ns},
            {Timestamp{1ns}, large_step, last, Timestamp{1ns}},
            {Timestamp{}, large_step, last, Timestamp{}},
            {first + 1ns, large_step, last, Timestamp{}}
        }};

        for (const auto& sample : samples) {
            const FixedGridAnchorRule rule(sample.origin, sample.step);
            const auto actual = rule(sample.time, values);
            require(
                actual == single_anchor(sample.expected),
                "Extreme grid arithmetic selected a wrong anchor"
            );

            if (actual) {
                require(actual->front() < sample.time, "Extreme anchor is not strictly earlier");
                require(
                    sample.time - actual->front() <= sample.step,
                    "Grid transfer exceeds its step"
                );
            }
        }
    }

    void check_extreme_chain() {
        const Source source;
        const PrescribedValuesView<int, Source> values(source);
        const std::array times{
            Timestamp::min(),
            Timestamp::min() + 1ns,
            Timestamp{-1ns},
            Timestamp{},
            Timestamp::max() - 1ns,
            Timestamp::max()
        };
        test_trajectory_anchor_rule_contract<int>(
            [] { return FixedGridAnchorRule(Timestamp::min(), Duration::max(), 4); },
            values,
            times
        );
    }

    template<template<class> class Storage>
    void check_rule_contract_for_source(std::size_t count) {
        Storage<int> source;
        const PrescribedValuesView<int, Storage<int>> values(source);
        const std::array times{
            Timestamp::min(),
            Timestamp{-500ms},
            Timestamp{-1ns},
            Timestamp{},
            Timestamp{500ms},
            Timestamp{1s},
            Timestamp{1500ms},
            Timestamp{3s}
        };
        auto make_rule = [count] { return FixedGridAnchorRule(Timestamp{-500ms}, 1s, count); };
        test_trajectory_anchor_rule_contract<int>(make_rule, values, times);

        source.set(Timestamp{-1s}, 1);
        source.set(Timestamp{700ms}, 7);
        source.set(Timestamp{2s}, 20);
        test_trajectory_anchor_rule_contract<int>(make_rule, values, times);
    }

    void check_rule_contract() {
        for (std::size_t count : {1, 2, 4}) {
            check_rule_contract_for_source<MapPrescribedValuesSource>(count);
            check_rule_contract_for_source<models::VectorSource>(count);
        }
    }

    void check_causal_contract() {
        Source before;
        models::VectorSource<int> after;
        before.set(Timestamp{}, 10);
        before.set(Timestamp{700ms}, 7);
        after.set(Timestamp{}, 10);
        after.set(Timestamp{700ms}, 7);
        const PrescribedValuesView<int, Source> before_view(before);
        const PrescribedValuesView<int, models::VectorSource<int>> after_view(after);
        const std::array times{
            Timestamp::min(),
            Timestamp{},
            Timestamp{500ms},
            Timestamp{1s},
            Timestamp{2400ms}
        };
        auto make_rule = [] { return FixedGridAnchorRule(Timestamp{}, 1s, 4); };

        after.set(Timestamp{3s}, 30);
        test_causal_trajectory_anchor_rule_contract<int>(
            make_rule,
            before_view,
            after_view,
            times
        );

        before.set(Timestamp{3s}, 30);
        after.set(Timestamp{3s}, 40);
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

    struct State {
        explicit State(int input) : value(input) {}

        State(const State&) = default;
        State(State&&) = default;
        State& operator=(const State&) = delete;
        State& operator=(State&&) = delete;

        int value;
    };

    void check_nonassignable_state() {
        using StateSource = MapPrescribedValuesSource<State>;
        StateSource before;
        StateSource after;
        before.set(Timestamp{700ms}, State{7});
        after.set(Timestamp{700ms}, State{7});
        after.set(Timestamp{3s}, State{30});
        const PrescribedValuesView<State, StateSource> before_view(before);
        const PrescribedValuesView<State, StateSource> after_view(after);
        const std::array times{Timestamp{}, Timestamp{500ms}, Timestamp{1s}, Timestamp{2400ms}};

        test_causal_trajectory_anchor_rule_contract<State>(
            [] { return FixedGridAnchorRule(Timestamp{}, 1s); },
            before_view,
            after_view,
            times,
            [](const State& left, const State& right) { return left.value == right.value; }
        );
    }

    void check_source_exception_recovery() {
        using Value = models::ThrowingValue;
        struct ResetFailure {
            ~ResetFailure() {
                Value::copies_before_failure = -1;
            }
        } cleanup;

        Value::copies_before_failure = -1;
        MapPrescribedValuesSource<Value> source;
        source.set(Timestamp{700ms}, Value{7});
        const PrescribedValuesView<Value, MapPrescribedValuesSource<Value>> values(source);
        const FixedGridAnchorRule rule(Timestamp{}, 1s);
        Value::copies_before_failure = 0;
        require(!rule(Timestamp{}, values), "Base case unexpectedly reads prescribed values");
        expect_exception<models::InjectedFailure>(
            [&] { (void)rule(Timestamp{1s}, values); },
            "Expected failure while reading a prescribed anchor"
        );

        Value::copies_before_failure = -1;
        require(
            rule(Timestamp{1s}, values) == single_anchor(Timestamp{700ms}),
            "Rule changed after a read failure"
        );
    }

    /*
        Тестовый перенос Эйлера для y'=y. Допустимы double без NaN, включая
        бесконечности. Положительная разность времён должна быть представимой;
        сетка обеспечивает её границей step. Область состояний замкнута.
    */
    struct EulerPropagator {
        double operator()(std::span<TrajectoryAnchor<double>> anchors, Timestamp to) {
            require(anchors.size() == 1, "Euler needs one anchor");
            const auto& [from, state] = anchors.front();
            return state + simulation::to_seconds(to - from) * state;
        }
    };

    struct NonNanSource {
        bool operator()(const PrescribedValuesViewInterface<double>& values) const {
            auto entry = values.lower_bound(Timestamp::min());

            while (entry) {
                if (std::isnan(entry->second)) {
                    return false;
                }

                entry = values.upper_bound(entry->first);
            }

            return true;
        }
    };

    using DoubleSource = MapPrescribedValuesSource<double>;
    using DoubleCache = MapTrajectoryCache<double>;
    using EulerEvaluator = ForwardTrajectoryEvaluator<
        double,
        FixedGridAnchorRule,
        EulerPropagator,
        NonNanSource>;

    std::unique_ptr<EulerEvaluator> make_evaluator(Duration step = 1s) {
        return std::make_unique<EulerEvaluator>(
            std::make_unique<FixedGridAnchorRule>(Timestamp{}, step),
            std::make_unique<EulerPropagator>(),
            1.0,
            NonNanSource{}
        );
    }

    std::unique_ptr<DoubleSource> make_source() {
        auto source = std::make_unique<DoubleSource>();
        source->set(Timestamp{}, 1.0);
        source->set(Timestamp{700ms}, 10.0);
        return source;
    }

    auto make_fixture(Duration step = 1s) {
        return std::make_unique<EvaluatorContractFixture<double, DoubleSource>>(
            make_source(),
            make_evaluator(step)
        );
    }

    const std::array evaluation_times{
        Timestamp{2400ms},
        Timestamp::min(),
        Timestamp{},
        Timestamp{250ms},
        Timestamp{700ms},
        Timestamp{1s},
        Timestamp{2s},
        Timestamp{3400ms}
    };

    void check_evaluator_contract() {
        const std::array<PrescribedValuesChange<double>, 7> edits{{
            SetPrescribedValue<double>{Timestamp{}, 2.0},
            ErasePrescribedValue{Timestamp{}},
            SetPrescribedValue<double>{Timestamp{700ms}, 20.0},
            ErasePrescribedValue{Timestamp{700ms}},
            SetPrescribedValue<double>{Timestamp{1s}, 7.0},
            SetPrescribedValue<double>{Timestamp{1700ms}, 17.0},
            ErasePrescribedValue{Timestamp{1s}}
        }};

        test_trajectory_evaluator_contract<double>(
            [] { return make_fixture(); },
            evaluation_times,
            edits
        );
    }

    void check_without_cache() {
        using Trajectory = TrajectoryAdapter<double, models::NoCache<double>, DoubleSource>;
        test_trajectory_contract<double>(
            [] {
                return std::make_unique<Trajectory>(
                    std::make_unique<models::NoCache<double>>(),
                    make_source(),
                    make_evaluator()
                );
            },
            evaluation_times
        );
    }

    using Transfer = std::pair<Timestamp, Timestamp>;

    struct RecordingEulerPropagator {
        std::shared_ptr<std::vector<Transfer>> transfers;

        double operator()(std::span<TrajectoryAnchor<double>> anchors, Timestamp to) {
            require(anchors.size() == 1, "Recording Euler needs one anchor");
            const auto& [from, state] = anchors.front();
            transfers->emplace_back(from, to);
            return EulerPropagator{}(anchors, to);
        }
    };

    void require_close(double actual, double expected) {
        require(
            std::abs(actual - expected) <= 1e-12 * std::max(1.0, std::abs(expected)),
            "Unexpected value from the canonical Euler chain"
        );
    }

    void check_canonical_chain_and_updates() {
        using RecordedEvaluator = ForwardTrajectoryEvaluator<
            double,
            FixedGridAnchorRule,
            RecordingEulerPropagator,
            NonNanSource>;
        auto transfers = std::make_shared<std::vector<Transfer>>();
        auto cache = std::make_unique<DoubleCache>();
        const auto* stored = cache.get();
        TrajectoryAdapter<double, DoubleCache, DoubleSource> trajectory(
            std::move(cache),
            make_source(),
            std::make_unique<RecordedEvaluator>(
                std::make_unique<FixedGridAnchorRule>(Timestamp{}, 1s),
                std::make_unique<RecordingEulerPropagator>(transfers),
                1.0,
                NonNanSource{}
            )
        );
        const std::vector<Transfer> expected{
            {Timestamp{700ms}, Timestamp{1s}},
            {Timestamp{1s}, Timestamp{2s}},
            {Timestamp{2s}, Timestamp{2400ms}}
        };

        require_close(trajectory(Timestamp{2400ms}), 36.4);
        require(*transfers == expected, "A prescribed value shifted or bypassed grid nodes");
        require_close(trajectory(Timestamp{250ms}), 1.25);
        const auto completed = transfers->size();
        trajectory.change(SetPrescribedValue<double>{Timestamp{700ms}, 20.0});
        require(stored->find(Timestamp{250ms}) == 1.25, "Update discarded an earlier cached value");
        require(!stored->find(Timestamp{1s}), "Update retained a stale grid node");
        require_close(trajectory(Timestamp{250ms}), 1.25);
        require(transfers->size() == completed, "An earlier cached value was recomputed");
        require_close(trajectory(Timestamp{2400ms}), 72.8);

        trajectory.change(ErasePrescribedValue{Timestamp{700ms}});
        require_close(trajectory(Timestamp{2400ms}), 5.6);
        require(
            (*transfers)[transfers->size() - 3] == Transfer{Timestamp{}, Timestamp{1s}},
            "Propagation used a cached intermediate value instead of the grid origin"
        );
    }

    void check_grid_replacement() {
        test_evaluator_replacement_contract<double>(
            [] { return make_fixture(1s); },
            [] { return make_fixture(500ms); },
            [] { return make_evaluator(500ms); },
            evaluation_times
        );
    }
}

int main() {
    const std::array tests{
        std::pair{"fixed grid configuration", &check_configuration},
        std::pair{"strict grid boundaries", &check_grid_boundaries},
        std::pair{"closest prescribed or grid anchor", &check_prescribed_anchors},
        std::pair{"grid agrees with enumerated reference", &check_enumerated_reference},
        std::pair{"history startup and event boundaries", &check_history_boundaries},
        std::pair{"extreme timestamp arithmetic", &check_extreme_arithmetic},
        std::pair{"finite chain across the timestamp range", &check_extreme_chain},
        std::pair{"anchor contract over different sources", &check_rule_contract},
        std::pair{"causality over future source changes", &check_causal_contract},
        std::pair{"state without assignment or equality", &check_nonassignable_state},
        std::pair{"source exception recovery", &check_source_exception_recovery},
        std::pair{"grid evaluator contract", &check_evaluator_contract},
        std::pair{"grid evaluator without cache", &check_without_cache},
        std::pair{"canonical propagation and source updates", &check_canonical_chain_and_updates},
        std::pair{"grid step replacement with warmed cache", &check_grid_replacement}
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
