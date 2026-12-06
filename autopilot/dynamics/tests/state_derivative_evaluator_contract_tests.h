#pragma once

#include <concepts>
#include <cstddef>
#include <functional>
#include <memory>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

#include "../state_derivative_evaluator_concept.h"
#include "component_contract_test_support.h"

namespace celeris::tests {
    template<class Y>
    struct StateDerivativeSample {
        simulation::Timestamp timestamp;
        Y state;
    };

    namespace detail {
        template<class Y, class K, class Evaluator, class Arithmetic, class StateEquivalent>
        std::unique_ptr<K> evaluate_derivative_sample(
            Evaluator& evaluator,
            Arithmetic& arithmetic,
            const StateDerivativeSample<Y>& sample,
            StateEquivalent& state_equivalent)
        {
            Y working(sample.state);
            // Прямое new сохраняет гарантированную элизию даже для неперемещаемого K.
            auto result = std::unique_ptr<K>(new K(evaluate_state_derivative<Y, K>(
                evaluator,
                sample.timestamp,
                working,
                arithmetic
            )));
            require(
                std::invoke(state_equivalent, working, sample.state),
                "Derivative evaluation changed its input state"
            );
            return result;
        }

        template<class Y, class K, class Factory, class ArithmeticFactory, class StateEquivalent>
        std::vector<std::unique_ptr<K>> derivative_baselines(
            Factory& make_evaluator,
            ArithmeticFactory& make_arithmetic,
            std::span<const StateDerivativeSample<Y>> samples,
            StateEquivalent& state_equivalent)
        {
            std::vector<std::unique_ptr<K>> expected;
            expected.reserve(samples.size());

            for (const auto& sample : samples) {
                auto evaluator = make_evaluator();
                auto arithmetic = make_arithmetic();
                expected.push_back(evaluate_derivative_sample<Y, K>(
                    evaluator,
                    arithmetic,
                    sample,
                    state_equivalent
                ));
            }

            return expected;
        }

        template<class K>
        struct RetainedDerivative {
            std::unique_ptr<K> actual;
            const K* expected;
        };

        template<class K, class Equivalent>
        void check_retained_derivatives(
            const std::vector<RetainedDerivative<K>>& retained,
            Equivalent& equivalent)
        {
            for (const auto& result : retained) {
                require(
                    std::invoke(equivalent, *result.actual, *result.expected),
                    "A subsequent call changed a previously returned derivative"
                );
            }
        }
    }

    /*
        Фабрики возвращают свежие объекты с одинаковыми логическими настройками.
        Все образцы допустимы для модели и выбранной арифметики. Нужен непустой
        набор; одинаковые времена с разными состояниями и наоборот помогают
        различать ошибочные ключи кэша. Ожидаемое значение каждого образца получаем
        на отдельном вычислителе/арифметике, затем меняем историю общих объектов.
        Статическая совместимость проверяется именно для выбранных Y, K и типа
        результата фабрики арифметики, как и в контрактной функции вызова.

        Y копируется для проверки сохранности входа; копии — независимые логические
        значения. Это ограничение fixture-а.
        K не требует копирования/перемещения, присваивания и конструктора по
        умолчанию. Возвращённые значения сохраняются и проверяются после следующих
        вызовов. equivalent сравнивает K, state_equivalent сравнивает Y.
        Проверки уравнений и ошибок добавляются сценариями конкретной модели.
    */
    template<
        std::copy_constructible Y,
        class K,
        class Factory,
        class ArithmeticFactory,
        class Equivalent = std::equal_to<>,
        class StateEquivalent = std::equal_to<>>
    void test_state_derivative_evaluator_contract(
        Factory make_evaluator,
        ArithmeticFactory make_arithmetic,
        std::span<const StateDerivativeSample<Y>> samples,
        Equivalent equivalent = {},
        StateEquivalent state_equivalent = {})
    {
        static_assert(state_derivative_evaluator<
            decltype(make_evaluator()),
            Y,
            K,
            decltype(make_arithmetic())>);

        if (samples.empty()) {
            throw std::invalid_argument("Expected at least one derivative sample");
        }

        const auto expected = detail::derivative_baselines<Y, K>(
            make_evaluator,
            make_arithmetic,
            samples,
            state_equivalent
        );

        for (bool reverse : {false, true}) {
            auto evaluator = make_evaluator();
            auto arithmetic = make_arithmetic();
            std::vector<detail::RetainedDerivative<K>> retained;
            auto check = [&](std::size_t index) {
                auto actual = detail::evaluate_derivative_sample<Y, K>(
                    evaluator,
                    arithmetic,
                    samples[index],
                    state_equivalent
                );
                require(
                    std::invoke(equivalent, *actual, *expected[index]),
                    "Derivative evaluation depends on query history"
                );
                retained.push_back({std::move(actual), expected[index].get()});
                detail::check_retained_derivatives(retained, equivalent);
            };

            for (std::size_t i = 0; i < samples.size(); ++i) {
                const auto index = reverse ? samples.size() - 1 - i : i;
                check(index);
                check(index);
            }

            for (std::size_t i = samples.size(); i > 0; --i) {
                check(i - 1);
            }
        }
    }

    /*
        Дополнительно чередует два допустимых представления арифметики на одном R.
        Типы и логические настройки арифметик могут различаться. Результаты не
        обязаны совпадать между ними (например, различается округление): эталоны
        независимы для каждого набора входов. Область всех образцов допустима
        для обоих представлений. Проверяется и основной контракт каждой пары.
    */
    template<
        std::copy_constructible Y,
        class K,
        class Factory,
        class FirstArithmeticFactory,
        class SecondArithmeticFactory,
        class Equivalent = std::equal_to<>,
        class StateEquivalent = std::equal_to<>>
    void test_state_derivative_arithmetic_contract(
        Factory make_evaluator,
        FirstArithmeticFactory make_first,
        SecondArithmeticFactory make_second,
        std::span<const StateDerivativeSample<Y>> samples,
        Equivalent equivalent = {},
        StateEquivalent state_equivalent = {})
    {
        test_state_derivative_evaluator_contract<Y, K>(
            std::ref(make_evaluator),
            std::ref(make_first),
            samples,
            std::ref(equivalent),
            std::ref(state_equivalent)
        );
        test_state_derivative_evaluator_contract<Y, K>(
            std::ref(make_evaluator),
            std::ref(make_second),
            samples,
            std::ref(equivalent),
            std::ref(state_equivalent)
        );
        const auto first_expected = detail::derivative_baselines<Y, K>(
            make_evaluator,
            make_first,
            samples,
            state_equivalent
        );
        const auto second_expected = detail::derivative_baselines<Y, K>(
            make_evaluator,
            make_second,
            samples,
            state_equivalent
        );
        auto evaluator = make_evaluator();
        auto first = make_first();
        auto second = make_second();
        std::vector<detail::RetainedDerivative<K>> retained;
        auto check = [&](auto& arithmetic, const auto& expected, std::size_t index) {
            auto actual = detail::evaluate_derivative_sample<Y, K>(
                evaluator,
                arithmetic,
                samples[index],
                state_equivalent
            );
            require(
                std::invoke(equivalent, *actual, *expected[index]),
                "Derivative evaluation ignored a change of arithmetic"
            );
            retained.push_back({std::move(actual), expected[index].get()});
            detail::check_retained_derivatives(retained, equivalent);
        };

        for (std::size_t i = samples.size(); i > 0; --i) {
            check(first, first_expected, i - 1);
            check(second, second_expected, i - 1);
            check(second, second_expected, i - 1);
            check(first, first_expected, i - 1);
        }
    }
}
