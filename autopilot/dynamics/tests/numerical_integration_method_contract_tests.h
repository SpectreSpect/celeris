#pragma once

#include <concepts>
#include <cstddef>
#include <functional>
#include <memory>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

#include "../numerical_integration_method_concept.h"
#include "component_contract_test_support.h"

namespace celeris::tests {
    template<class Y>
    struct NumericalIntegrationSample {
        std::vector<TrajectoryAnchor<Y>> anchors;
        simulation::Timestamp to;
    };

    namespace detail {
        template<class Y, class K, class Method, class Evaluator, class Arithmetic>
        std::unique_ptr<Y> evaluate_integration_sample(
            Method& method,
            Evaluator& evaluator,
            Arithmetic& arithmetic,
            const NumericalIntegrationSample<Y>& sample)
        {
            auto working = sample.anchors;
            return std::unique_ptr<Y>(new Y(integrate_state<Y, K>(
                method,
                std::span<TrajectoryAnchor<Y>>(working),
                sample.to,
                evaluator,
                arithmetic
            )));
        }

        template<
            class Y,
            class K,
            class MethodFactory,
            class EvaluatorFactory,
            class ArithmeticFactory>
        std::vector<std::unique_ptr<Y>> integration_baselines(
            MethodFactory& make_method,
            EvaluatorFactory& make_evaluator,
            ArithmeticFactory& make_arithmetic,
            std::span<const NumericalIntegrationSample<Y>> samples)
        {
            std::vector<std::unique_ptr<Y>> expected;
            expected.reserve(samples.size());

            for (const auto& sample : samples) {
                auto method = make_method();
                auto evaluator = make_evaluator();
                auto arithmetic = make_arithmetic();
                expected.push_back(evaluate_integration_sample<Y, K>(
                    method,
                    evaluator,
                    arithmetic,
                    sample
                ));
            }

            return expected;
        }

        template<class Y>
        struct RetainedIntegratedState {
            std::unique_ptr<Y> actual;
            const Y* expected;
        };

        template<class Y, class Equivalent>
        void check_retained_integrated_states(
            const std::vector<RetainedIntegratedState<Y>>& retained,
            Equivalent& equivalent)
        {
            for (const auto& result : retained) {
                require(
                    std::invoke(equivalent, *result.actual, *result.expected),
                    "A subsequent integration call changed a previously returned state"
                );
            }
        }
    }

    /*
        Фабрики создают свежие M/R/O с одинаковыми логическими настройками.
        Непустой набор образцов допустим для выбранной комбинации. Число/порядок
        опор, направление и шаги определяет область модели, а не fixture.
        Полезны образцы с одинаковым to и разными временами/состояниями опор,
        а для соответствующих моделей — разным порядком, длиной и повторениями.

        Для каждого образца получаем результат на отдельных свежих M/R/O.
        Затем сравниваем общие прогретые объекты при повторах и перестановках.
        Каждый вызов получает новую независимую копию всего рабочего набора:
        метод может менять/потреблять входные опоры. Копируемость Y с независимой
        семантикой значений нужна только fixture-у. Присваивание/default Y,
        копирование/перемещение M/R/O/K не требуются. Фабрики могут возвращать
        неперемещаемые объекты prvalue. equivalent сравнивает смысл результатов.

        Входные рабочие пары и свежие зависимости уничтожаются раньше сравнения
        эталонов; результаты также проверяются после следующих вызовов.
        Формулу, точность, сохранность логических настроек и восстановление после
        исключений дополнительно проверяют сценарии конкретных моделей.
        Конечный набор не доказывает все эти свойства для произвольных входов.
    */
    template<
        std::copy_constructible Y,
        class K,
        class MethodFactory,
        class EvaluatorFactory,
        class ArithmeticFactory,
        class Equivalent = std::equal_to<>>
    void test_numerical_integration_method_contract(
        MethodFactory make_method,
        EvaluatorFactory make_evaluator,
        ArithmeticFactory make_arithmetic,
        std::span<const NumericalIntegrationSample<Y>> samples,
        Equivalent equivalent = {})
    {
        static_assert(numerical_integration_method<
            decltype(make_method()),
            Y,
            K,
            decltype(make_evaluator()),
            decltype(make_arithmetic())>);

        if (samples.empty()) {
            throw std::invalid_argument("Expected at least one numerical integration sample");
        }

        const auto expected = detail::integration_baselines<Y, K>(
            make_method,
            make_evaluator,
            make_arithmetic,
            samples
        );

        for (bool reverse : {false, true}) {
            auto method = make_method();
            auto evaluator = make_evaluator();
            auto arithmetic = make_arithmetic();
            std::vector<detail::RetainedIntegratedState<Y>> retained;
            auto check = [&](std::size_t index) {
                auto actual = detail::evaluate_integration_sample<Y, K>(
                    method,
                    evaluator,
                    arithmetic,
                    samples[index]
                );
                require(
                    std::invoke(equivalent, *actual, *expected[index]),
                    "Numerical integration depends on query history"
                );
                retained.push_back({std::move(actual), expected[index].get()});
                detail::check_retained_integrated_states(retained, equivalent);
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
        Чередование двух допустимых пар R/O на одном M. Типы и настройки обеих
        зависимостей могут различаться. Каждый образец допустим для обеих пар.
        Результаты разных пар могут различаться: у каждой собственные эталоны
        со свежими объектами. Проверяются и сохранённые результаты прежних вызовов.
        Ограничения копирования/фабрик те же, что в основном наборе.
        Смена конфигурации на месте и внедрение исключений проверяются отдельно.
    */
    template<
        std::copy_constructible Y,
        class K,
        class MethodFactory,
        class FirstEvaluatorFactory,
        class FirstArithmeticFactory,
        class SecondEvaluatorFactory,
        class SecondArithmeticFactory,
        class Equivalent = std::equal_to<>>
    void test_numerical_integration_dependencies_contract(
        MethodFactory make_method,
        FirstEvaluatorFactory make_first_evaluator,
        FirstArithmeticFactory make_first_arithmetic,
        SecondEvaluatorFactory make_second_evaluator,
        SecondArithmeticFactory make_second_arithmetic,
        std::span<const NumericalIntegrationSample<Y>> samples,
        Equivalent equivalent = {})
    {
        static_assert(numerical_integration_method<
            decltype(make_method()),
            Y,
            K,
            decltype(make_first_evaluator()),
            decltype(make_first_arithmetic())>);
        static_assert(numerical_integration_method<
            decltype(make_method()),
            Y,
            K,
            decltype(make_second_evaluator()),
            decltype(make_second_arithmetic())>);

        if (samples.empty()) {
            throw std::invalid_argument("Expected at least one numerical integration sample");
        }

        const auto first_expected = detail::integration_baselines<Y, K>(
            make_method,
            make_first_evaluator,
            make_first_arithmetic,
            samples
        );
        const auto second_expected = detail::integration_baselines<Y, K>(
            make_method,
            make_second_evaluator,
            make_second_arithmetic,
            samples
        );
        auto method = make_method();
        auto first_evaluator = make_first_evaluator();
        auto first_arithmetic = make_first_arithmetic();
        auto second_evaluator = make_second_evaluator();
        auto second_arithmetic = make_second_arithmetic();
        std::vector<detail::RetainedIntegratedState<Y>> retained;
        auto check = [&](
            auto& evaluator,
            auto& arithmetic,
            const auto& expected,
            std::size_t index)
        {
            auto actual = detail::evaluate_integration_sample<Y, K>(
                method,
                evaluator,
                arithmetic,
                samples[index]
            );
            require(
                std::invoke(equivalent, *actual, *expected[index]),
                "Numerical integration ignored a change of dependencies"
            );
            retained.push_back({std::move(actual), expected[index].get()});
            detail::check_retained_integrated_states(retained, equivalent);
        };

        for (std::size_t i = samples.size(); i > 0; --i) {
            check(first_evaluator, first_arithmetic, first_expected, i - 1);
            check(second_evaluator, second_arithmetic, second_expected, i - 1);
            check(second_evaluator, second_arithmetic, second_expected, i - 1);
            check(first_evaluator, first_arithmetic, first_expected, i - 1);
        }
    }
}
