#pragma once

#include <concepts>
#include <cstddef>
#include <functional>
#include <span>
#include <stdexcept>
#include <vector>

#include "../forward_state_propagator_concept.h"
#include "component_contract_test_support.h"

namespace celeris::tests {
    template<class Y>
    struct ForwardPropagationSample {
        std::vector<TrajectoryAnchor<Y>> anchors;
        simulation::Timestamp to;
    };

    /*
        Фабрика создаёт свежие компоненты с одинаковой конфигурацией. Все образцы
        входят в область модели, все времена опор строго раньше to. Копии
        целых наборов дают независимые рабочие значения даже после перемещения
        из них или изменения внутри переноса. Копируемость Y нужна этому набору.
        Смысловое равенство задаёт equivalent. Эталон каждого образца получаем
        на отдельном компоненте, затем меняем порядок и число запросов.
        Ошибки внедряются отдельными сценариями конкретной модели.
    */
    template<std::copy_constructible Y, class Factory, class Equivalent = std::equal_to<>>
    void test_forward_state_propagator_contract(
        Factory make_propagator,
        std::span<const ForwardPropagationSample<Y>> samples,
        Equivalent equivalent = {})
    {
        static_assert(forward_state_propagator<decltype(make_propagator()), Y>);

        if (samples.empty()) {
            throw std::invalid_argument("Expected at least one forward propagation sample");
        }

        for (const auto& sample : samples) {
            for (const auto& anchor : sample.anchors) {
                if (!(anchor.timestamp < sample.to)) {
                    throw std::invalid_argument("Expected every propagation anchor before to");
                }
            }
        }

        auto evaluate = [](auto& propagator, const auto& sample) {
            auto anchors = sample.anchors;
            auto working = std::span<TrajectoryAnchor<Y>>(anchors);
            auto to = sample.to;
            return propagator(working, to);
        };
        std::vector<Y> expected;
        expected.reserve(samples.size());

        for (const auto& sample : samples) {
            auto fresh = make_propagator();
            expected.push_back(evaluate(fresh, sample));
        }

        auto check = [&](auto& propagator, std::size_t index) {
            Y actual = evaluate(propagator, samples[index]);

            require(
                std::invoke(equivalent, actual, expected[index]),
                "Forward propagation depends on query history"
            );
        };

        for (bool start_from_end : {false, true}) {
            auto propagator = make_propagator();

            for (std::size_t i = 0; i < samples.size(); ++i) {
                const auto index = start_from_end ? samples.size() - 1 - i : i;
                check(propagator, index);
                check(propagator, index);
            }

            for (std::size_t i = samples.size(); i > 0; --i) {
                check(propagator, i - 1);
                check(propagator, 0);
                check(propagator, samples.size() - 1);
            }
        }
    }
}
