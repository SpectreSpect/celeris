#pragma once

#include <cstddef>
#include <functional>
#include <map>
#include <optional>
#include <ranges>
#include <set>
#include <span>
#include <stdexcept>
#include <vector>

#include "../trajectory_anchor_rule_concept.h"
#include "component_contract_test_support.h"

namespace celeris::tests {
    /*
        Фабрика создаёт независимое правило с одинаковыми настройками. Источник
        фиксирован и совместим с правилом. В наборе нужна хотя бы одна незаданная
        точка. Проверяем ВСЕ ветви графа, сравнивая полный упорядоченный ответ
        с первым запросом того же времени на свежем экземпляре правила.
        Общие потомки и повторные опоры допустимы; цикл ищется по активному пути.
        max_nodes ограничивает объём выбранных сценариев, а не производственный
        контракт. Превышение требует проверки правила или увеличения бюджета
        набора. Локально зависший вызов может остановить только таймаут запуска.
    */
    template<class Y, class Factory>
    void test_trajectory_anchor_rule_contract(
        Factory make_rule,
        const PrescribedValuesViewInterface<Y>& values,
        std::span<const simulation::Timestamp> timestamps,
        std::size_t max_nodes = 10000)
    {
        using Timestamp = simulation::Timestamp;
        static_assert(trajectory_anchor_rule<decltype(make_rule()), Y>);

        std::map<Timestamp, TrajectoryAnchorPlan> expected;
        auto select = [&](auto& rule, Timestamp time) {
            return rule(time, values);
        };

        auto check_graph = [&](auto& rule, Timestamp root) {
            struct Frame {
                Timestamp time;
                std::size_t next;
            };
            std::set<Timestamp> active;
            std::set<Timestamp> completed;
            std::vector<Frame> stack;

            auto enter = [&](Timestamp time) {
                if (values.find(time) || completed.contains(time)) {
                    return;
                }

                require(!active.contains(time), "Anchor rule dependency cycle");

                auto it = expected.find(time);
                if (it == expected.end()) {
                    require(expected.size() < max_nodes, "Anchor graph exceeded test node budget");
                    auto fresh = make_rule();
                    it = expected.emplace(time, select(fresh, time)).first;
                }

                const auto plan = select(rule, time);
                require(plan == it->second, "Anchor rule depends on query history");
                require(select(rule, time) == plan, "Repeated anchor selection changed");

                if (!plan || plan->empty()) {
                    completed.insert(time);
                    return;
                }

                active.insert(time);
                stack.push_back({time, 0});
            };

            enter(root);

            while (!stack.empty()) {
                auto& frame = stack.back();
                const auto& dependencies = *expected.at(frame.time);

                if (frame.next == dependencies.size()) {
                    active.erase(frame.time);
                    completed.insert(frame.time);
                    stack.pop_back();
                } else {
                    const auto dependency = dependencies[frame.next++];
                    enter(dependency);
                }
            }
        };

        auto forward = make_rule();
        for (auto timestamp : timestamps) {
            check_graph(forward, timestamp);
        }

        auto reverse = make_rule();
        for (auto timestamp : timestamps | std::views::reverse) {
            check_graph(reverse, timestamp);
        }

        if (expected.empty()) {
            throw std::invalid_argument("Expected at least one non-prescribed timestamp");
        }
    }

    /*
        Оба источника допустимы для правила. Для каждого времени из timestamps
        их ограничения на времена <=t смыслово равны; будущие данные могут
        различаться. Нужна хотя бы одна незаданная точка. Проверяем основной
        контракт и совпадение выбора опор при чередовании двух источников.
        equivalent используется только для проверки корректности входных данных
        набора; сравнение самих опор не требует operator== у Y.
    */
    template<class Y, class Factory, class Equivalent = std::equal_to<>>
    void test_causal_trajectory_anchor_rule_contract(
        Factory make_rule,
        const PrescribedValuesViewInterface<Y>& before,
        const PrescribedValuesViewInterface<Y>& after,
        std::span<const simulation::Timestamp> timestamps,
        Equivalent equivalent = {})
    {
        using Timestamp = simulation::Timestamp;
        static_assert(causal_trajectory_anchor_rule<decltype(make_rule()), Y>);

        for (auto time : timestamps) {
            std::optional<Timestamp> previous;

            while (true) {
                const auto left = previous ?
                    before.upper_bound(*previous) :
                    before.lower_bound(Timestamp::min());
                const auto right = previous ?
                    after.upper_bound(*previous) :
                    after.lower_bound(Timestamp::min());
                const bool has_left = left && left->first <= time;
                const bool has_right = right && right->first <= time;

                if (!has_left && !has_right) {
                    break;
                }

                if (!has_left || !has_right || left->first != right->first ||
                    !std::invoke(equivalent, left->second, right->second)) {
                    throw std::invalid_argument("Causality samples have different source prefixes");
                }

                previous = left->first;
            }
        }

        test_trajectory_anchor_rule_contract<Y>(std::ref(make_rule), before, timestamps);
        test_trajectory_anchor_rule_contract<Y>(std::ref(make_rule), after, timestamps);

        auto rule = make_rule();
        auto select = [](auto& model, Timestamp time, const auto& values) {
            return model(time, values);
        };

        for (auto time : timestamps) {
            if (before.find(time)) {
                continue;
            }

            auto fresh_before = make_rule();
            auto fresh_after = make_rule();
            const auto expected = select(fresh_before, time, before);
            require(
                select(fresh_after, time, after) == expected,
                "Causal anchor selection depends on future source data"
            );
            require(
                select(rule, time, after) == expected && select(rule, time, before) == expected,
                "Causal anchor selection changed while alternating sources"
            );
        }
    }
}
