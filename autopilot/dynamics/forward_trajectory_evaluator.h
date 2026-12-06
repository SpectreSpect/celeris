#pragma once

#include <concepts>
#include <functional>
#include <memory>
#include <span>
#include <stdexcept>
#include <utility>
#include <variant>
#include <vector>

#include "forward_state_propagator_concept.h"
#include "invalidation_region.h"
#include "trajectory_anchor_rule_concept.h"
#include "trajectory_evaluator_interface.h"

namespace celeris {
    /*
        Композиция плана опор, переноса вперёд и постоянного базового состояния:
        f(t) = D(t) для заданного t (обслуживается внешним адаптером);
        f(t) = base_state, если rule(t, D) == std::nullopt;
        f(t) = propagator([(s, f(s)) для s из plan], t) для заданного списка plan.
        Пустой plan вызывает перенос без опор и отличается от std::nullopt.

        Compatibility — явно заданный предикат Q(D) для фиксированных компонентов
        и base_state. Он определён на любом D, завершается, зависит только от
        логических данных и конфигурации, не меняет их и не сохраняет view.
        Технические исключения не меняют последующие ответы. false может сужать
        область композиции; true обещает ВСЕ следующие условия:
        - D допустимо для правила, весь граф зависимостей каждого запроса конечен;
        - каждая выбранная опора s строго раньше запрошенного t;
        - каждый возникающий набор пар с целевым t входит в область propagator,
          включая количество/порядок опор, интервалы, состояния из D, базовые
          и вычисленные значения, запуск и возобновление после заданного состояния.
        Предикат не обязан проверять эти свойства перебором всех времён:
        основанием могут быть известные свойства выбранных моделей.

        Весь план проверяется на строгое направление до первого resolve.
        Затем все опоры вычисляются в порядке плана, включая повторения.
        Перестановок, удаления повторений и выбора схемы по размеру здесь нет.
        Остальные смысловые свойства обеспечивают контракты компонентов и Q. Сигнатуры
        сами по себе не доказывают совместимость произвольной пары моделей.

        Правило и перенос выбираются статически и передаются во владение через
        unique_ptr, поэтому им не нужны копирование и перемещение. Указатели
        ненулевые. Внешние ссылки не дают права менять компоненты. Конфигурация
        и base_state фиксированы на время жизни вычислителя. Изменение динамики
        выполняется заменой вычислителя через TrajectoryAdapter.

        План и рабочие опоры каждого запроса локальны. Все вложенные resolve
        завершаются до вызова propagator, поэтому рекурсия не держит активный
        вызов правила или переноса. base_state копируется, результаты resolve
        перемещаются в рабочий набор. span заимствует этот набор только на вызов.
        Исключения передаются наружу; частичный результат не публикуется.

        Если Rule заявляет causal_trajectory_anchor_rule, изменение D в tau
        инвалидирует [tau, +inf), сохраняя вычисленные значения до tau.
        Это следует из причинности правила, s<t и фиксированных переноса/базы.
        Для остальных правил инвалидируется всё время, что покрывает и влияние
        будущих заданных данных на более ранние запросы. Область в обоих случаях
        имеет точное интервальное описание, включая Timestamp::min/max.
        Закон композиции потока и ранги от компонентов не требуются.
    */
    template<
        class Y,
        trajectory_anchor_rule<Y> Rule,
        forward_state_propagator<Y> Propagator,
        class Compatibility
    >
    requires(
        std::move_constructible<Compatibility> &&
        std::predicate<const Compatibility&, const PrescribedValuesViewInterface<Y>&>
    )
    class ForwardTrajectoryEvaluator final : public TrajectoryEvaluatorInterface<Y> {
    public:
        using Timestamp = simulation::Timestamp;

        ForwardTrajectoryEvaluator(
            std::unique_ptr<Rule> rule,
            std::unique_ptr<Propagator> propagator,
            Y base_state,
            Compatibility compatibility)
            :   m_rule(std::move(rule)),
                m_propagator(std::move(propagator)),
                m_base_state(std::move(base_state)),
                m_compatibility(std::move(compatibility))
        {
            if (!m_rule || !m_propagator) {
                throw std::invalid_argument("Null forward evaluator component");
            }
        }

        ForwardTrajectoryEvaluator(const ForwardTrajectoryEvaluator&) = delete;
        ForwardTrajectoryEvaluator& operator=(const ForwardTrajectoryEvaluator&) = delete;
        ForwardTrajectoryEvaluator(ForwardTrajectoryEvaluator&&) = delete;
        ForwardTrajectoryEvaluator& operator=(ForwardTrajectoryEvaluator&&) = delete;

    private:
        bool compatible_impl(const PrescribedValuesViewInterface<Y>& values) const override {
            return std::invoke(m_compatibility, values);
        }

        Y evaluate_impl(Timestamp timestamp, TrajectoryEvaluationContext<Y>& context) override {
            auto requested = timestamp;
            const auto plan = (*m_rule)(requested, context.prescribed_values());

            if (!plan) {
                return m_base_state;
            }

            for (auto time : *plan) {
                if (!(time < timestamp)) {
                    throw std::logic_error("Forward evaluator anchors must precede the target");
                }
            }

            std::vector<TrajectoryAnchor<Y>> anchors;
            anchors.reserve(plan->size());

            for (auto time : *plan) {
                anchors.push_back({time, context.resolve(time)});
            }

            auto working_anchors = std::span<TrajectoryAnchor<Y>>(anchors);
            return (*m_propagator)(working_anchors, timestamp);
        }

        std::unique_ptr<InvalidationRegionInterface> invalidation_region_impl(
            const PrescribedValuesViewInterface<Y>&,
            const PrescribedValuesChange<Y>& change) const override
        {
            TimeInterval interval{};

            if constexpr (causal_trajectory_anchor_rule<Rule, Y>) {
                interval.lower = std::visit(
                    [](const auto& operation) { return operation.timestamp; },
                    change
                );
            }

            return std::make_unique<IntervalInvalidationRegion>(
                std::vector<TimeInterval>{interval}
            );
        }

        std::unique_ptr<Rule> m_rule;
        std::unique_ptr<Propagator> m_propagator;
        Y m_base_state;
        Compatibility m_compatibility;
    };
}
